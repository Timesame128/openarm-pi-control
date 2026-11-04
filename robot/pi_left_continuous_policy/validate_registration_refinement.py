"""Validation-only CLI; no optimizer import or parameter updates.

Complete original ROIs remain the primary metrics. Interior/edge diagnostics
are additional views, never a rule to discard failures until a candidate passes.
"""
import os
for _name in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):os.environ[_name]='1'
import argparse,json,shutil
from pathlib import Path
import cv2
import numpy as np
from registration_refinement import ClosestSurface,transform_points,pixel_residual
from encode_only import forbid_hardware_io
from observations import sha256

CRITERIA=dict(surface_p95_m=.010,heldout_D_distance_m=.010,image_error_px=1.,table_p95_m=.010,
              parameter_limit_reached_allowed=False,physical_error_bound_inferred_from_residuals=False)


def stats(error):
    return dict(points=len(error),median_m=float(np.median(error)),p95_m=float(np.percentile(error,95)),maximum_m=float(np.max(error))) if len(error) else dict(points=0)


def validate(dataset,candidate,output,residual_cache=None,cache_nominal_only=False):
    dataset=Path(dataset);candidate=Path(candidate);out=Path(output);out.mkdir(parents=True,exist_ok=False)
    with (out/'criteria.json').open('x') as f:json.dump(CRITERIA,f,indent=2)
    c=json.loads(candidate.read_text());tm=json.loads((dataset/'training_manifest.json').read_text());vm=json.loads((dataset/'validation_manifest.json').read_text())
    assert sha256(dataset/'validation.npz')==vm['validation_sha256']
    assert sha256(dataset/'visual_mesh.npz')==tm['mesh_sha256']==c['mesh_sha256']
    # Candidate is sealed BEFORE access to the separate validation payload.
    before=sha256(candidate);data=np.load(dataset/'validation.npz');training=np.load(dataset/'training.npz')
    mesh=np.load(dataset/'visual_mesh.npz');names=mesh['link_names'];labels=mesh['triangle_link_id']
    with forbid_hardware_io() as attempts:
        surface=ClosestSurface(mesh['triangles_base_m']);results=[]
        transforms={'nominal':data['nominal_base_from_depth'],'refined':np.array(c['base_from_depth_camera'])}
        for kind,T in transforms.items():
            regions=[]
            for frame in range(1,4):
                for name in ('housing','wrist'):
                    p=data[f'{name}_{frame}'];posed=transform_points(p,T)
                    use_cache=residual_cache and (kind=='nominal' or not cache_nominal_only)
                    cache=Path(residual_cache)/f'{kind}_{name}_{frame}_residuals.npz' if use_cache else None
                    if cache is not None:
                        saved=np.load(cache)
                        np.testing.assert_allclose(saved['points_camera_m'],p,atol=0,rtol=0)
                        np.testing.assert_allclose(saved['points_base_m'],posed,atol=1e-14,rtol=0)
                        error=saved['error_m'];closest=saved['closest_surface_base_m'];normal=saved['normal_base'];ids=saved['triangle_id']
                        np.testing.assert_allclose(np.linalg.norm(posed-closest,axis=1),error,atol=1e-14)
                    else:error,closest,normal,ids=surface.query(posed)
                    correction=closest-posed
                    poly=vm['pixel_regions'][name];mask=np.zeros((480,640),np.uint8);cv2.fillPoly(mask,[np.array(poly,np.int32)],1)
                    margin=cv2.distanceTransform(mask,cv2.DIST_L2,5)
                    pixels=data[f'{name}_{frame}_color_px'];border=margin[np.clip(pixels[:,1],0,479),np.clip(pixels[:,0],0,639)]
                    edge=border<=2.;core=border>2.;counts={str(names[i]):int(np.sum(labels[ids]==i)) for i in np.unique(labels[ids])}
                    row=dict(frame=frame,region=name,**stats(error),passed_full_ROI=bool(np.percentile(error,95)<=CRITERIA['surface_p95_m']),
                        mean_surface_correction_base_m=correction.mean(0).tolist(),median_surface_correction_base_m=np.median(correction,axis=0).tolist(),
                        edge_within_2px=stats(error[edge]),interior_over_2px=stats(error[core]),nearest_link_counts=counts,
                        used_for_training=(frame==1 and name=='housing'),full_ROI_retained=True)
                    regions.append(row)
                    with (out/f'{kind}_{name}_{frame}_residuals.npz').open('xb') as f:
                        np.savez_compressed(f,points_camera_m=p,points_base_m=posed,closest_surface_base_m=closest,
                            error_m=error,normal_base=normal,triangle_id=ids,color_px=pixels,ROI_margin_px=border)
                    print(json.dumps(dict(kind=kind,frame=frame,region=name,p95_m=row['p95_m'],median_m=row['median_m'])),flush=True)
            corners=data['camera_corners_m'];base=data['base_corners_m']
            D_m=float(np.linalg.norm(transform_points(corners[3:],T)[0]-base[3]))
            image=pixel_residual(T,base,data['corner_normalized'],training['color_focal_px'],training['color_from_depth'])
            image_error=np.linalg.norm(image,axis=1);table=[]
            for frame in range(1,4):
                p=data[f'table_{frame}'];plane=abs(p@data['table_normal_camera']+float(data['table_offset_m']))<.0025
                error=abs(transform_points(p[plane],T)[:,2]+.698);table.append(dict(frame=frame,**stats(error)))
            flags=dict(wrist_all_frames=all(r['passed_full_ROI'] for r in regions if r['region']=='wrist'),
                housing_temporal_repeats=all(r['passed_full_ROI'] for r in regions if r['region']=='housing' and r['frame']>1),
                heldout_D_metric=D_m<=CRITERIA['heldout_D_distance_m'],heldout_D_image=image_error[3]<=CRITERIA['image_error_px'],
                ABC_image=np.max(image_error[:3])<=CRITERIA['image_error_px'],
                table_all_frames=all(r['p95_m']<=CRITERIA['table_p95_m'] for r in table),
                optimization_did_not_hit_limits=not c['parameter_limit_reached'] if kind=='refined' else True)
            flags={key:bool(value) for key,value in flags.items()}
            results.append(dict(kind=kind,base_from_depth_camera=T.tolist(),regions=regions,
                heldout_D_distance_m=D_m,image_corner_errors_px=image_error.tolist(),table_checks=table,checks=flags,
                observed_geometry_checks_passed=all(flags.values())))
        assert sha256(candidate)==before
        report=dict(analysis_completed=True,registration_validated=False,execution_eligible=False,
            candidate_sha256=before,criteria=CRITERIA,results=results,
            candidate_not_changed_by_validation=True,primary_ROIs_not_filtered_by_residual=True,
            training_manifest_sha256=sha256(dataset/'training_manifest.json'),validation_manifest_sha256=sha256(dataset/'validation_manifest.json'),
            physical_uncertainty_bound_m=None,hardware_control=False,can_opened=False,camera_opened=False,inference_requests=0,
            residual_cache_reused=bool(residual_cache),cache_nominal_only=cache_nominal_only,hardware_io_attempts=attempts,source_sha256=sha256(__file__))
    with (out/'summary.json').open('x') as f:json.dump(report,f,indent=2,allow_nan=False)
    print(json.dumps({k:v for k,v in report.items() if k!='results'}))
    for r in results:print(json.dumps(dict(kind=r['kind'],checks=r['checks'],heldout_D_distance_m=r['heldout_D_distance_m'],image_corner_errors_px=r['image_corner_errors_px'])))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--dataset',required=True);p.add_argument('--candidate',required=True);p.add_argument('--output',required=True);p.add_argument('--residual-cache');p.add_argument('--cache-nominal-only',action='store_true')
    a=p.parse_args();validate(a.dataset,a.candidate,a.output,a.residual_cache,a.cache_nominal_only)
