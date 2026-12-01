"""Separate current-epoch hold-out frames, paired read-only state, exact meshes."""
import os
for n in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):os.environ[n]='1'
import argparse,json,xml.etree.ElementTree as ET
from pathlib import Path
import cv2
import numpy as np
from encode_only import forbid_hardware_io
from observations import sha256
from registration_refinement import ClosestSurface
from camera_registration import apply_transform
from fixed_reference_mesh import nested_dae_triangles
from inspect_base_fixed_reference_20261029 import origin
from solve_current_base_reference_20261029 import selected_points,summary_error,PILLAR_HELD,PILLAR_LOWER,TABLE_HELD
from analyze_p2_task_progress_20261028 import write_rgb_png

REGIONS=dict(wrist=[[232,289],[244,289],[246,304],[233,307]],
    housing=[[221,312],[246,311],[255,322],[246,331],[218,331]])


def run(output,inspect_only=False):
    root=Path(__file__).resolve().parent;out=Path(output);out.mkdir(parents=True,exist_ok=False)
    candidate=root/'runs/p2b_base_reference_solve_20261029_v2_table_regions/summary.json'
    saved=json.loads(candidate.read_text());cap=root/'runs/p2b_base_reference_validation_capture_20261029_v1'
    static=json.loads((cap/'summary.json').read_text());meta=json.loads((cap/'rgbd/summary.json').read_text())
    owner=json.loads((cap/'owner/summary.json').read_text())
    old_geo=json.loads((root/'runs/p2b_registration_geometry_20261028_v4_D_visible/summary.json').read_text())
    assert static['passed'] and static['static_pose_time_association_bounded']
    assert sha256(cap/'owner/summary.json')==static['owner_summary_sha256']
    assert owner['passed'] and owner['control_frames_transmitted']==0
    assert owner['final']['motor_status_codes']==[0]*8
    for pair in static['frame_pairs']:
        delta=np.array(pair['feedback']['qpos_rad'])-np.array(old_geo['qpos_rad'])
        assert np.max(abs(delta))<=2*25/65535
    data=np.load(cap/'rgbd/rgbd_3.npz');image=data['color_rgb'].copy()
    for i,(name,poly) in enumerate(REGIONS.items()):
        color=(255,0,0) if i==0 else (0,255,0)
        cv2.polylines(image,[np.array(poly,np.int32)],True,color,1)
        cv2.putText(image,name,tuple(poly[0]),cv2.FONT_HERSHEY_SIMPLEX,.3,color,1)
    write_rgb_png(out/'heldout_parts_zoom.png',cv2.resize(image[240:355,180:285],None,fx=5,fy=5,interpolation=cv2.INTER_NEAREST))
    if inspect_only:
        (out/'annotations.json').write_text(json.dumps(dict(regions=REGIONS,source_frame_sha256=meta['samples'][2]['sha256']),indent=2))
        print(json.dumps(dict(inspection_prepared=True,output=str(out))));return
    with forbid_hardware_io() as attempts:
        meshpath=root/'runs/p2b_registration_refinement_data_20261028_v1/visual_mesh.npz'
        meshmeta=json.loads((meshpath.parent/'training_manifest.json').read_text())
        assert sha256(meshpath)==meshmeta['mesh_sha256']
        arm=np.load(meshpath);arm_surface=ClosestSurface(arm['triangles_base_m'])
        feat=root/'runs/p2b_base_reference_features_20261029_v1';fixed=json.loads((feat/'summary.json').read_text())
        assembly=ET.fromstring(Path(fixed['assembly']).read_text());visual=assembly.find("link[@name='openarm_body_link0']/visual")
        path=Path(visual.find('geometry/mesh').get('filename'));scale=np.fromstring(visual.find('geometry/mesh').get('scale'),sep=' ')
        pieces=[]
        for tri,T in nested_dae_triangles(path):
            assert np.allclose(T[3],[0,0,0,1],atol=1e-12)
            pieces.append((tri@T[:3,:3].T+T[:3,3])*scale)
        body=np.concatenate(pieces);T=np.array(fixed['left_from_body'])@origin(visual.find('origin'))
        body=body@T[:3,:3].T+T[:3,3]
        length=np.linalg.norm(np.cross(body[:,1]-body[:,0],body[:,2]-body[:,0]),axis=1)
        body=body[length>1e-12];body_surface=ClosestSurface(body)
        results=[]
        for pose in saved['poses']:
            T=np.array(pose['base_from_depth_camera']);rows=[]
            for frame,item in enumerate(meta['samples'],1):
                source=cap/'rgbd'/item['file'];assert sha256(source)==item['sha256'];data=np.load(source)
                for name,poly in list(REGIONS.items())+[('upper_pillar',PILLAR_HELD),('lower_pillar',PILLAR_LOWER)]:
                    p=selected_points(data,poly);posed=apply_transform(p,T)
                    surface=arm_surface if name in REGIONS else body_surface
                    e,closest,_,ids=surface.query(posed)
                    row=dict(frame=frame,region=name,**summary_error(e),passed=bool(np.percentile(e,95)<=.010),full_ROI_retained=True)
                    if name in REGIONS:
                        labels=arm['triangle_link_id'][ids];row['nearest_link_counts']={str(arm['link_names'][i]):int(np.sum(labels==i)) for i in np.unique(labels)}
                    rows.append(row)
                    with (out/f"{pose['method']}_{name}_{frame}.npz").open('xb') as f:
                        np.savez_compressed(f,points_camera_m=p,points_base_m=posed,error_m=e,closest_base_m=closest,triangle_id=ids)
                table=selected_points(data,TABLE_HELD);error=abs(apply_transform(table,T)[:,2]+.698)
                rows.append(dict(frame=frame,region='table',**summary_error(error),passed=bool(np.percentile(error,95)<=.010),full_ROI_retained=True))
            results.append(dict(method=pose['method'],base_from_depth_camera=T.tolist(),regions=rows,
                heldout_checks_passed=all(r['passed'] for r in rows)))
            print(json.dumps(dict(method=pose['method'],regions=rows)),flush=True)
        result=dict(analysis_completed=True,results=results,registration_validated=False,execution_eligible=False,
            physical_uncertainty_bound_m=None,candidate_sha256=sha256(candidate),static_capture_sha256=sha256(cap/'summary.json'),
            validation_capture_sha256=sha256(cap/'rgbd/summary.json'),read_only_owner_sha256=sha256(cap/'owner/summary.json'),
            pose_association_maximum_gap_ms=static['maximum_pair_gap_ms'],current_pose_matches_saved_visual_mesh_within_encoder_steps=2,
            corrected_arm_mesh_sha256=sha256(meshpath),body_visual_file=str(path),body_visual_sha256=sha256(path),body_visual_triangles=len(body),
            annotations=REGIONS,full_ROIs_not_filtered_by_residual=True,source_sha256=sha256(__file__),
            hardware_control=False,can_opened=False,camera_opened=False,inference_requests=0,hardware_io_attempts=attempts)
    (out/'summary.json').write_text(json.dumps(result,indent=2,allow_nan=False));print(json.dumps({k:v for k,v in result.items() if k!='results'}))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);p.add_argument('--inspect-only',action='store_true')
    a=p.parse_args();run(a.output,a.inspect_only)
