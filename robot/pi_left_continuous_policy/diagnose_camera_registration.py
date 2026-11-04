"""Saved RGB-D/CAD multi-start diagnostic, never emits an approved transform.

The pixel polygon is a human image annotation of visible LEFT robot geometry,
not a bottle position. Nominal table height is initialization only. Surface ICP
has no independent landmark identity and cannot self-certify camera calibration.
"""
import os
for _name in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):os.environ[_name]='1'
import argparse
import json
from pathlib import Path
import time
import cv2
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from camera_registration import apply_transform,plane_seed,trimmed_icp,surface_observability,evaluate_release
from encode_only import forbid_hardware_io
from observations import sha256
from analyze_p2_task_progress_20261028 import write_rgb_png


def select_points(path,plane,annotation):
    if sha256(path)!=annotation['frame_sha256']:raise ValueError('Pixel annotation belongs to a different camera frame')
    a=np.load(path);p=a['points_xyz_depth_m'];uv=a['texture_uv_color'];rgb=a['color_rgb']
    xy=np.floor(uv*np.array([640,480])).astype(int)
    polygon=np.asarray(annotation['left_arm_polygon'],np.int32)
    mask=np.zeros((480,640),np.uint8);cv2.fillPoly(mask,[polygon],1)
    valid=a['valid_depth_mask']&a['texture_valid_mask']
    ix=np.clip(xy[:,:,0],0,639);iy=np.clip(xy[:,:,1],0,479)
    h=p@np.asarray(plane['normal_camera'])+plane['offset_m']
    selected=valid&(mask[iy,ix]>0)&(h>.045)&(h<.67)
    ids=np.flatnonzero(selected.ravel());points=p.reshape(-1,3)[ids]
    # Spatial downsampling separates fitting density from native pixel count.
    _,unique=np.unique(np.floor(points/.003).astype(int),axis=0,return_index=True)
    ids=ids[unique];points=p.reshape(-1,3)[ids]
    return points,xy.reshape(-1,2)[ids],rgb,polygon


def run(output,geometry,capture,environment,annotation):
    output=Path(output);output.mkdir(exist_ok=False,parents=True);began=time.monotonic()
    geometry=Path(geometry);capture=Path(capture);environment=Path(environment)
    cad=np.load(geometry/'robot_surface.npz');model=cad['points_base_m'];normals=cad['normals_base'];labels=cad['labels']
    scene=json.loads((environment/'scene_rgbd_3.json').read_text());plane=scene['planes'][0]
    annotation_path=Path(annotation);annotation=json.loads(annotation_path.read_text())
    points,xy,rgb,polygon=select_points(capture/'rgbd_3.npz',plane,annotation)
    fit=points[np.arange(len(points))%3!=0];held=points[np.arange(len(points))%3==0]
    # Gripper housing/ends give translation initialization. Sweep orientation;
    # never silently fix the unobservable plane yaw/XY to zero.
    height=fit@np.asarray(plane['normal_camera'])+plane['offset_m']
    anchor=fit[(height>.08)&(height<.23)]
    if len(anchor)<20 or len(fit)<150:raise ValueError('Insufficient visible left-arm depth')
    center=model[labels>=7].mean(axis=0);candidates=[]
    with forbid_hardware_io() as attempts:
        for yaw in np.linspace(-np.pi,np.pi,72,endpoint=False):
            initial=plane_seed(plane['normal_camera'],yaw,plane['offset_m'])
            projected=apply_transform(anchor,initial).mean(axis=0)
            initial[:2,3]+=center[:2]-projected[:2]
            transform,metrics,dist,ids=trimmed_icp(fit,model,initial,iterations=55,max_distance_m=.05,trim_fraction=.8)
            # A wrong CAD link can produce an apparently good local ICP result.
            # Keep the table discrepancy as evidence, NOT a hidden hard anchor.
            tilt=float(np.rad2deg(np.arccos(np.clip(transform[2,:3]@np.asarray(plane['normal_camera']),-1,1))))
            plane_z=transform[2,3]-plane['offset_m']*(transform[2,:3]@np.asarray(plane['normal_camera']))
            d,_=cKDTree(model).query(apply_transform(held,transform),workers=1)
            metrics.update(heldout_p95_m=float(np.percentile(d,95)),heldout_median_m=float(np.median(d)),
                nominal_table_z_discrepancy_m=float(plane_z+.674),table_tilt_deg=tilt)
            # Ranking includes the approximate mount prior; list residual-only
            # ranking too, so this prior cannot manufacture a claimed solution.
            score=metrics['median_m']+.2*metrics['p90_m']+.1*abs(plane_z+.674)+.0003*tilt
            candidates.append(dict(initial_yaw_deg=float(np.rad2deg(yaw)),score=score,base_from_depth_camera=transform.tolist(),**metrics))
    candidates.sort(key=lambda x:x['score']);best=candidates[0];T=np.array(best['base_from_depth_camera'])
    aligned=apply_transform(fit,T);d,ids=cKDTree(model).query(aligned);good=d<.01
    observed=surface_observability(aligned[good],normals[ids[good]])
    alternatives=[]
    for c in candidates[1:]:
        M=np.array(c['base_from_depth_camera']);angle=np.rad2deg(Rotation.from_matrix(M[:3,:3]@T[:3,:3].T).magnitude())
        shift=np.linalg.norm(M[:3,3]-T[:3,3])
        if (angle>5 or shift>.025) and c['score']<=best['score']*1.2+.001:
            alternatives.append(dict(initial_yaw_deg=c['initial_yaw_deg'],score=c['score'],rotation_difference_deg=float(angle),translation_difference_m=float(shift)))
    geom=json.loads((geometry/'summary.json').read_text())
    # The fixed pedestal is a separate physical structure, not used by ICP or
    # candidate ranking. A mismatch is evidence AGAINST a calibration claim.
    fixed_validation=None
    if (geometry/'fixed_pedestal_surface.npz').exists():
        fixed=np.load(geometry/'fixed_pedestal_surface.npz')['points_base_m'];fixed_tree=cKDTree(fixed)
        raw=np.load(capture/'rgbd_3.npz');p=raw['points_xyz_depth_m'];uvc=raw['texture_uv_color']
        pix=np.floor(uvc*[640,480]).astype(int);ix=np.clip(pix[:,:,0],0,639);iy=np.clip(pix[:,:,1],0,479)
        mask=np.zeros((480,640),np.uint8)
        fixed_polygon=np.asarray(annotation['fixed_pedestal_polygon'],np.int32)
        cv2.fillPoly(mask,[fixed_polygon],1)
        ok=raw['valid_depth_mask']&raw['texture_valid_mask']&(mask[iy,ix]>0)
        fixed_observation=p[ok][::4]
        fixed_d,_=fixed_tree.query(apply_transform(fixed_observation,T))
        fixed_validation=dict(points=len(fixed_observation),pixel_polygon=fixed_polygon.tolist(),
            median_m=float(np.median(fixed_d)),p95_m=float(np.percentile(fixed_d,95)),
            fraction_within_1cm=float(np.mean(fixed_d<=.01)),
            used_in_fit=False,used_in_candidate_ranking=False,
            independently_identified_cad_landmarks=False,
            passed=bool(np.percentile(fixed_d,95)<=.01))
        for c in candidates:
            fixed_d,_=fixed_tree.query(apply_transform(fixed_observation,np.array(c['base_from_depth_camera'])))
            c['fixed_pedestal_validation_median_m']=float(np.median(fixed_d))
            c['fixed_pedestal_validation_p95_m']=float(np.percentile(fixed_d,95))
    release=evaluate_release(observability_rank=observed['rank'],independent_validation=False,
        synchronized_pose=geom.get('static_pose_time_association_bounded',False),alternative_ambiguous=bool(alternatives),
        heldout_p95_m=best['heldout_p95_m'],uncertainty_bound_m=None)
    # Color overlay is from ACTUAL RGB. Green dots show selected depth texture
    # pixels; projected CAD is cyan with no occlusion/semantic accuracy claim.
    overlay=rgb.copy();cv2.polylines(overlay,[polygon],True,(255,180,0),1)
    for x,y in xy[::4]:cv2.circle(overlay,(int(x),int(y)),1,(0,255,0),-1)
    meta=json.loads((capture/'summary.json').read_text());i=meta['depth_intrinsics']
    camera=(model-T[:3,3])@T[:3,:3];inside=camera[:,2]>.1
    uv=np.c_[camera[:,0]/camera[:,2]*i['fx']+i['ppx'],camera[:,1]/camera[:,2]*i['fy']+i['ppy']]
    # Convert depth pixel through the actual factory transform/distortion by SDK.
    # For this diagnostic, draw projected native DEPTH onto depth image instead.
    depth=np.load(capture/'rgbd_3.npz')['depth_z16'];gray=np.clip(depth.astype(float)/1500*255,0,255).astype(np.uint8)
    depth_overlay=np.repeat(gray[:,:,None],3,axis=2)
    for x,y in uv[inside][::3]:
        if 0<=x<640 and 0<=y<480:cv2.circle(depth_overlay,(int(x),int(y)),1,(0,255,255),-1)
    write_rgb_png(output/'selection_rgb.png',overlay);write_rgb_png(output/'candidate_on_native_depth.png',depth_overlay)
    result=dict(schema='pi05_camera_arm_registration_diagnostic_v1',analysis_completed=True,validated=False,
        hardware_control=False,can_opened=False,camera_opened=False,inference_requests=0,
        source_frame='d436_depth_optical_frame',target_frame='openarm_left_base_link',
        source_capture_sha256=sha256(capture/'summary.json'),source_geometry_sha256=sha256(geometry/'summary.json'),
        pixel_annotation_sha256=sha256(annotation_path),
        source_frame_sha256=scene['frame_sha256'],view_epoch=scene['view_epoch'],camera_serial_sha256=scene['camera_serial_sha256'],
        camera_points_selected=len(points),fit_points=len(fit),heldout_points=len(held),
        pixel_polygon=polygon.tolist(),pixel_annotation_is_calibration_only=True,supplied_bottle_xyz_used=False,
        plane_used_only_for_initialization_and_diagnostic_ranking=True,nominal_table_z_m=-.674,
        table_plane_semantics_independently_verified=False,encoder_depth_synchronized=False,
        static_pose_time_association_bounded=geom.get('static_pose_time_association_bounded',False),
        fixed_pedestal_validation=fixed_validation,
        source_time_gap_s=abs(geom['state_timestamp_ns']-scene['receipt_ns'])/1e9,
        best_candidate=best,alternative_candidates=alternatives,surface_observability=observed,
        release_decision=release,position_uncertainty_bound_m=None,
        heldout_means_spatial_pixels_not_independent_landmark_accuracy=True,
        candidates=candidates,elapsed_s=time.monotonic()-began,hardware_io_attempts=attempts,
        next_required='Independent identified robot-frame landmarks and synchronized static encoder/depth capture; no motor move required',
        diagnostic_sha256=sha256(Path(__file__)),solver_sha256=sha256(Path(__file__).with_name('camera_registration.py')))
    with (output/'summary.json').open('x') as f:json.dump(result,f,indent=2,allow_nan=False)
    print(json.dumps({k:v for k,v in result.items() if k!='candidates'}))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);p.add_argument('--geometry',required=True);p.add_argument('--capture',required=True);p.add_argument('--environment',required=True);p.add_argument('--annotation',required=True);a=p.parse_args();run(a.output,a.geometry,a.capture,a.environment,a.annotation)
