"""Independent image/CAD pose hypothesis, cross-checked against saved depth.

No depth is used to fit this pose. Four image boundary lines yield four virtual
rectangle corners; the back corner is extrapolated, not directly observed.
Never promote a low reprojection residual to a physical accuracy certificate.
"""
import os
for _name in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):os.environ[_name]='1'
import argparse,json,sys
from pathlib import Path
import cv2
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from camera_registration import apply_transform
from encode_only import forbid_hardware_io
from inspect_depth_device import SDK
from observations import sha256


def run(output):
    root=Path(__file__).resolve().parent;out=Path(output);out.mkdir(parents=True,exist_ok=False)
    cap=root/'runs/p2b_registration_static_20261028_v2_corners/rgbd'
    geom=root/'runs/p2b_registration_geometry_20261028_v3_corners'
    source=root/'runs/p2b_baseplate_registration_20261028_v3_parallel/summary.json'
    d=json.loads(source.read_text());meta=json.loads((cap/'summary.json').read_text());a=np.load(cap/'rgbd_3.npz')
    feat=json.loads((root/'runs/p2b_plate_features_20261028_v3_edges/summary.json').read_text())
    lines={x['index']:np.array(x['endpoints']) for x in feat['image_detected_lines']}
    def intersect(a,b):return a[:2]+np.linalg.solve(np.c_[a[2:]-a[:2],-(b[2:]-b[:2])],b[:2]-a[:2])[0]*(a[2:]-a[:2])
    pixels=np.vstack([d['corner_color_pixels'],intersect(lines[16],lines[3])])
    world=np.vstack([d['corner_base_m'],[.095,-.126,-.69]])
    with forbid_hardware_io() as attempts:
        sys.path.insert(0,str(SDK));import pyrealsense2 as rs
        intr=rs.intrinsics();inp=meta['color_intrinsics']
        for k in ('width','height','fx','fy','ppx','ppy'):setattr(intr,k,inp[k])
        intr.model=rs.distortion.inverse_brown_conrady;intr.coeffs=inp['coeffs']
        normalized=np.array([rs.rs2_deproject_pixel_to_point(intr,p.tolist(),1.)[:2] for p in pixels],float)
        answer=cv2.solvePnPGeneric(world,normalized,np.eye(3),None,flags=cv2.SOLVEPNP_IPPE)
        ext=meta['depth_to_color_extrinsics'];C_D=np.eye(4)
        raw_R=np.array(ext['rotation_column_major']).reshape(3,3,order='F')
        # Factory SDK rotation is stored in float32. Project ONLY its rounding
        # error onto SO(3), retaining and checking the original discrepancy.
        u,_,vt=np.linalg.svd(raw_R);C_D[:3,:3]=u@vt
        rounding=float(np.max(abs(C_D[:3,:3]-raw_R)))
        if np.linalg.det(raw_R)<.999999 or rounding>2e-7:raise ValueError('Factory rotation is not a float32 proper rotation')
        C_D[:3,3]=ext['translation_m']
        model=np.load(geom/'robot_surface.npz')['points_base_m'];tree=cKDTree(model)
        uv=np.floor(a['texture_uv_color']*[640,480]).astype(int);ix=np.clip(uv[:,:,0],0,639);iy=np.clip(uv[:,:,1],0,479)
        xyz=a['points_xyz_depth_m'];valid=a['valid_depth_mask']&a['texture_valid_mask'];cases=[]
        for rvec,tvec in zip(answer[1],answer[2]):
            C_B=np.eye(4);C_B[:3,:3]=cv2.Rodrigues(rvec)[0];C_B[:3,3]=np.asarray(tvec).reshape(3)
            T=np.linalg.inv(C_B)@C_D
            predicted=world@C_B[:3,:3].T+C_B[:3,3];image=predicted[:,:2]/predicted[:,2,None]
            pxerr=np.linalg.norm((image-normalized)*[inp['fx'],inp['fy']],axis=1)
            regions=[]
            for part in d['named_heldout_regions']:
                mask=np.zeros((480,640),np.uint8);cv2.fillPoly(mask,[np.array(part['pixel_polygon'],np.int32)],1)
                observed=xyz[valid&(mask[iy,ix]>0)].astype(float)
                errors,_=tree.query(apply_transform(observed,T))
                regions.append(dict(name=part['name'],points=len(observed),median_m=float(np.median(errors)),
                    p95_m=float(np.percentile(errors,95)),maximum_m=float(errors.max()),used_in_fit=False))
            table=d['table_plane_camera'];n=np.array(table['normal']);ndot=float(T[2,:3]@n)
            table_z=T[2,3]-table['offset_m']*ndot
            cases.append(dict(base_from_depth_camera=T.tolist(),reprojection_errors_px=pxerr.tolist(),
                positive_depth=bool(np.all(predicted[:,2]>.1)),table_normal_difference_deg=float(np.rad2deg(np.arccos(np.clip(ndot,-1,1)))),
                table_z_at_plane_origin_base_m=float(table_z),nominal_table_z_base_m=-.698,
                nominal_table_z_error_m=float(table_z+.698),heldout_regions=regions))
        cases.sort(key=lambda c:np.mean(c['reprojection_errors_px']))
        report=dict(analysis_completed=True,validated=False,hardware_control=False,can_opened=False,camera_opened=False,inference_requests=0,
            source_frame='d436_depth_optical_frame',target_frame='openarm_left_base_link',solutions=cases,
            four_line_intersections_color_px=pixels.tolist(),base_landmarks_m=world.tolist(),
            fourth_corner_extrapolated_not_directly_observed=True,depth_used_in_pose_fit=False,
            sdk_inverse_brown_rays_used=True,factory_color_from_depth_direction_explicit=True,
            factory_rotation_float32_projection_max_change=rounding,
            source_depth_corner_report_sha256=sha256(source),source_frame_sha256=d['source_frame_sha256'],
            view_epoch=d['view_epoch'],camera_serial_sha256=d['camera_serial_sha256'],
            position_uncertainty_bound_m=None,hardware_io_attempts=attempts,solver_sha256=sha256(__file__))
    with (out/'summary.json').open('x') as f:json.dump(report,f,indent=2,allow_nan=False)
    print(json.dumps(report));return report


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);a=p.parse_args();run(a.output)
