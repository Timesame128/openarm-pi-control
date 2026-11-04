"""Known 24mm chess squares -> image pose vs native depth, saved frames only.

The board is on an arbitrary box below the right arm. Its robot-frame pose is
UNKNOWN. This provides a camera/depth consistency check, never camera/arm TF.
"""
import os
for _name in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):os.environ[_name]='1'
import argparse,json,sys
from pathlib import Path
import cv2
import numpy as np
from encode_only import forbid_hardware_io
from inspect_depth_device import SDK
from observations import sha256
from analyze_p2_task_progress_20261028 import write_rgb_png
from solve_baseplate_registration import plane_fit
from chessboard_cell_reference import refine_seeded_grid
from charuco_reference_detection import detect_measured_board


def run(output,capture_path=None,auto_detection=False):
    root=Path(__file__).resolve().parent;out=Path(output);out.mkdir(parents=True,exist_ok=False)
    capture=Path(capture_path) if capture_path else root/'runs/p2b_reference_marker_capture_20261029_v1';meta=json.loads((capture/'summary.json').read_text())
    square=.167/7
    contract=dict(square_length_m=square,measurement='user measured full 7-square long edge as167mm; single solid square was24mm',
        squares_x=5,squares_y=7,internal_corners_x=4,internal_corners_y=6,
        measured_full_pattern_height_m=.167,reported_single_square_m=.024,nominal_full_pattern_width_m=5*square,
        assumes_isotropic_printing=True,full_pattern_width_independently_measured=False,
        robot_frame_board_pose_known=False,apply_depth_correction=False,apply_camera_robot_transform=False)
    with (out/'measurement_contract.json').open('x') as f:json.dump(contract,f,indent=2)
    with forbid_hardware_io() as attempts:
        sys.path.insert(0,str(SDK));import pyrealsense2 as rs
        intr=rs.intrinsics();inp=meta['color_intrinsics']
        for k in ('width','height','fx','fy','ppx','ppy'):setattr(intr,k,inp[k])
        intr.model=rs.distortion.inverse_brown_conrady;intr.coeffs=inp['coeffs']
        ext=meta['depth_to_color_extrinsics'];raw_R=np.array(ext['rotation_column_major']).reshape(3,3,order='F')
        u,_,vt=np.linalg.svd(raw_R);C_D=np.eye(4);C_D[:3,:3]=u@vt;C_D[:3,3]=ext['translation_m']
        obj=np.c_[np.mgrid[0:4,0:6].T.reshape(-1,2)*.024,np.zeros(24)];obj-=obj.mean(0)
        checks=[]
        for item in meta['samples']:
            path=capture/item['file'];assert sha256(path)==item['sha256'];data=np.load(path);rgb=data['color_rgb']
            gray=cv2.cvtColor(rgb,cv2.COLOR_RGB2GRAY);crop=gray[275:355,395:515];corners=None;used_scale=None
            for scale in (() if auto_detection else (2,4)):
                enlarged=cv2.resize(crop,None,fx=scale,fy=scale,interpolation=cv2.INTER_CUBIC)
                found,pixels=cv2.findChessboardCornersSB(enlarged,(4,6),
                    flags=cv2.CALIB_CB_EXHAUSTIVE|cv2.CALIB_CB_ACCURACY|cv2.CALIB_CB_NORMALIZE_IMAGE)
                if found:corners=np.asarray(pixels).reshape(-1,2)/scale+[395,275];used_scale=scale;break
            grid_indices=np.mgrid[1:5,1:7].T.reshape(-1,2);detection=dict(method='findChessboardCornersSB')
            if auto_detection:
                corners,grid_indices,detection=detect_measured_board(gray,square)
            elif corners is None:
                corners,grid_indices,detection=refine_seeded_grid(gray)
            if corners is None:
                checks.append(dict(file=item['file'],corners_detected=False,metric_pose_computed=False,detection=detection));continue
            obj=np.c_[(grid_indices-[2.5,3.5])*square,np.zeros(len(grid_indices))]
            rays=np.array([rs.rs2_deproject_pixel_to_point(intr,p.tolist(),1.)[:2] for p in corners])
            answer=cv2.solvePnPGeneric(np.ascontiguousarray(obj),np.ascontiguousarray(rays),np.eye(3),None,flags=cv2.SOLVEPNP_SQPNP)
            cases=[]
            for rv,tv in zip(answer[1],answer[2]):
                C_B=np.eye(4);C_B[:3,:3]=cv2.Rodrigues(rv)[0];C_B[:3,3]=np.asarray(tv).reshape(3)
                q=obj@C_B[:3,:3].T+C_B[:3,3]
                if np.any(q[:,2]<=.1):continue
                err=np.linalg.norm((q[:,:2]/q[:,2,None]-rays)*[intr.fx,intr.fy],axis=1)
                cases.append((float(np.mean(err)),err,C_B))
            if not cases:checks.append(dict(file=item['file'],corners_detected=True,metric_pose_computed=False));continue
            _,err,C_B=min(cases,key=lambda c:c[0]);D_B=np.linalg.inv(C_D)@C_B
            n=D_B[:3,2];d=-n@D_B[:3,3]
            if d<0:n=-n;d=-d
            mask=np.zeros((480,640),np.uint8);cv2.fillConvexPoly(mask,cv2.convexHull(np.rint(corners).astype(np.int32)),1)
            mask=cv2.erode(mask,np.ones((5,5),np.uint8))
            uv=np.floor(data['texture_uv_color']*[640,480]).astype(int);ix=np.clip(uv[:,:,0],0,639);iy=np.clip(uv[:,:,1],0,479)
            valid=data['valid_depth_mask']&data['texture_valid_mask']&(mask[iy,ix]>0);p=data['points_xyz_depth_m'][valid].astype(float)
            signed=p@n+d
            depth_normal,depth_d,inliers=plane_fit(p)
            center_ray=C_B[:3,3]/C_B[2,3];origin=-C_D[:3,:3].T@C_D[:3,3];ray=C_D[:3,:3].T@center_ray
            distance=-(depth_normal@origin+depth_d)/(depth_normal@ray);observed_center=origin+distance*ray
            predicted_center=D_B[:3,3]
            image=rgb.copy()
            for point in corners:cv2.circle(image,tuple(np.rint(point).astype(int)),1,(0,255,0),-1)
            image_path=out/(Path(item['file']).stem+'_corners.png');write_rgb_png(image_path,image)
            checks.append(dict(file=item['file'],corners_detected=True,corner_count=len(corners),metric_pose_computed=True,detection=detection,
                detector_scale=used_scale,original_resolution_unchanged=True,reprojection_rms_px=float(np.sqrt(np.mean(err*err))),
                reprojection_maximum_px=float(err.max()),corners_color_px=corners.tolist(),color_from_board=C_B.tolist(),
                depth_from_board=D_B.tolist(),board_plane_camera=dict(normal=n.tolist(),offset_m=float(d)),
                native_depth_points=len(p),signed_image_plane_error_median_m=float(np.median(signed)),
                image_plane_error_abs_p95_m=float(np.percentile(abs(signed),95)),
                native_plane=dict(normal=depth_normal.tolist(),offset_m=depth_d,inliers=int(inliers.sum()),
                    inlier_p95_m=float(np.percentile(abs(p[inliers]@depth_normal+depth_d),95))),
                image_center_depth_m=float(predicted_center[2]),observed_center_depth_m=float(observed_center[2]),
                center_depth_difference_m=float(predicted_center[2]-observed_center[2]),
                image_to_observed_center_depth_ratio=float(predicted_center[2]/observed_center[2]),
                image_file=image_path.name,image_sha256=sha256(image_path)))
        report=dict(analysis_completed=True,measurement_contract=contract,checks=checks,
            all_three_detected=all(c.get('corners_detected') for c in checks),hardware_control=False,can_opened=False,
            camera_opened=False,inference_requests=0,camera_to_robot_transform_validated=False,
            independent_physical_error_bound_m=None,capture_summary_sha256=sha256(capture/'summary.json'),
            hardware_io_attempts=attempts,source_sha256=sha256(__file__),lattice_helper_sha256=sha256(Path(__file__).with_name('chessboard_cell_reference.py')),
            auto_detection=auto_detection,auto_detector_sha256=sha256(Path(__file__).with_name('charuco_reference_detection.py')))
    with (out/'summary.json').open('x') as f:json.dump(report,f,indent=2,allow_nan=False)
    print(json.dumps(report))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);p.add_argument('--capture');p.add_argument('--auto-detection',action='store_true')
    a=p.parse_args();run(a.output,a.capture,a.auto_detection)
