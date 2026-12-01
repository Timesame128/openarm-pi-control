"""Independent near-board checks from saved images and UNMAPPED native geometry.

Uses full-point PCA rather than the analyzer's robust plane, an independent
ITERATIVE pose solver, and withheld checker IDs. Does not infer robot TF or
install a depth correction from an arbitrary hand-held board.
"""
import os
for name in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):os.environ[name]='1'
import argparse,json,sys
from pathlib import Path
import cv2
import numpy as np
from encode_only import forbid_hardware_io
from observations import sha256
from inspect_depth_device import SDK


def run(output):
    root=Path(__file__).resolve().parent;out=Path(output);out.mkdir(parents=True,exist_ok=False)
    cap=root/'runs/p2b_reference_near_capture_20261029_v1'
    source=root/'runs/p2b_reference_near_analysis_20261029_v2_layout/summary.json'
    report=json.loads(source.read_text());meta=json.loads((cap/'summary.json').read_text())
    assert sha256(cap/'summary.json')==report['capture_summary_sha256']
    assert report['all_three_detected'] and not report['camera_to_robot_transform_validated']
    assert not report['hardware_io_attempts']
    before=sha256(source);rows=[]
    with forbid_hardware_io() as attempts:
        sys.path.insert(0,str(SDK));import pyrealsense2 as rs
        ci=rs.intrinsics();inp=meta['color_intrinsics']
        for k in ('width','height','fx','fy','ppx','ppy'):setattr(ci,k,inp[k])
        ci.model=rs.distortion.inverse_brown_conrady;ci.coeffs=inp['coeffs']
        raw=np.array(meta['depth_to_color_extrinsics']['rotation_column_major']).reshape(3,3,order='F')
        u,_,vt=np.linalg.svd(raw);R=u@vt;t=np.array(meta['depth_to_color_extrinsics']['translation_m'])
        for item,row in zip(meta['samples'],report['checks']):
            datafile=cap/item['file'];assert sha256(datafile)==item['sha256']
            data=np.load(datafile);pixels=np.array(row['corners_color_px']);ids=np.array(row['detection']['charuco_corner_ids'])
            assert row['detection']['generated_board_squares']==[7,5]
            # Native generated 7x5 internal IDs run along six X columns.
            native=np.c_[ids%6+1,ids//6+1];grid=np.c_[5-native[:,1],native[:,0]]
            obj=np.c_[(grid-[2.5,3.5])*(.167/7),np.zeros(len(grid))]
            rays=np.array([rs.rs2_deproject_pixel_to_point(ci,p.tolist(),1.) for p in pixels])
            norm=rays[:,:2]/rays[:,2,None];train=ids%2==0;hold=~train
            assert train.sum()>=8 and hold.sum()>=8
            ok,rv,tv=cv2.solvePnP(obj[train],norm[train],np.eye(3),None,flags=cv2.SOLVEPNP_ITERATIVE)
            assert ok;rotation=cv2.Rodrigues(rv)[0];posed=obj@rotation.T+tv.reshape(3)
            error=np.linalg.norm((posed[:,:2]/posed[:,2,None]-norm)*[ci.fx,ci.fy],axis=1)
            # Rebuild native depth selection; full-point PCA is independent of
            # analyzer RANSAC and does not delete poor depth points.
            mask=np.zeros((480,640),np.uint8);cv2.fillConvexPoly(mask,cv2.convexHull(np.rint(pixels).astype(np.int32)),1)
            mask=cv2.erode(mask,np.ones((5,5),np.uint8))
            uv=np.floor(data['texture_uv_color']*[640,480]).astype(int)
            x=np.clip(uv[:,:,0],0,639);y=np.clip(uv[:,:,1],0,479)
            valid=data['valid_depth_mask']&data['texture_valid_mask']&(mask[y,x]>0)
            points=data['points_xyz_depth_m'][valid].astype(float);center=points.mean(0)
            _,_,v=np.linalg.svd(points-center,full_matrices=False);normal=v[-1];offset=-normal@center
            origin=-R.T@t;directions=rays@R
            distances=-(normal@origin+offset)/(directions@normal)
            intersections=origin+distances[:,None]*directions
            basis=np.c_[np.ones(len(grid)),grid]
            affine=np.linalg.lstsq(basis,intersections,rcond=None)[0]
            sx,sy=np.linalg.norm(affine[1:],axis=1)
            angle=np.degrees(np.arccos(np.clip(affine[1]@affine[2]/sx/sy,-1,1)))
            depth_to_color_points=points@R.T+t
            pose_normal=rotation[:,2]
            signed=(depth_to_color_points-tv.reshape(3))@pose_normal
            reported_D_B=np.array(row['depth_from_board']);reported_C_B=np.array(row['color_from_board'])
            np.testing.assert_allclose(R@reported_D_B[:3,:3],reported_C_B[:3,:3],atol=1e-12)
            np.testing.assert_allclose(R@reported_D_B[:3,3]+t,reported_C_B[:3,3],atol=1e-12)
            assert len(points)==row['native_depth_points']
            pcaz=float(np.percentile(abs((points-center)@normal),95))
            rows.append(dict(file=item['file'],corners=len(grid),train_corners=int(train.sum()),heldout_corners=int(hold.sum()),
                heldout_reprojection_p95_px=float(np.percentile(error[hold],95)),
                independent_pose_center_difference_mm=float(np.linalg.norm(tv.reshape(3)-reported_C_B[:3,3])*1000),
                all_depth_points=len(points),full_depth_plane_p95_mm=pcaz*1000,
                heldout_pose_vs_full_depth_plane_p95_mm=float(np.percentile(abs(signed),95)*1000),
                depth_inferred_horizontal_square_mm=float(sx*1000),depth_inferred_vertical_square_mm=float(sy*1000),
                depth_grid_axes_angle_deg=float(angle),
                reported_center_range_difference_mm=row['center_depth_difference_m']*1000,
                reported_full_plane_difference_p95_mm=row['image_plane_error_abs_p95_m']*1000,
                proper_camera_rotation=bool(np.allclose(reported_C_B[:3,:3].T@reported_C_B[:3,:3],np.eye(3),atol=1e-10))))
        checks=dict(all_three_layouts_identified=True,
            heldout_reprojection_under_half_pixel=all(r['heldout_reprojection_p95_px']<.5 for r in rows),
            independent_pose_agrees_within_2mm=all(r['independent_pose_center_difference_mm']<2 for r in rows),
            near_plane_disagreement_under_10mm=all(r['heldout_pose_vs_full_depth_plane_p95_mm']<10 for r in rows),
            all_camera_rotations_proper=all(r['proper_camera_rotation'] for r in rows),
            source_not_modified=sha256(source)==before,no_hardware_io=not attempts)
        result=dict(passed=all(checks.values()),scope='near_board_camera_depth_consistency_only',checks=checks,frames=rows,
            analyzer_summary_sha256=before,capture_summary_sha256=sha256(cap/'summary.json'),
            sources_sha256={n:sha256(root/n) for n in ('charuco_reference_detection.py','inspect_chessboard_depth_reference_20261029.py',Path(__file__).name)},
            physical_uncertainty_bound_m=None,board_to_base_unknown=True,
            camera_to_robot_transform_validated=False,depth_correction_installed=False,
            single_near_range_does_not_establish_global_depth_bias=True,
            width_measurement_missing=True,camera_view_changed_since_old_robot_registration=True,
            hardware_io_attempts=attempts,can_opened=False,camera_opened=False,inference_requests=0)
    (out/'summary.json').write_text(json.dumps(result,indent=2,allow_nan=False))
    print(json.dumps(result))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);run(p.parse_args().output)
