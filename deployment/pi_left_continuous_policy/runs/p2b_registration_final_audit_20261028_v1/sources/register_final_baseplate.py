"""Final four-visible-corner calibration and genuinely held-out D check.

Pure saved data. Corner/part image selection is recorded calibration annotation,
never bottle coordinates. ABC fits 3D pose; D and arm are not part of that fit.
All-four image PnP is a separate hypothesis checked by ACTUAL observed table
points, not by a plane offset evaluated away from the observed region.
"""
import os
for _name in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):os.environ[_name]='1'
import argparse,json,sys
from pathlib import Path
import cv2
import numpy as np
from scipy.spatial import cKDTree
from scipy.optimize import minimize_scalar
from camera_registration import apply_transform,fit_correspondences
from encode_only import forbid_hardware_io
from inspect_depth_device import SDK
from observations import sha256
from solve_baseplate_registration import plane_fit
from analyze_p2_task_progress_20261028 import write_rgb_png


def run(output):
    root=Path(__file__).resolve().parent;out=Path(output);out.mkdir(parents=True,exist_ok=False)
    cap=root/'runs/p2b_registration_static_20261028_v3_D_visible/rgbd'
    geometry=root/'runs/p2b_registration_geometry_20261028_v4_D_visible'
    features=root/'runs/p2b_final_plate_features_20261028_v1/summary.json'
    meta=json.loads((cap/'summary.json').read_text());data=np.load(cap/'rgbd_3.npz')
    with forbid_hardware_io() as attempts:
        lines={d['index']:np.array(d['endpoints']) for d in json.loads(features.read_text())['image_detected_lines']}
        def joined(indices):
            points=np.vstack([lines[i].reshape(2,2) for i in indices]);c=points.mean(0)
            _,_,vt=np.linalg.svd(points-c,full_matrices=False)
            return np.r_[c-vt[0]*30,c+vt[0]*30]
        def cross(a,b):return a[:2]+np.linalg.solve(np.c_[a[2:]-a[:2],-(b[2:]-b[:2])],b[:2]-a[:2])[0]*(a[2:]-a[:2])
        left=joined([6,10]);front=joined([8,12]);right=lines[9];back=lines[3]
        pixels=np.array([cross(left,front),cross(left,back),cross(right,back),cross(right,front)])
        # This final view is from the rear of the machine. Image-near/front
        # edge is CAD -X, not +X. Check the measured upward normal explicitly;
        # a reversed corner winding can otherwise fit a plane upside-down.
        base=np.array([[-.155,.064,-.69],[.095,.064,-.69],[.095,-.126,-.69],[-.155,-.126,-.69]])
        xyz=data['points_xyz_depth_m'];uv=np.floor(data['texture_uv_color']*[640,480]).astype(int)
        ix=np.clip(uv[:,:,0],0,639);iy=np.clip(uv[:,:,1],0,479);valid=data['valid_depth_mask']&data['texture_valid_mask']
        table_poly=np.array([[433,245],[540,245],[574,303],[439,323]],np.int32)
        tm=np.zeros((480,640),np.uint8);cv2.fillPoly(tm,[table_poly],1)
        table=xyz[valid&(tm[iy,ix]>0)].astype(float);n,d,ti=plane_fit(table);plate_d=d-.008
        intr=rs_intrinsics(meta)
        import pyrealsense2 as rs
        raw_R=np.array(meta['depth_to_color_extrinsics']['rotation_column_major']).reshape(3,3,order='F')
        u,_,vt=np.linalg.svd(raw_R);R=u@vt
        if np.max(abs(R-raw_R))>2e-7 or np.linalg.det(raw_R)<.999999:raise ValueError('Invalid factory rotation')
        t=np.array(meta['depth_to_color_extrinsics']['translation_m']);origin=-R.T@t
        normalized=np.array([rs.rs2_deproject_pixel_to_point(intr,p.tolist(),1.) for p in pixels])
        corners=[]
        for ray in normalized@R:
            distance=-(n@origin+plate_d)/(n@ray);corners.append(origin+distance*ray)
        corners=np.array(corners);depth_pose=fit_correspondences(corners[:3],base[:3])
        if depth_pose[2,:3]@n<.99:raise ValueError('Corner orientation maps the measured table upward normal downward')
        d_error=float(np.linalg.norm(apply_transform(corners[3:],depth_pose)[0]-base[3]))
        edge_lengths=[float(np.linalg.norm(corners[(i+1)%4]-corners[i])) for i in range(4)]
        C_D=np.eye(4);C_D[:3,:3]=R;C_D[:3,3]=t
        # Center the planar object explicitly. SQPnP also avoids the installed
        # OpenCV5 IPPE branch's poor high-error solution for reversed winding.
        plate_origin=base.mean(axis=0)
        pnp=cv2.solvePnPGeneric(np.ascontiguousarray(base-plate_origin),np.ascontiguousarray(normalized[:,:2]),np.eye(3),None,flags=cv2.SOLVEPNP_SQPNP)
        cad=np.load(geometry/'robot_surface.npz');models=cad['points_base_m'];tree=cKDTree(models)
        regions={
            'gripper_housing':[[238,266],[247,261],[270,262],[279,268],[271,281],[247,281],[238,274]],
            'wrist_visible_patch':[[263,246],[272,245],[276,252],[268,258],[261,254]],
            'left_finger_tip':[[222,288],[225,287],[227,293],[224,299],[220,299]],
            'right_finger_tip':[[288,286],[293,286],[295,292],[292,299],[288,298]]}
        def check(T):
            part=[]
            for name,poly in regions.items():
                mask=np.zeros((480,640),np.uint8);cv2.fillPoly(mask,[np.array(poly,np.int32)],1)
                q=xyz[valid&(mask[iy,ix]>0)].astype(float)
                if len(q)<5:part.append(dict(name=name,points=len(q),passed=False,reason='Insufficient actual valid depth'));continue
                distances,_=tree.query(apply_transform(q,T))
                part.append(dict(name=name,points=len(q),median_m=float(np.median(distances)),p95_m=float(np.percentile(distances,95)),
                    maximum_m=float(distances.max()),passed=bool(np.percentile(distances,95)<=.01),used_in_fit=False))
            z=apply_transform(table[ti],T)[:,2];error=abs(z+.698)
            return dict(heldout_parts=part,actual_table_inlier_points=len(z),actual_table_z_error_median_m=float(np.median(error)),
                actual_table_z_error_p95_m=float(np.percentile(error,95)),actual_table_z_range_m=[float(z.min()),float(z.max())])
        poses=[]
        for rvec,tvec in zip(pnp[1],pnp[2]):
            C_B=np.eye(4);C_B[:3,:3]=cv2.Rodrigues(rvec)[0];C_B[:3,3]=np.asarray(tvec).reshape(3)-C_B[:3,:3]@plate_origin
            T=np.linalg.inv(C_B)@C_D;projected=base@C_B[:3,:3].T+C_B[:3,3]
            error=np.linalg.norm((projected[:,:2]/projected[:,2,None]-normalized[:,:2])*[intr.fx,intr.fy],axis=1)
            poses.append(dict(base_from_depth_camera=T.tolist(),reprojection_error_px=error.tolist(),
                positive_depth=bool(np.all(projected[:,2]>.1)),**check(T)))
        poses.sort(key=lambda s:np.mean(s['reprojection_error_px']));depth_check=check(depth_pose)
        opposite=base.copy();opposite[:,:2]=2*np.array([-.03,-.031])-opposite[:,:2]
        opposite_pose=fit_correspondences(corners[:3],opposite[:3]);opposite_check=check(opposite_pose)
        # Separate the known nominal mounting-height discrepancy from camera
        # orientation. This is a DIAGNOSTIC 1D installation estimate, not a
        # modification to the frozen model or an actuator trim. Housing alone
        # trains delta-Z; wrist/fingers remain held out and all failures remain.
        hm=np.zeros((480,640),np.uint8);cv2.fillPoly(hm,[np.array(regions['gripper_housing'],np.int32)],1)
        housing=xyz[valid&(hm[iy,ix]>0)].astype(float)
        housing_base=apply_transform(housing,depth_pose)
        housing_tree=cKDTree(models[cad['labels']==7])
        def mounting_cost(delta):
            distance,_=housing_tree.query(housing_base+[0,0,float(delta)])
            return float(np.mean(np.minimum(distance,.025)**2))
        optimum=minimize_scalar(mounting_cost,bounds=(-.04,.04),method='bounded',options={'xatol':1e-7})
        corrected=depth_pose.copy();corrected[2,3]+=float(optimum.x)
        mounting=dict(delta_z_m=float(optimum.x),estimated_shoulder_height_above_table_m=.698-float(optimum.x),
            objective=mounting_cost(optimum.x),nominal_objective=mounting_cost(0),fit_region='gripper_housing only',
            nominal_height_m=.698,model_or_controller_changed=False,validated=False,
            at_search_boundary=bool(abs(optimum.x)>.039),base_from_depth_camera=corrected.tolist(),**check(corrected))
        fitted_error=np.linalg.norm(apply_transform(corners[:3],depth_pose)-base[:3],axis=1)
        image=data['color_rgb'].copy()
        for label,(x,y) in zip('ABCD',pixels):
            cv2.circle(image,(round(x),round(y)),4,(0,255,0),1);cv2.putText(image,label,(round(x)+5,round(y)),cv2.FONT_HERSHEY_SIMPLEX,.5,(0,255,0),1)
        cv2.polylines(image,[table_poly],True,(255,200,0),1)
        write_rgb_png(out/'actual_four_corners.png',image)
        result=dict(analysis_completed=True,validated=False,coordinate_estimate_established=True,
            source_frame='d436_depth_optical_frame',target_frame='openarm_left_base_link',
            camera_serial_sha256=meta['serial_sha256'],view_epoch='p2b_registration_static_20261028_v3_D_visible',
            frame_sha256=meta['samples'][2]['sha256'],capture_sha256=sha256(cap/'summary.json'),geometry_sha256=sha256(geometry/'summary.json'),
            features_sha256=sha256(features),all_four_outer_corners_observed=True,corner_color_px=pixels.tolist(),
            corner_base_m=base.tolist(),corner_camera_m=corners.tolist(),fit_corner_indices=[0,1,2],validation_corner_indices=[3],
            depth_fit=dict(base_from_depth_camera=depth_pose.tolist(),fit_corner_errors_m=fitted_error.tolist(),
                heldout_D_error_m=d_error,heldout_D_passed=d_error<=.01,**depth_check),
            opposite_rectangle_orientation_check=opposite_check,measured_up_normal_dot=float(depth_pose[2,:3]@n),
            diagnostic_installation_height_correction=mounting,image_pose_method='centered-object SQPNP',
            measured_edges_m=edge_lengths,official_edges_m=[.25,.19,.25,.19],
            table_plane=dict(normal=n.tolist(),offset_m=d,points=len(table),inliers=int(ti.sum()),
                inlier_p95_m=float(np.percentile(abs(table[ti]@n+d),95))),
            image_only_pnp_solutions=poses,depth_not_used_in_pnp_fit=True,
            hardware_control=False,can_opened=False,camera_opened=False,new_inference_requests=0,
            position_uncertainty_bound_m=None,execution_eligible=False,
            validation_scope='RGB-D/CAD geometry checks; does not certify contact accuracy or unseen free space',
            hardware_io_attempts=attempts,source_sha256=sha256(__file__))
    with (out/'summary.json').open('x') as f:json.dump(result,f,indent=2,allow_nan=False)
    print(json.dumps(result));return result


def rs_intrinsics(meta):
    sys.path.insert(0,str(SDK));import pyrealsense2 as rs
    intr=rs.intrinsics();inp=meta['color_intrinsics']
    for k in ('width','height','fx','fy','ppx','ppy'):setattr(intr,k,inp[k])
    intr.coeffs=inp['coeffs'];intr.model=rs.distortion.inverse_brown_conrady;return intr


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);a=p.parse_args();run(a.output)
