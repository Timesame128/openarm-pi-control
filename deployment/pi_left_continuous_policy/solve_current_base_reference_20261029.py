"""Bind this camera epoch to original fixed baseplate, saved data only.

Image features are chosen before evaluating CAD/depth residuals. No old camera
pose is an initializer. All-four RGB PnP and ABC depth registration are separate
hypotheses; no pose is adjusted to improve the held-out pillar/table metrics.
"""
import os
for n in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):os.environ[n]='1'
import argparse,json,sys
from pathlib import Path
import cv2
import numpy as np
from encode_only import forbid_hardware_io
from observations import sha256
from inspect_depth_device import SDK
from camera_registration import fit_correspondences,apply_transform
from solve_baseplate_registration import plane_fit
from registration_refinement import ClosestSurface
from analyze_p2_task_progress_20261028 import write_rgb_png


# Image annotations on the native full-resolution frame, not bottle XYZ.
# Line IDs refer to the frozen current feature extraction report.
EDGE_IDS=dict(left=[15,19,12],back=[8],right=[11],front=[9,10])
# Bare perforated metal on the inspected image. The left foreground books and
# the right chessboard box/chair are objects, never table-plane observations.
TABLE_TRAIN=[[185,360],[250,361],[250,429],[188,430]]
TABLE_HELD=[[493,354],[548,354],[547,423],[490,422]]
PILLAR_ORIENTATION=[[299,180],[314,180],[317,278],[301,278]]
PILLAR_HELD=[[300,100],[314,100],[314,150],[299,150]]
PILLAR_LOWER=[[300,287],[317,287],[318,327],[300,327]]


def selected_points(data,poly):
    mask=np.zeros((480,640),np.uint8);cv2.fillPoly(mask,[np.array(poly,np.int32)],1)
    uv=np.floor(data['texture_uv_color']*[640,480]).astype(int)
    x=np.clip(uv[:,:,0],0,639);y=np.clip(uv[:,:,1],0,479)
    good=data['valid_depth_mask']&data['texture_valid_mask']&(mask[y,x]>0)
    return data['points_xyz_depth_m'][good].astype(float)


def summary_error(e):
    return dict(points=len(e),median_m=float(np.median(e)),p95_m=float(np.percentile(e,95)),maximum_m=float(np.max(e)))


def run(output):
    root=Path(__file__).resolve().parent;out=Path(output);out.mkdir(parents=True,exist_ok=False)
    cap=root/'runs/p2b_base_reference_capture_20261029_v1'
    features=root/'runs/p2b_base_reference_features_20261029_v1'
    meta=json.loads((cap/'summary.json').read_text());f=json.loads((features/'summary.json').read_text())
    assert f['capture_summary_sha256']==sha256(cap/'summary.json')
    with forbid_hardware_io() as attempts:
        data=np.load(cap/'rgbd_3.npz');assert sha256(cap/'rgbd_3.npz')==meta['samples'][2]['sha256']
        lines={r['index']:np.array(r['endpoints']) for r in f['image_detected_lines']}
        def line_fit(ids):
            p=np.vstack([lines[i].reshape(-1,2) for i in ids]);center=p.mean(0)
            _,_,v=np.linalg.svd(p-center,full_matrices=False);return center,v[0]
        edges={k:line_fit(ids) for k,ids in EDGE_IDS.items()}
        def intersect(k,l):
            a,v=edges[k];b,w=edges[l];return a+np.linalg.solve(np.c_[v,-w],b-a)[0]*v
        # A/B/C train the 3-D hypothesis. D is the fourth, far-right corner.
        pixels=np.array([intersect('left','front'),intersect('left','back'),intersect('right','front'),intersect('right','back')])
        base=np.array([[-.155,.064,-.690],[.095,.064,-.690],[-.155,-.126,-.690],[.095,-.126,-.690]])
        # Derive dimensional identity from archived original STL top face.
        plate=next(p for p in f['horizontal_planes'] if p['z_left_base_m']==-.69)
        np.testing.assert_allclose(np.min(base,0),plate['bounds_left_base_m'][0],atol=1e-12)
        np.testing.assert_allclose(np.max(base,0),plate['bounds_left_base_m'][1],atol=1e-12)
        sys.path.insert(0,str(SDK));import pyrealsense2 as rs
        intr=rs.intrinsics();inp=meta['color_intrinsics']
        for k in ('width','height','fx','fy','ppx','ppy'):setattr(intr,k,inp[k])
        intr.model=rs.distortion.inverse_brown_conrady;intr.coeffs=inp['coeffs']
        rays=np.array([rs.rs2_deproject_pixel_to_point(intr,p.tolist(),1.) for p in pixels])
        raw=np.array(meta['depth_to_color_extrinsics']['rotation_column_major']).reshape(3,3,order='F');u,_,vt=np.linalg.svd(raw)
        C_D=np.eye(4);C_D[:3,:3]=u@vt;C_D[:3,3]=meta['depth_to_color_extrinsics']['translation_m']
        n,d,ok=plane_fit(selected_points(data,TABLE_TRAIN));origin=-C_D[:3,:3].T@C_D[:3,3];dirs=rays@C_D[:3,:3]
        distances=-(n@origin+d-.008)/(dirs@n);camera_corners=origin+distances[:,None]*dirs
        depth_T=fit_correspondences(camera_corners[:3],base[:3])
        center=base.mean(0);answer=cv2.solvePnPGeneric(np.ascontiguousarray(base-center),np.ascontiguousarray(rays[:,:2]),
            np.eye(3),None,flags=cv2.SOLVEPNP_SQPNP)
        poses=[]
        for rv,tv in zip(answer[1],answer[2]):
            C_B=np.eye(4);C_B[:3,:3]=cv2.Rodrigues(rv)[0];C_B[:3,3]=tv.reshape(3)-C_B[:3,:3]@center
            posed=base@C_B[:3,:3].T+C_B[:3,3]
            if (posed[:,2]<=.1).any():continue
            err=np.linalg.norm((posed[:,:2]/posed[:,2,None]-rays[:,:2])*[intr.fx,intr.fy],axis=1)
            poses.append(dict(method='all_four_RGB_SQPNP',base_from_depth_camera=(np.linalg.inv(C_B)@C_D).tolist(),image_errors_px=err.tolist()))
        poses.sort(key=lambda p:np.mean(p['image_errors_px']))
        poses.insert(0,dict(method='ABC_depth_table_normal',base_from_depth_camera=depth_T.tolist(),
            heldout_D_distance_m=float(np.linalg.norm(apply_transform(camera_corners[3:],depth_T)-base[3]))))
        triangles=np.load(features/'fixed_triangles.npz')['triangles_base_m'];surface=ClosestSurface(triangles)
        for pose in poses:
            T=np.array(pose['base_from_depth_camera']);regions=[]
            for name,poly in (('orientation_only_pillar',PILLAR_ORIENTATION),('heldout_upper_pillar',PILLAR_HELD),('heldout_lower_pillar',PILLAR_LOWER)):
                points=selected_points(data,poly);error,closest,_,_=surface.query(apply_transform(points,T))
                regions.append(dict(region=name,**summary_error(error)))
                with (out/(pose['method']+'_'+name+'.npz')).open('xb') as z:
                    np.savez_compressed(z,points_camera_m=points,error_m=error,closest_base_m=closest)
            table=selected_points(data,TABLE_HELD);z=apply_transform(table,T)[:,2];error=abs(z+.698)
            # The full original held-out table ROI remains primary; robust-plane
            # diagnostics are additional, never silently filtered pass metrics.
            pose.update(fixed_CAD_checks=regions,heldout_table_full=summary_error(error),
                up_normal_dot=float(T[2,:3]@n),validated=False)
            opposite=np.eye(4);opposite[:3,:3]=np.diag([-1,-1,1]);opposite[:2,3]=2*base.mean(0)[:2]
            opposite_T=opposite@T
            ep=surface.query(apply_transform(selected_points(data,PILLAR_ORIENTATION),opposite_T))[0]
            pose['opposite_rectangle_orientation_pillar_check']=summary_error(ep)
        image=data['color_rgb'].copy()
        for name,pixel in zip('ABCD',pixels):
            pos=tuple(np.rint(pixel).astype(int));cv2.circle(image,pos,4,(0,255,0),1)
            cv2.putText(image,name,(pos[0]+4,pos[1]-3),cv2.FONT_HERSHEY_SIMPLEX,.45,(255,0,0),1)
        for poly in (TABLE_TRAIN,TABLE_HELD,PILLAR_ORIENTATION,PILLAR_HELD,PILLAR_LOWER):cv2.polylines(image,[np.array(poly,np.int32)],True,(255,200,0),1)
        write_rgb_png(out/'reference_and_validation_regions.png',image)
        report=dict(analysis_completed=True,reference_established=True,reference='official rigid 250x190x8mm pedestal plate',
            source_frame='d436_depth_optical_frame',target_frame='openarm_left_base_link',camera_serial_sha256=meta['serial_sha256'],
            view_epoch=cap.name,capture_summary_sha256=sha256(cap/'summary.json'),features_summary_sha256=sha256(features/'summary.json'),
            edge_ids=EDGE_IDS,corner_color_px=pixels.tolist(),corner_base_m=base.tolist(),camera_corners_from_depth=camera_corners.tolist(),
            calibration_annotations_not_bottle_coordinates=True,poses=poses,
            original_reference_dimensions_m=[.250,.190,.008],left_from_body=f['left_from_body'],
            frame_sha256=meta['samples'][2]['sha256'],registration_validated=False,execution_eligible=False,
            physical_uncertainty_bound_m=None,no_old_pose_initializer=True,no_depth_or_pose_residual_optimization=True,
            can_opened=False,camera_opened=False,hardware_control=False,inference_requests=0,hardware_io_attempts=attempts,
            source_sha256=sha256(__file__))
    (out/'summary.json').write_text(json.dumps(report,indent=2,allow_nan=False));print(json.dumps(report))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);run(p.parse_args().output)
