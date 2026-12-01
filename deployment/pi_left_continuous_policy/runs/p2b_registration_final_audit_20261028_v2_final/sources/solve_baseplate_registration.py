"""Explicit original-baseplate corner calibration from saved RGB-D, no device.

Color rays use the manufacturer's inverse-Brown deprojection and the actual
depth/color rigid transform. Corners are intersections with the OBSERVED plate
plane, not the table, to avoid mixing across an 8 mm edge. Arm CAD is held out.
"""
import os
for _name in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):os.environ[_name]='1'
import argparse,json
from pathlib import Path
import sys
import cv2
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from camera_registration import fit_correspondences,apply_transform
from encode_only import forbid_hardware_io
from inspect_depth_device import SDK
from observations import sha256
from analyze_p2_task_progress_20261028 import write_rgb_png


def plane_fit(points):
    rng=np.random.default_rng(4401);best=None;count=0
    for _ in range(800):
        a,b,c=points[rng.choice(len(points),3,replace=False)]
        n=np.cross(b-a,c-a);length=np.linalg.norm(n)
        if length<1e-9:continue
        n/=length;d=-n@a;ok=abs(points@n+d)<.0025
        if ok.sum()>count:count=ok.sum();best=ok
    for _ in range(3):
        center=points[best].mean(0);_,_,vt=np.linalg.svd(points[best]-center,full_matrices=False);n=vt[-1]
        d=-n@center;best=abs(points@n+d)<.0025
    if d<0:n=-n;d=-d
    return n,float(d),best


def run(output):
    root=Path(__file__).resolve().parent;out=Path(output);out.mkdir(parents=True,exist_ok=False)
    capture=root/'runs/p2b_registration_static_20261028_v2_corners/rgbd'
    geometry=root/'runs/p2b_registration_geometry_20261028_v3_corners'
    meta=json.loads((capture/'summary.json').read_text());data=np.load(capture/'rgbd_3.npz')
    with forbid_hardware_io() as attempts:
        # Three independently visible virtual sharp corners of the plate TOP.
        # The fourth/back corner is partly occluded and is NOT a fit/validation
        # point. No candidate projection is used to choose these pixels.
        features=json.loads((root/'runs/p2b_plate_features_20261028_v3_edges/summary.json').read_text())
        lines={line['index']:np.array(line['endpoints']) for line in features['image_detected_lines']}
        def intersect(a,b):
            p=a[:2];v=a[2:]-p;q=b[:2];w=b[2:]-q
            parameter=np.linalg.solve(np.column_stack([v,-w]),q-p)[0]
            return p+parameter*v
        # Actual LSD TOP-face borders, selected on the original RGB zoom:
        # AB=13, BC=8, CD=16, DA=3. The bottom/thickness border (2) is excluded.
        pixels=np.array([intersect(lines[13],lines[3]),intersect(lines[13],lines[8]),intersect(lines[8],lines[16])])
        base=np.array([[.095,.064,-.690],[-.155,.064,-.690],[-.155,-.126,-.690]])
        polygon=np.rint(np.vstack([pixels,intersect(lines[16],lines[3])])).astype(np.int32)
        mask=np.zeros((480,640),np.uint8);cv2.fillPoly(mask,[polygon],1)
        # Erase edges: their depth is a mixture of plate and lower table.
        mask=cv2.erode(mask,np.ones((5,5),np.uint8))
        xyz=data['points_xyz_depth_m'];uv=np.floor(data['texture_uv_color']*[640,480]).astype(int)
        ix=np.clip(uv[:,:,0],0,639);iy=np.clip(uv[:,:,1],0,479)
        good=data['valid_depth_mask']&data['texture_valid_mask']&(mask[iy,ix]>0)
        points=xyz[good].astype(float)
        # Large, independently visible metal table gives the horizontal normal.
        # The base is level/fixed and its 8 mm plate rests on that table. This
        # removes a noisy unconstrained plane fit through sparse holes/brackets;
        # it does NOT reuse the old approximate shoulder/table height.
        table_polygon=np.array([[160,268],[245,245],[291,274],[280,315],[230,341],[173,313]],np.int32)
        tm=np.zeros((480,640),np.uint8);cv2.fillPoly(tm,[table_polygon],1)
        table_good=data['valid_depth_mask']&data['texture_valid_mask']&(tm[iy,ix]>0)
        table_points=xyz[table_good].astype(float)
        n,table_d,table_inliers=plane_fit(table_points);d=table_d-.008
        inliers=abs(points@n+d)<.003
        sys.path.insert(0,str(SDK));import pyrealsense2 as rs
        intr=rs.intrinsics();inp=meta['color_intrinsics']
        for key in ('width','height','fx','fy','ppx','ppy'):setattr(intr,key,inp[key])
        intr.coeffs=inp['coeffs'];intr.model=rs.distortion.inverse_brown_conrady
        ext=meta['depth_to_color_extrinsics'];R=np.array(ext['rotation_column_major']).reshape(3,3,order='F');t=np.array(ext['translation_m'])
        origin=-R.T@t;camera=[]
        for pixel in pixels:
            ray=R.T@np.array(rs.rs2_deproject_pixel_to_point(intr,pixel.tolist(),1.))
            distance=-(n@origin+d)/(n@ray);camera.append(origin+distance*ray)
        camera=np.array(camera);T=fit_correspondences(camera,base)
        arm=np.load(geometry/'robot_surface.npz');model=arm['points_base_m']
        # Current-view left-arm polygon is independent of plate corner fitting.
        arm_polygon=np.array([[294,199],[291,167],[306,144],[318,95],[338,0],[384,0],[358,110],[332,165],[321,187]],np.int32)
        am=np.zeros((480,640),np.uint8);cv2.fillPoly(am,[arm_polygon],1)
        ok=data['valid_depth_mask']&data['texture_valid_mask']&(am[iy,ix]>0)
        held=xyz[ok][::3].astype(float);dist,labels=cKDTree(model).query(apply_transform(held,T))
        residual=apply_transform(camera,T)-base
        # Resolve the rectangle's 180 degree label alternative through held-out
        # arm geometry, not the plate fit itself (same rectangular dimensions).
        alternative=base.copy();alternative[:,:2]=2*np.array([-.03,-.031])-alternative[:,:2]
        other=fit_correspondences(camera,alternative);alt_dist,_=cKDTree(model).query(apply_transform(held,other))
        regions={
            'gripper_housing':[[309,160],[319,154],[330,161],[319,174],[309,171]],
            'finger_tip_visible_patch':[[299,192],[303,190],[306,197],[303,202],[299,201]],
            'wrist_visible_patch':[[316,143],[320,137],[327,143],[326,150],[320,153]]}
        named=[]
        for name,poly in regions.items():
            selected=np.zeros((480,640),np.uint8);cv2.fillPoly(selected,[np.array(poly,np.int32)],1)
            ok_region=data['valid_depth_mask']&data['texture_valid_mask']&(selected[iy,ix]>0)
            observed=xyz[ok_region].astype(float)
            error,_=cKDTree(model).query(apply_transform(observed,T))
            named.append(dict(name=name,pixel_polygon=poly,points=len(observed),median_m=float(np.median(error)),
                p95_m=float(np.percentile(error,95)),maximum_m=float(error.max()),used_in_fit=False))
        dimensions=[np.linalg.norm(camera[1]-camera[0]),np.linalg.norm(camera[2]-camera[1])]
        image=data['color_rgb'].copy();cv2.polylines(image,[polygon],True,(255,150,0),1)
        for x,y in uv[good][inliers][::8]:cv2.circle(image,(int(x),int(y)),1,(255,255,0),-1)
        for k,(x,y) in enumerate(pixels):
            cv2.circle(image,(round(x),round(y)),4,(0,255,0),1);cv2.putText(image,'ABC'[k],(round(x)+5,round(y)),cv2.FONT_HERSHEY_SIMPLEX,.45,(0,255,0),1)
        cv2.polylines(image,[arm_polygon],True,(0,255,255),1);write_rgb_png(out/'corner_correspondences.png',image)
        report=dict(analysis_completed=True,validated=False,hardware_control=False,can_opened=False,camera_opened=False,
            inference_requests=0,source_frame='d436_depth_optical_frame',target_frame='openarm_left_base_link',
            base_from_depth_camera=T.tolist(),corner_color_pixels=pixels.tolist(),corner_base_m=base.tolist(),corner_camera_m=camera.tolist(),
            corner_labels='A leftmost, B nearest, C rightmost; fourth/back corner occluded and excluded',
            corner_extraction='intersections of actual top-face image line segments; bottom/thickness edge excluded',
            selected_image_line_indices=[13,8,16,3],features_sha256=sha256(root/'runs/p2b_plate_features_20261028_v3_edges/summary.json'),
            measured_edges_m=dimensions,official_edges_m=[.25,.19],
            scale_check_errors_m=(np.array(dimensions)-[.25,.19]).tolist(),
            corner_residual_norms_m=np.linalg.norm(residual,axis=1).tolist(),
            plate_plane_camera=dict(normal=n.tolist(),offset_m=d,selected_points=len(points),inliers=int(inliers.sum()),
                residual_p95_m=float(np.percentile(abs(points[inliers]@n+d),95))),
            table_plane_camera=dict(normal=n.tolist(),offset_m=table_d,selected_points=len(table_points),inliers=int(table_inliers.sum()),
                residual_p95_m=float(np.percentile(abs(table_points[table_inliers]@n+table_d),95)),pixel_polygon=table_polygon.tolist()),
            plate_plane_constraint='observed metal table normal and observed table offset minus original CAD 8mm plate thickness; no manual table height',
            heldout_arm_points=len(held),heldout_arm_median_m=float(np.median(dist)),heldout_arm_p95_m=float(np.percentile(dist,95)),
            heldout_arm_fraction_within_1cm=float(np.mean(dist<.01)),
            named_heldout_regions=named,
            alternative_180deg_arm_median_m=float(np.median(alt_dist)),alternative_180deg_arm_p95_m=float(np.percentile(alt_dist,95)),
            alternative_base_from_depth_camera=other.tolist(),
            camera_serial_sha256=meta['serial_sha256'],view_epoch='p2b_registration_static_20261028_v2_corners',
            source_frame_sha256=meta['samples'][2]['sha256'],capture_sha256=sha256(capture/'summary.json'),
            geometry_sha256=sha256(geometry/'summary.json'),original_CAD_plate_top_z_base_m=-.69,
            statistical_residual_is_not_a_physical_error_bound=True,position_uncertainty_bound_m=None,
            hardware_io_attempts=attempts,solver_sha256=sha256(__file__))
    with (out/'summary.json').open('x') as f:json.dump(report,f,indent=2,allow_nan=False)
    print(json.dumps(report));return report


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);a=p.parse_args();run(a.output)
