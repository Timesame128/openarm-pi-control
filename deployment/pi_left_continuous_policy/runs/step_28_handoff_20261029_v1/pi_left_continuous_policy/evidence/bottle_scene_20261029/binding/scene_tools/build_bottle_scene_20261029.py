"""Bind current bottle observations and approximate static collision geometry."""
import json,math
from pathlib import Path
import numpy as np
from observations import sha256
from runtime_scope import canonical


def build(output):
    root=Path(__file__).resolve().parent;out=Path(output);out.mkdir(parents=True,exist_ok=False)
    depth=root/'runs/bottle_scene_rgbd_20261029_v1';view=root/'runs/bottle_scene_capture_20261029_v2_view'
    reference=depth/'nominal_reference_before_view_change.json';ref=json.loads(reference.read_text())
    capture=json.loads((view/'summary.json').read_text());assert capture['passed'] and capture['control_frames_transmitted']==0
    centers=[];details=[]
    for i in (1,2,3):
        f=depth/f'rgbd_{i}.npz'
        with np.load(f,allow_pickle=False) as z:
            im=z['color_rgb'].astype(float);h,w,_=im.shape;yy,xx=np.mgrid[:h,:w]
            # Visible red body-label sliver before the camera move; cap depth
            # was missing/background and is deliberately excluded.
            label=(xx>=248)&(xx<=259)&(yy>=240)&(yy<=264)&(im[:,:,0]>100)&(im[:,:,0]>1.4*im[:,:,1])&(im[:,:,0]>1.4*im[:,:,2])
            uv=z['texture_uv_color'];x=np.clip((uv[:,:,0]*w).astype(int),0,w-1);y=np.clip((uv[:,:,1]*h).astype(int),0,h-1)
            pts=z['points_xyz_depth_m'][z['texture_valid_mask']&z['valid_depth_mask']&label[y,x]]
            if len(pts)<10:raise ValueError('Insufficient body-label depth')
            surface=np.median(pts,axis=0)
            for pose in ref['poses']:
                T=np.asarray(pose['base_from_depth_camera']);point=T[:3,:3]@surface+T[:3,3]
                radial=point[:2]-T[:2,3];radial/=np.linalg.norm(radial)
                centers.append(point[:2]+.0325*radial)
            details.append(dict(file=str(f),sha256=sha256(f),label_depth_points=len(pts),surface_camera_m=surface.tolist()))
    xy=np.median(centers,axis=0)
    table_z=-.674;height=.165;bottle_h=.20;radius=(.065/2+.015)/math.cos(math.pi/32)
    # Retain the existing world anchor and the later recorded20cm edge
    # estimate. These nominal obstacles are separate from policy input/state.
    front=.028477084383999145+.20-.010
    platform=[[x,y,z] for x in (front,1.5) for y in (-1.5,1.5) for z in (-.724,table_z+height+.034)]
    bottle=[[xy[0]+radius*math.cos(a),xy[1]+radius*math.sin(a),z]
            for z in (table_z+height-.01,table_z+height+bottle_h+.01) for a in np.arange(32)*2*np.pi/32]
    scene=dict(schema='pi05_task_scene_input_v1',frame='openarm_left_base_link',
        target_description='upright empty water bottle with the red cap and red body label',
        target_dimensions_m=dict(height=.20,diameter=.065),support_height_m=height,
        target_visibility='bottle_body_and_gripper_visible_after_operator_camera_adjustment',
        scene_geometry_basis='nominal supervised-approach model; operator height/edge and pre-view-change RGBD label surface',
        camera_robot_registration_validated=False,metric_uncertainty_bound_m=None,
        camera_only_moved_objects_and_arm_retained=True,
        policy_target_coordinates_supplied=False,policy_state_frame_changed=False,
        nominal_body_center_xy_base_m=xy.tolist(),geometry_estimates=details,
        registered_reference_sha256=sha256(reference),
        current_view_summary=str(view/'summary.json'),current_view_summary_sha256=sha256(view/'summary.json'),
        current_pose_state=str(view/'pose_state.json'),current_pose_sha256=sha256(view/'pose_state.json'),
        objects=[dict(name='wood_platform',role='obstacle',vertices_base_m=platform),
                 dict(name='red_cap_bottle',role='target',vertices_base_m=bottle)])
    scene['scene_sha256']=canonical(scene)
    (out/'scene_context.json').write_text(json.dumps(scene,indent=2))
    print(json.dumps({'scene_context':str(out/'scene_context.json'),'scene_sha256':scene['scene_sha256'],
        'target_center_xy_nominal_m':xy.tolist(),'support_height_m':height,'new_motor_commands':0}))


if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);build(p.parse_args().output)
