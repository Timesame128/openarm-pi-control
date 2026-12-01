"""Prepare immutable, separate training/validation files from existing records.

No new image, state, inference or motor command. The optimization receives ABC
and frame1 housing only. Wrist, D, table and later frames are separate files.
"""
import os
for _name in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):os.environ[_name]='1'
import argparse,json,sys
from pathlib import Path
import xml.etree.ElementTree as ET
import cv2,mujoco
import numpy as np
from scipy.spatial.transform import Rotation
from audit_visual_surface_difference import dae_triangles
from encode_only import forbid_hardware_io,frozen_components
from inspect_depth_device import SDK
from observations import sha256

REGIONS={
    'housing':[[238,266],[247,261],[270,262],[279,268],[271,281],[247,281],[238,274]],
    'wrist':[[263,246],[272,245],[276,252],[268,258],[261,254]],
    'left_finger':[[222,288],[225,287],[227,293],[224,299],[220,299]],
    'right_finger':[[288,286],[293,286],[295,292],[292,299],[288,298]],
    'table':[[433,245],[540,245],[574,303],[439,323]]}


def write_json(path,value):
    with Path(path).open('x') as f:json.dump(value,f,indent=2,allow_nan=False)


def prepare(output):
    root=Path(__file__).resolve().parent;out=Path(output);out.mkdir(parents=True,exist_ok=False)
    source=root/'runs/p2b_registration_final_20261028_v4_mount_diagnosis/summary.json'
    previous=json.loads(source.read_text());cap=root/'runs/p2b_registration_static_20261028_v3_D_visible/rgbd'
    meta=json.loads((cap/'summary.json').read_text())
    geo=root/'runs/p2b_registration_geometry_20261028_v4_D_visible/summary.json';gmeta=json.loads(geo.read_text())
    old_visual=json.loads((root/'runs/p2b_registration_visual_source_audit_20261028_v2_triangles/summary.json').read_text())
    conventions={s['link']:s for s in old_visual['sources']}
    with forbid_hardware_io() as attempts:
        modules=frozen_components(root/'baseline_manifest.json')
        scene=modules['root']/'pi_left_bottle_task_v2_20261027_cj31od5n/approach_preparation/scene'
        g=modules['deployment_geometry'].geometry(modules['root'],scene,official_finger_geometry=True)
        q=np.array(gmeta['qpos_rad']);g.set_q(q[:7],q[7]);xml=ET.fromstring(g.xml)
        triangles=[];labels=[];names=[];assets=[]
        for _,link in g.geoms:
            elem=xml.find("link[@name='"+link+"']");mesh=elem.find('visual/geometry/mesh')
            if mesh is None or not mesh.get('filename').endswith('.dae'):raise ValueError('Missing reviewed visual mesh')
            path=Path(mesh.get('filename'));convention=conventions[link]
            assert sha256(path)==convention['visual_sha256']
            transpose=convention['chosen_node_matrix_transposed'];scale=np.array([float(v) for v in mesh.get('scale','1 1 1').split()])
            tri=np.vstack([p@(t.T if transpose else t)[:3,:3].T+(t.T if transpose else t)[:3,3] for p,t in dae_triangles(path)])*scale
            origin=elem.find('visual/origin');local=np.eye(4)
            if origin is not None:
                local[:3,3]=[float(v) for v in origin.get('xyz','0 0 0').split()]
                local[:3,:3]=Rotation.from_euler('xyz',[float(v) for v in origin.get('rpy','0 0 0').split()]).as_matrix()
            tri=tri@local[:3,:3].T+local[:3,3]
            body=mujoco.mj_name2id(g.m,mujoco.mjtObj.mjOBJ_BODY,link)
            tri=tri@g.d.xmat[body].reshape(3,3).T+g.d.xpos[body]
            good=np.linalg.norm(np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0]),axis=1)>1e-12
            tri=tri[good];triangles.append(tri);labels.append(np.full(len(tri),len(names),np.int32));names.append(link)
            assets.append(dict(link=link,file=str(path),sha256=sha256(path),triangles=len(tri),
                reviewed_node_matrix_transposed=transpose,visual_origin_matrix=local.tolist()))
        triangles=np.vstack(triangles);labels=np.concatenate(labels)
        with (out/'visual_mesh.npz').open('xb') as f:np.savez_compressed(f,triangles_base_m=triangles,triangle_link_id=labels,link_names=np.array(names))
        sets={};sources=[]
        for number,item in enumerate(meta['samples'],1):
            path=cap/item['file'];assert sha256(path)==item['sha256']
            data=np.load(path);xyz=data['points_xyz_depth_m'];uv=np.floor(data['texture_uv_color']*[640,480]).astype(int)
            x=np.clip(uv[:,:,0],0,639);y=np.clip(uv[:,:,1],0,479);valid=data['valid_depth_mask']&data['texture_valid_mask']
            for name,poly in REGIONS.items():
                mask=np.zeros((480,640),np.uint8);cv2.fillPoly(mask,[np.array(poly,np.int32)],1)
                ok=valid&(mask[y,x]>0);points=xyz[ok].astype(float)
                sets[f'{name}_{number}']=points
                sets[f'{name}_{number}_color_px']=uv[ok]
            sources.append(dict(file=str(path),sha256=sha256(path),received_host_ns=item['received_host_ns']))
        sys.path.insert(0,str(SDK));import pyrealsense2 as rs
        intr=rs.intrinsics();inp=meta['color_intrinsics']
        for name in ('width','height','fx','fy','ppx','ppy'):setattr(intr,name,inp[name])
        intr.coeffs=inp['coeffs'];intr.model=rs.distortion.inverse_brown_conrady
        rays=np.array([rs.rs2_deproject_pixel_to_point(intr,p,1.) for p in previous['corner_color_px']])
        ext=meta['depth_to_color_extrinsics'];raw=np.array(ext['rotation_column_major']).reshape(3,3,order='F')
        u,_,vt=np.linalg.svd(raw);C_D=np.eye(4);C_D[:3,:3]=u@vt;C_D[:3,3]=ext['translation_m']
        assert np.max(abs(C_D[:3,:3]-raw))<2e-7 and np.linalg.det(raw)>.999999
        housing=sets['housing_1'];_,unique=np.unique(np.floor(housing/.003).astype(int),axis=0,return_index=True)
        training=dict(housing_camera_m=housing[unique],image_abc_normalized=rays[:3,:2],
            base_abc_m=np.array(previous['corner_base_m'])[:3],color_focal_px=np.array([intr.fx,intr.fy]),
            color_from_depth=C_D,initial_base_from_depth=np.array(previous['depth_fit']['base_from_depth_camera']))
        with (out/'training.npz').open('xb') as f:np.savez_compressed(f,**training)
        validation=dict(**sets,base_corners_m=np.array(previous['corner_base_m']),camera_corners_m=np.array(previous['corner_camera_m']),
            corner_normalized=rays[:,:2],nominal_base_from_depth=np.array(previous['image_only_pnp_solutions'][0]['base_from_depth_camera']),
            table_normal_camera=np.array(previous['table_plane']['normal']),table_offset_m=np.array(previous['table_plane']['offset_m']))
        with (out/'validation.npz').open('xb') as f:np.savez_compressed(f,**validation)
        train_manifest=dict(schema='pi05_registration_refinement_training_v1',training_sha256=sha256(out/'training.npz'),
            mesh_sha256=sha256(out/'visual_mesh.npz'),objective_regions=['housing_1','image_ABC'],
            initial_pose='ABC depth pose; D excluded from initial pose fit',housing_source_points=len(housing),housing_fit_points=len(unique),
            spatial_voxel_m=.003,selection_not_based_on_residual=True,assets=assets,
            source_final_summary_sha256=sha256(source),source_geometry_sha256=sha256(geo),sources=sources,
            source_sha256=sha256(__file__),hardware_io_attempts=attempts,hardware_control=False,can_opened=False,camera_opened=False)
        write_json(out/'training_manifest.json',train_manifest)
        write_json(out/'validation_manifest.json',dict(validation_sha256=sha256(out/'validation.npz'),
            excluded_from_optimization=['D','wrist_all_frames','table_all_frames','housing_2','housing_3','fingers_all_frames'],
            pixel_regions=REGIONS,old_view_epoch=previous['view_epoch'],source_frame=previous['source_frame'],target_frame=previous['target_frame'],
            camera_serial_sha256=previous['camera_serial_sha256'],sources=sources,
            note='Temporal repeats are not independent metrology; labels were used for earlier diagnostics but not this optimization objective'))
    print(json.dumps(dict(passed=True,output=str(out),training_points=len(unique),triangles=len(triangles),
        nonidentity_visual_origins=[s for s in assets if not np.allclose(s['visual_origin_matrix'],np.eye(4))],hardware_control=False)))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);a=p.parse_args();prepare(a.output)
