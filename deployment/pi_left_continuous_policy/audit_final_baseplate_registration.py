"""Independent file/coordinate/held-out audit; never grants a motion permit."""
import os
for _name in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):os.environ[_name]='1'
import argparse,json,shutil,sys
from pathlib import Path
import cv2
import numpy as np
from scipy.spatial import cKDTree
from encode_only import forbid_hardware_io
from execution_journal import verify_journal
from depth_environment import observed_scene,register_observations
from inspect_depth_device import SDK
from observations import sha256


def audit(output):
    root=Path(__file__).resolve().parent;out=Path(output);out.mkdir(parents=True,exist_ok=False)
    cap=root/'runs/p2b_registration_static_20261028_v3_D_visible'
    geo=root/'runs/p2b_registration_geometry_20261028_v4_D_visible'
    run=root/'runs/p2b_registration_final_20261028_v4_mount_diagnosis'
    read=lambda p:json.loads(p.read_text());d=read(run/'summary.json');meta=read(cap/'rgbd/summary.json')
    static=read(cap/'summary.json');owner=read(cap/'owner/summary.json');g=read(geo/'summary.json')
    with forbid_hardware_io() as attempts:
        assert d['source_sha256']==sha256(root/'register_final_baseplate.py')
        assert d['capture_sha256']==static['capture_summary_sha256']==sha256(cap/'rgbd/summary.json')
        assert d['geometry_sha256']==sha256(geo/'summary.json')
        assert static['owner_summary_sha256']==g['state_sha256']==sha256(cap/'owner/summary.json')
        assert g['static_capture_summary_sha256']==sha256(cap/'summary.json')
        assert sha256(geo/'robot_surface.npz')==g['mesh_sha256']
        assert d['all_four_outer_corners_observed'] and d['fit_corner_indices']==[0,1,2] and d['validation_corner_indices']==[3]
        assert owner['passed'] and owner['control_frames_transmitted']==0 and not owner['right_arm_read']
        assert not owner['frame_audit']['unexpected'] and not owner['close_errors']
        assert owner['link_after']['linkinfo']['info_data']['state']=='ERROR-ACTIVE'
        journal=verify_journal(cap/'owner/readonly_events.jsonl')
        states=[json.loads(l)['data']['feedback'] for l in (cap/'owner/readonly_events.jsonl').read_text().splitlines()]
        assert len(states)==journal['records']==owner['distinct_snapshots']
        assert all(s['motor_status_codes']==[0]*8 and s['generation']==0 for s in states)
        assert static['passed'] and static['maximum_pair_gap_ms']<=100
        for item,pair in zip(meta['samples'],static['frame_pairs']):
            assert sha256(cap/'rgbd'/item['file'])==item['sha256']==pair['frame_sha256']
            original=round(item['depth_timestamp_ms']*1e6)
            nearest=min(states,key=lambda s:abs(s['timestamp_ns']-original))
            assert nearest==pair['feedback'] and abs(nearest['timestamp_ns']-original)/1e6==pair['nearest_timestamp_gap_ms']
        chosen=d['image_only_pnp_solutions'][0];T=np.array(chosen['base_from_depth_camera']);R=T[:3,:3]
        assert chosen['positive_depth'] and max(chosen['reprojection_error_px'])<1
        np.testing.assert_allclose(R.T@R,np.eye(3),atol=2e-14);assert abs(np.linalg.det(R)-1)<2e-14
        depth_T=np.array(d['depth_fit']['base_from_depth_camera']);corners=np.array(d['corner_camera_m']);targets=np.array(d['corner_base_m'])
        actual=corners@depth_T[:3,:3].T+depth_T[:3,3];D_error=float(np.linalg.norm(actual[3]-targets[3]))
        assert abs(D_error-d['depth_fit']['heldout_D_error_m'])<1e-13 and D_error<.01
        assert depth_T[2,:3]@np.array(d['table_plane']['normal'])>.999999
        cad=np.load(geo/'robot_surface.npz');tree=cKDTree(cad['points_base_m']);frames=[]
        regions={
            'gripper_housing':[[238,266],[247,261],[270,262],[279,268],[271,281],[247,281],[238,274]],
            'wrist_visible_patch':[[263,246],[272,245],[276,252],[268,258],[261,254]]}
        last_xyz=None;last_valid=None
        for sample in meta['samples']:
            data=np.load(cap/'rgbd'/sample['file']);xyz=data['points_xyz_depth_m'];uv=np.floor(data['texture_uv_color']*[640,480]).astype(int)
            ix=np.clip(uv[:,:,0],0,639);iy=np.clip(uv[:,:,1],0,479);valid=data['valid_depth_mask']&data['texture_valid_mask']
            parts=[]
            for name,poly in regions.items():
                mask=np.zeros((480,640),np.uint8);cv2.fillPoly(mask,[np.array(poly,np.int32)],1)
                q=xyz[valid&(mask[iy,ix]>0)].astype(float);error,_=tree.query(q@R.T+T[:3,3])
                parts.append(dict(name=name,points=len(q),median_m=float(np.median(error)),p95_m=float(np.percentile(error,95))))
            frames.append(dict(file=sample['file'],parts=parts));last_xyz=xyz;last_valid=valid
        for part in frames[-1]['parts']:
            recorded=next(p for p in chosen['heldout_parts'] if p['name']==part['name'])
            assert abs(part['p95_m']-recorded['p95_m'])<1e-12
        # Independently compose factory C<-D and inverse B<-D for image check.
        sys.path.insert(0,str(SDK));import pyrealsense2 as rs
        intr=rs.intrinsics();inp=meta['color_intrinsics']
        for k in ('width','height','fx','fy','ppx','ppy'):setattr(intr,k,inp[k])
        intr.model=rs.distortion.inverse_brown_conrady;intr.coeffs=inp['coeffs']
        ext=meta['depth_to_color_extrinsics'];raw_R=np.array(ext['rotation_column_major']).reshape(3,3,order='F')
        u,_,vt=np.linalg.svd(raw_R);C_D=np.eye(4);C_D[:3,:3]=u@vt;C_D[:3,3]=ext['translation_m']
        C_B=C_D@np.linalg.inv(T);color=targets@C_B[:3,:3].T+C_B[:3,3]
        rays=np.array([rs.rs2_deproject_pixel_to_point(intr,p,1.) for p in d['corner_color_px']])
        px_error=np.linalg.norm((color[:,:2]/color[:,2,None]-rays[:,:2])*[intr.fx,intr.fy],axis=1)
        np.testing.assert_allclose(px_error,chosen['reprojection_error_px'],atol=1e-11)
        p=last_xyz[last_valid][::10].astype(float);roundtrip=((p@R.T+T[:3,3])-T[:3,3])@R
        inverse_error=float(np.max(abs(roundtrip-p)));assert inverse_error<1e-13
        # Do not invent a physical worst-case bound from these residuals.
        candidate=dict(source_frame=d['source_frame'],target_frame=d['target_frame'],
            camera_serial_sha256=d['camera_serial_sha256'],view_epoch=d['view_epoch'],
            base_from_depth_camera=T.tolist(),validated=False,independent_validation=False,
            observability_rank=6,validated_frame_sha256=None,evidence_sha256=sha256(run/'summary.json'),
            position_uncertainty_bound_m=None,purpose='Nominal calibrated estimate only; held-out arm accuracy not qualified')
        scene=observed_scene(p,receipt_ns=meta['samples'][2]['received_host_ns'],camera_sha256=d['camera_serial_sha256'],
            frame_sha256=d['frame_sha256'],frame_id=d['source_frame'],view_epoch=d['view_epoch'],valid_fraction=meta['samples'][2]['bounded_valid_fraction'])
        rejected=None
        try:register_observations(scene,candidate,now_ns=scene['receipt_ns'])
        except ValueError as exc:rejected=str(exc)
        assert rejected=='Full camera/arm transform lacks independent validation'
        with (out/'nominal_registration_NOT_RELEASED.json').open('x') as f:json.dump(candidate,f,indent=2)
        sources=out/'sources';sources.mkdir()
        for name in ('register_final_baseplate.py','camera_registration.py','capture_registration_static.py',
                     'export_registration_geometry.py','inspect_final_plate.py','solve_baseplate_registration.py',
                     'audit_final_baseplate_registration.py','test_camera_registration.py'):
            shutil.copyfile(root/name,sources/name)
        result=dict(passed=True,scope='Coordinate/source/held-out audit; passing audit is not passing calibration',
            coordinate_estimate_established=True,registration_validated=False,qualification_passed=False,
            reasons=['Held-out gripper housing P95 exceeds diagnostic 10mm criterion',
                     'Held-out wrist P95 exceeds diagnostic 10mm criterion','Physical worst-case registration uncertainty not bounded'],
            final_summary_sha256=sha256(run/'summary.json'),static_capture_sha256=sha256(cap/'summary.json'),
            geometry_sha256=sha256(geo/'summary.json'),nominal_registration_sha256=sha256(out/'nominal_registration_NOT_RELEASED.json'),
            source_snapshots_sha256={p.name:sha256(p) for p in sources.iterdir()},
            final_query_snapshots=len(states),query_frame_counts=owner['frame_audit']['counts'],journal=journal,
            maximum_camera_encoder_pair_gap_ms=static['maximum_pair_gap_ms'],joint_ranges_rad=static['joint_ranges_rad'],
            heldout_D_error_m=D_error,independent_reprojection_errors_px=px_error.tolist(),
            maximum_inverse_roundtrip_error_m=inverse_error,three_saved_frame_checks=frames,
            observed_table_z_error_p95_m=chosen['actual_table_z_error_p95_m'],
            gate_refuses_nominal_registration=rejected,controller_and_zeros_unchanged=True,
            camera_opened=False,can_opened=False,hardware_control=False,control_frames=0,new_inference_requests=0,
            hardware_io_attempts=attempts)
    with (out/'summary.json').open('x') as f:json.dump(result,f,indent=2,allow_nan=False)
    print(json.dumps(result));return result


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);a=p.parse_args();audit(a.output)
