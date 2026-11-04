"""Saved-data audit of candidate frames/metrics/read-only provenance.

passed means the diagnostic was consistent and correctly REFUSED release.
It never changes a candidate to validated and never opens a device.
"""
import os
for _name in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):os.environ[_name]='1'
import argparse
import json
from pathlib import Path
import shutil
import cv2
import numpy as np
from scipy.spatial import cKDTree
from depth_environment import register_observations
from encode_only import forbid_hardware_io
from execution_journal import verify_journal
from observations import sha256


def audit(output):
    root=Path(__file__).resolve().parent;output=Path(output);output.mkdir(parents=True,exist_ok=False)
    capture=root/'runs/p2b_registration_static_20261028_v1'
    geometry=root/'runs/p2b_registration_geometry_20261028_v2_static'
    run=root/'runs/p2b_camera_registration_20261028_v2_static'
    environment=root/'runs/p2b_registration_environment_20261028_v1'
    read=lambda p:json.loads(p.read_text());d=read(run/'summary.json');g=read(geometry/'summary.json')
    s=read(capture/'summary.json');owner=read(capture/'owner/summary.json');meta=read(capture/'rgbd/summary.json')
    with forbid_hardware_io() as attempts:
        assert d['diagnostic_sha256']==sha256(root/'diagnose_camera_registration.py')
        assert d['solver_sha256']==sha256(root/'camera_registration.py')
        assert d['source_capture_sha256']==s['capture_summary_sha256']==sha256(capture/'rgbd/summary.json')
        assert d['source_geometry_sha256']==sha256(geometry/'summary.json')
        assert g['state_sha256']==s['owner_summary_sha256']==sha256(capture/'owner/summary.json')
        assert g['static_capture_summary_sha256']==sha256(capture/'summary.json')
        assert g['mesh_sha256']==sha256(geometry/'robot_surface.npz')
        assert g['fixed_pedestal_sha256']==sha256(geometry/'fixed_pedestal_surface.npz')
        assert s['passed'] and s['static_pose_time_association_bounded'] and owner['passed']
        assert owner['control_frames_transmitted']==0 and not owner['right_arm_read']
        assert owner['link_after']['linkinfo']['info_data']['state']=='ERROR-ACTIVE'
        assert not owner['frame_audit']['unexpected']
        for k in ('mit','enable','disable'):assert owner['frame_audit']['counts'].get(k,0)==0
        journal=verify_journal(capture/'owner/readonly_events.jsonl')
        events=[json.loads(l) for l in (capture/'owner/readonly_events.jsonl').read_text().splitlines()]
        states=[e['data']['feedback'] for e in events]
        assert len(states)==owner['distinct_snapshots']==journal['records']
        assert all(r['motor_status_codes']==[0]*8 and r['generation']==0 and r['interface']=='can1' for r in states)
        np.testing.assert_allclose(np.ptp([r['qpos_rad'] for r in states],axis=0),s['joint_ranges_rad'],atol=0,rtol=0)
        gaps=[]
        for f,pair in zip(meta['samples'],s['frame_pairs']):
            assert sha256(capture/'rgbd'/f['file'])==f['sha256']==pair['frame_sha256']
            stamp=round(f['depth_timestamp_ms']*1e6)
            nearest=min(states,key=lambda r:abs(r['timestamp_ns']-stamp))
            assert nearest==pair['feedback'];gap=abs(stamp-nearest['timestamp_ns'])/1e6
            assert gap==pair['nearest_timestamp_gap_ms'];gaps.append(gap)
        assert max(gaps)==s['maximum_pair_gap_ms']<=100
        assert len(d['candidates'])==72 and d['alternative_candidates']
        matrix=np.array(d['best_candidate']['base_from_depth_camera']);maximum_rigid_error=0.
        for c in d['candidates']:
            T=np.array(c['base_from_depth_camera']);R=T[:3,:3]
            np.testing.assert_allclose(R.T@R,np.eye(3),atol=2e-14)
            assert abs(np.linalg.det(R)-1)<2e-14
            np.testing.assert_array_equal(T[3],[0,0,0,1])
            maximum_rigid_error=max(maximum_rigid_error,float(np.max(abs(R.T@R-np.eye(3)))))
        raw=np.load(capture/'rgbd/rgbd_3.npz');p=raw['points_xyz_depth_m']
        mask=raw['valid_depth_mask'];native=p[mask][::10].astype(float)
        placed=native@matrix[:3,:3].T+matrix[:3,3]
        recovered=(placed-matrix[:3,3])@matrix[:3,:3]
        inverse_error=float(np.max(abs(recovered-native)));assert inverse_error<1e-13
        ann=read(root/'registration_pixel_annotation_20261028.json')
        assert sha256(root/'registration_pixel_annotation_20261028.json')==d['pixel_annotation_sha256']
        assert ann['frame_sha256']==d['source_frame_sha256']==meta['samples'][2]['sha256']
        scene=read(environment/'scene_rgbd_3.json')
        uv=np.floor(raw['texture_uv_color']*[640,480]).astype(int)
        ix=np.clip(uv[:,:,0],0,639);iy=np.clip(uv[:,:,1],0,479)
        roi=np.zeros((480,640),np.uint8);cv2.fillPoly(roi,[np.array(ann['left_arm_polygon'],np.int32)],1)
        plane=scene['planes'][0];height=p@np.array(plane['normal_camera'])+plane['offset_m']
        points=p[mask&raw['texture_valid_mask']&(roi[iy,ix]>0)&(height>.045)&(height<.67)]
        _,ids=np.unique(np.floor(points/.003).astype(int),axis=0,return_index=True);points=points[ids]
        held=points[np.arange(len(points))%3==0].astype(float)
        model=np.load(geometry/'robot_surface.npz')['points_base_m']
        distances,_=cKDTree(model).query(held@matrix[:3,:3].T+matrix[:3,3])
        heldout_p95=float(np.percentile(distances,95))
        assert abs(heldout_p95-d['best_candidate']['heldout_p95_m'])<1e-12
        assert not d['validated'] and not d['release_decision']['validated']
        candidate=dict(source_frame=d['source_frame'],target_frame=d['target_frame'],
            camera_serial_sha256=d['camera_serial_sha256'],view_epoch=d['view_epoch'],
            base_from_depth_camera=matrix.tolist(),validated=False,independent_validation=False,
            observability_rank=d['surface_observability']['rank'],validated_frame_sha256=None,
            evidence_sha256=sha256(run/'summary.json'),position_uncertainty_bound_m=None,
            purpose='DIAGNOSTIC ONLY; do not install as robot camera calibration')
        rejected=None
        try:register_observations(scene,candidate,now_ns=scene['receipt_ns'])
        except ValueError as exc:rejected=str(exc)
        assert rejected=='Full camera/arm transform lacks independent validation'
        with (output/'registration_candidate.json').open('x') as f:json.dump(candidate,f,indent=2)
        sources=output/'sources';sources.mkdir()
        for name in ['camera_registration.py','diagnose_camera_registration.py','export_registration_geometry.py',
                     'capture_registration_static.py','test_camera_registration.py','registration_pixel_annotation_20261028.json',
                     'audit_camera_registration.py']:
            shutil.copyfile(root/name,sources/name)
        result=dict(passed=True,scope='Diagnostic consistency and correct release refusal; NOT calibration qualification',
            registration_validated=False,hardware_control=False,can_opened=False,camera_opened=False,
            control_frames=0,right_arm_read=False,inference_requests=0,query_snapshots=len(states),
            query_frame_counts=owner['frame_audit']['counts'],journal=journal,
            maximum_camera_encoder_pair_gap_ms=max(gaps),joint_ranges_rad=s['joint_ranges_rad'],
            maximum_SO3_orthonormal_error=maximum_rigid_error,maximum_inverse_roundtrip_error_m=inverse_error,
            independently_recomputed_heldout_p95_m=heldout_p95,
            original_gate_rejects_candidate=rejected,old_transform_not_installed=True,
            diagnostic_sha256=sha256(run/'summary.json'),static_capture_sha256=sha256(capture/'summary.json'),
            geometry_sha256=sha256(geometry/'summary.json'),environment_sha256=sha256(environment/'summary.json'),
            candidate_sha256=sha256(output/'registration_candidate.json'),hardware_io_attempts=attempts,
            source_snapshots_sha256={p.name:sha256(p) for p in sources.iterdir()})
    with (output/'summary.json').open('x') as f:json.dump(result,f,indent=2,allow_nan=False)
    print(json.dumps(result));return result


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);a=p.parse_args();audit(a.output)
