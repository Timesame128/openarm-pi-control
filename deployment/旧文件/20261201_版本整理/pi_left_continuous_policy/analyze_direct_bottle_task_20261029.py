"""Analyse the one recorded direct task run; never replays it on hardware.

Keep the failed run and the operator's 'shaking in place' report unchanged.
Encoder FK is a model estimate. Control-byte checks below establish the
recorded commands, not external measurement of visible bottle progress.
"""
import os
for key in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ[key] = '1'
import argparse
import ast
from collections import Counter
import json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from encode_only import forbid_hardware_io
from execution_journal import verify_journal
from observations import sha256


def statistics(values):
    values = np.asarray(values, float)
    return dict(minimum=float(values.min()), median=float(np.median(values)),
                maximum=float(values.max()), mean=float(values.mean())) if len(values) else None


def analyze(output):
    root = Path(__file__).resolve().parent
    run = root / 'runs/direct_bottle_task_hardware_20261029_v1'
    prep = root / 'runs/direct_bottle_task_preparation_20261029_v1/preparation.json'
    output = Path(output); output.mkdir(parents=True, exist_ok=False)
    report = json.loads((run / 'summary.json').read_text())
    assert not report['passed'] and report['owner']['disabled_confirmed']
    assert not report['owner']['return_completed']
    prefix = 'Future swept/braking model collision bound: '
    assert prefix in report['error']
    # Parse only the literal dictionary embedded by the unchanged guard.
    bounds = ast.literal_eval(report['error'].split(prefix, 1)[1].rsplit(')', 1)[0][:-1])
    with forbid_hardware_io() as attempts:
        from active_runtime import load_preparation
        p, bundle = load_preparation(prep)
        events = [json.loads(s) for s in (run / 'runtime_events.jsonl').read_text().splitlines()]
        pipe = [json.loads(s) for s in (run / 'pipeline/pipeline_events.jsonl').read_text().splitlines()]
        journals = {name: verify_journal(run / path) for name, path in (
            ('owner', 'runtime_events.jsonl'), ('pipeline', 'pipeline/pipeline_events.jsonl'))}
        assert all(v['passed'] for v in journals.values())
        prepared = [e['data'] for e in events if e['kind'] == 'dispatch_prepared']
        outcomes = {e['data']['command_id']: e for e in events if e['kind'] == 'dispatch_result'}
        rows = [d for d in prepared if d['phase'] == 'RUNNING']
        refs = np.asarray([d['encoded']['sampled_reference_raw'] for d in rows])
        actual = np.asarray([d['feedback']['qpos_rad'] for d in rows])
        poses = np.asarray([bundle['g'].model.fk(bundle['registration'].model_q(q[:7])) for q in actual])
        refposes = np.asarray([bundle['g'].model.fk(bundle['registration'].model_q(q[:7])) for q in refs])
        xyz = poses[:, :3, 3]; refxyz = refposes[:, :3, 3]
        effective = [d for d in rows if d['sample']['source_kind'] == 'action_shadow']
        props = [d['sample']['reference_proposal'] for d in effective]
        pauses = np.asarray([d['sample']['reference_proposal']['following_paused_axes'] for d in rows])
        requests = [e['data'] for e in pipe if e['kind'] == 'active_request']
        receipts = [e['data']['receipt'] for e in pipe if e['kind'] in ('active_response','active_response_after_suspend')]
        ticks = [e['data']['event'] for e in pipe if e['kind'] == 'active_buffer_tick']
        source_rows = [(d['sample']['sequence'],d['sample']['row']) for d in effective]
        offered = [(e['sequence'],e['row']) for e in ticks if e['kind'] == 'action_shadow']
        assert len(offered) == len(set(offered))
        assert set(source_rows) <= set(offered)
        native = report['native_audit']; assert not native['errors'] and not native['unexpected']
        assert native['counts']['mit'] == report['actual_can_frames'] == 8*len(prepared)
        peaks = np.zeros(8); decoded_error = 0.
        for d in prepared:
            assert outcomes[d['command_id']]['data']['passed']
            s = d['feedback']
            for i, packet in enumerate(d['packets']):
                assert packet['can_id'] == packet['motor_id'] == i+1
                b = bytes.fromhex(packet['payload_hex'])
                lim = bundle['modules']['execution_core'].oa.Motor.get_limit_param(bundle['modules']['execution_core'].TYPES[i])
                q = ((b[0]<<8)|b[1])*2*lim.pMax/65535-lim.pMax
                v = ((b[2]<<4)|(b[3]>>4))*2*lim.vMax/4095-lim.vMax
                kp = (((b[3]&15)<<8)|b[4])*500/4095
                kd = ((b[5]<<4)|(b[6]>>4))*5/4095
                ff = (((b[6]&15)<<8)|b[7])*2*lim.tMax/4095-lim.tMax
                nominal = kp*(q-s['qpos_rad'][i])+kd*(v-s['qvel_rad_s'][i])+ff
                assert abs(nominal) <= p['plan']['command_budget_nm'][i]+1e-9
                decoded_error = max(decoded_error, abs(nominal-packet['nominal_nm']))
                peaks[i] = max(peaks[i], abs(nominal))
        rotations = [np.linalg.norm(Rotation.from_matrix(t[:3,:3]@poses[0,:3,:3].T).as_rotvec()) for t in poses]
        deltas = np.asarray([d['native_delta'][:3] for d in props])
        required = dict(self_distance_m=.004,pedestal_distance_m=.004,table_height_m=.036,right_reserved_distance_m=.022)
        failed = [k for k in required if bounds[k] < required[k]]
        assert failed == ['table_height_m']
        result = dict(analysis_completed=True, record_checks_passed=True,
            original_run_passed=report['passed'], original_error=report['error'],
            task_approach_completed=False, human_observation='没看到，原地颤抖',
            human_confirmation_source='Direct response call_e45e45ffaeb24b33b7abebd28ad5751d',
            returned=False, all_eight_disabled=True, automatic_retry=False,
            actual_mit_packets=report['actual_can_frames'], byte_decoded_packets=8*len(prepared),
            decoded_nominal_error_nm=decoded_error, peak_decoded_nominal_nm=peaks.tolist(),
            real_policy_responses=len(receipts), real_policy_requests=len(requests),
            running_ticks=len(rows), effective_arm_ticks=len(effective),
            consumed_buffer_rows=len(offered), offered_rows_without_encoded_policy_dispatch=len(set(offered)-set(source_rows)),
            running_time_span_s=(rows[-1]['encoded']['timestamp_ns']-rows[0]['encoded']['timestamp_ns'])/1e9,
            actual_joint_peak_to_peak_deg=np.rad2deg(np.ptp(actual,axis=0)).tolist(),
            reference_joint_peak_to_peak_deg=np.rad2deg(np.ptp(refs,axis=0)).tolist(),
            maximum_arm_tracking_deg=float(np.rad2deg(max(report['maximum_tracking_error_rad'][:7]))),
            nominal_FK_TCP_start_m=xyz[0].tolist(), nominal_FK_TCP_last_active_m=xyz[-1].tolist(),
            nominal_FK_TCP_delta_mm=((xyz[-1]-xyz[0])*1000).tolist(),
            nominal_FK_TCP_max_distance_mm=float(np.linalg.norm(xyz-xyz[0],axis=1).max()*1000),
            nominal_FK_reference_TCP_max_distance_mm=float(np.linalg.norm(refxyz-refxyz[0],axis=1).max()*1000),
            nominal_FK_TCP_rotation_max_deg=float(np.rad2deg(max(rotations))),
            nominal_FK_is_not_external_metrology=True,
            effective_native_translation_mm=(np.mean(deltas,axis=0)*1000).tolist(),
            effective_native_translation_norm_mm=statistics(np.linalg.norm(deltas,axis=1)*1000),
            weighted_twist_projection_fraction=statistics([d['task_twist_projection_fraction'] for d in props]),
            following_pause_ticks=pauses.sum(axis=0).tolist(),
            effective_native_negative_X_fraction=float(np.mean(deltas[:,0]<0)),
            effective_native_negative_Z_fraction=float(np.mean(deltas[:,2]<0)),
            inference_RTT_ms=statistics([(r['received_ns']-r['before_send_ns'])/1e6 for r in receipts]),
            source_to_response_ms=statistics([(r['received_ns']-r['observation_ns'])/1e6 for r in receipts]),
            rejected_model_lower_bounds_m=bounds, required_with_existing_extra_clearance_m=required,
            rejected_bound_keys=failed, model_table_shortfall_mm=(required['table_height_m']-bounds['table_height_m'])*1000,
            journals=journals, hardware_io_attempts=attempts, new_CAN_frames=0, new_inference_requests=0,
            source_sha256=sha256(__file__), input_sha256={str(f):sha256(f) for f in (
                prep,run/'summary.json',run/'runtime_events.jsonl',run/'pipeline/pipeline_events.jsonl')})
        np.savez_compressed(output/'nominal_tcp_trajectory.npz',actual_raw=actual,reference_raw=refs,
                            tcp_from_encoder=xyz,tcp_reference=refxyz)
    (output/'summary.json').write_text(json.dumps(result,indent=2,ensure_ascii=False,allow_nan=False))
    print(json.dumps(result,ensure_ascii=False))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(); parser.add_argument('--output',required=True)
    analyze(parser.parse_args().output)
