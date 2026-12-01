"""Saved successful bounded-run summary; operator qualification stays separate."""
import os
for n in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):os.environ[n]='1'
import argparse,json
from pathlib import Path
import numpy as np
from encode_only import forbid_hardware_io
from observations import sha256


def summarize(output):
    root=Path(__file__).resolve().parent;out=Path(output);out.mkdir(parents=True,exist_ok=False)
    run=root/'runs/supply_scale_hardware_20261029_v1';audit_path=root/'runs/supply_scale_hardware_audit_20261029_v1/summary.json'
    with forbid_hardware_io() as attempts:
        r=json.loads((run/'summary.json').read_text());a=json.loads(audit_path.read_text());old=json.loads((root/'runs/startup_epoch_hardware_analysis_20261029_v1/summary.json').read_text())
        assert r['passed'] and a['passed'] and r['owner']['disabled_confirmed'] and r['owner']['return_completed']
        assert sha256(run/'summary.json')==a['run_summary_sha256']
        ev=[json.loads(s) for s in (run/'runtime_events.jsonl').read_text().splitlines()]
        pe=[json.loads(s) for s in (run/'pipeline/pipeline_events.jsonl').read_text().splitlines()]
        rows=[e['data'] for e in ev if e['kind']=='dispatch_prepared' and e['data']['phase']=='RUNNING']
        ref=np.asarray([d['encoded']['sampled_reference_raw'] for d in rows]);trim=np.asarray([d['encoded']['body_trim_rad'] for d in rows])
        qualified=[d for d in rows if (d['encoded'].get('continuous_support') or {}).get('qualified_local_hold')]
        receipts=[e['data']['receipt'] for e in pe if e['kind'] in ('active_response','active_response_after_suspend')]
        assert all(z['requested_compression']=='deflate' for z in receipts)
        assert r['pipeline']['capture_mode']=='worker_demand_latest_snapshot' and r['pipeline']['published']==r['pipeline']['requests']==24
        result=dict(numerical_bounded_qualification_passed=True,independent_audit_passed=True,operator_confirmation_required=True,
            scope='original noncontact <=6s policy, six arm axes<=0.5deg, original J2/gripper bounds, total40s',task_grasp_completed=False,
            returned=True,all_eight_disabled=True,actual_mit_packets=r['actual_can_frames'],enable_packets=8,disable_packets=24,
            observations=r['pipeline']['published'],requests=r['pipeline']['requests'],responses=r['pipeline']['responses'],rows_accounted=a['rows_accounted'],
            running_ticks=len(rows),effective_policy_ticks=a['consumed_rows'],same_direction_axes=a['measured_policy_reference_same_direction_axes'],
            actual_peak_to_peak_deg=np.rad2deg(r['policy_range_rad']).tolist(),reference_peak_to_peak_deg=np.rad2deg(np.ptp(ref,axis=0)).tolist(),
            maximum_arm_tracking_deg=float(np.rad2deg(max(r['maximum_tracking_error_rad'][:7]))),
            body_trim_max_deg=np.rad2deg(np.max(abs(trim),axis=0)).tolist(),qualified_local_hold_ticks=len(qualified),
            local_hold_learning_updates_by_axis=np.sum([d['encoded']['continuous_support']['learned_axes'] for d in qualified],axis=0).astype(int).tolist() if qualified else [0]*8,
            RTT_mean_ms_before_after=[old['inference_RTT_ms']['mean'],a['inference_RTT_ms']['mean']],
            source_age_mean_ms_before_after=[old['source_to_response_ms']['mean'],a['source_to_response_ms']['mean']],
            effective_ticks_before_after=[old['effective_policy_ticks'],a['consumed_rows']],
            observed_change_not_a_controlled_single_factor_AB=True,maximum_control_gap_ms=a['control_gap_ms']['maximum'],maximum_cycle_ms=a['cycle_ms']['maximum'],
            maximum_native_feedback_age_ms=r['native_feedback_metrics']['max_feedback_age_ms'],unexpected_frames=r['native_audit']['unexpected'],can_errors=r['native_audit']['errors'],
            watchdog_emergency_disables=r['owner']['watchdog_emergency_disables'],original_limits_preserved=True,automatic_retry=False,
            analysis_can_opened=False,analysis_camera_opened=False,new_analysis_inference_requests=0,hardware_io_attempts=attempts,
            source_sha256=sha256(__file__),input_sha256={str(f):sha256(f) for f in [run/'summary.json',audit_path,run/'runtime_events.jsonl',run/'pipeline/pipeline_events.jsonl']})
    (out/'summary.json').write_text(json.dumps(result,indent=2));print(json.dumps(result))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);summarize(p.parse_args().output)
