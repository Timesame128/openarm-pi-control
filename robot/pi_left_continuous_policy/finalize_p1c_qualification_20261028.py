"""Record the scoped result after closed-owner audit and human observation.

Reads saved evidence only. Original run/audit files are never rewritten, and
generic RuntimeOwner qualification flags remain unchanged.
"""
import hashlib
import json
import math
from datetime import datetime, timezone
from pathlib import Path

root = Path('/home/timesame/openarm_reproduce_20261017/pi_left_continuous_policy')
prep_path = root / 'runs/p1c_preparation_20261028_v11/preparation.json'
run = root / 'runs/p1c_hardware_20261028_v9'
audit_path = root / 'runs/p1c_governor_hardware_audit_20261028_v1/summary.json'
read = lambda p: json.loads(p.read_text())
sha = lambda p: hashlib.sha256(p.read_bytes()).hexdigest()
p, r, a = read(prep_path), read(run / 'summary.json'), read(audit_path)
assert p['preparation_sha256'] == 'c6486536c2065d89b7fc3d3b5573f2f86046be7cd75ed3fec356b0bf1519d4d7'
assert r['passed'] and a['passed'] and a['complete_hardware_qualification']
assert r['hardware_control'] and r['owner']['return_completed'] and r['owner']['disabled_confirmed']
assert not r['error'] and not r['owner']['fault'] and not a['hardware_io_attempts']
assert a['run_summary_sha256'] == sha(run / 'summary.json')
assert a['preparation_sha256'] == r['preparation_sha256'] == p['preparation_sha256']
assert a['measured_policy_reference_same_direction_axes']
assert not r['right_arm_read'] and not r['right_arm_commanded'] and not r['scene_contact_authorized']
degrees = [x * 180 / math.pi for x in r['maximum_tracking_error_rad']]
assert max(degrees[:7]) <= .25
events = [json.loads(s) for s in (run / 'runtime_events.jsonl').read_text().splitlines()]
transitions = [e for e in events if e['kind'] == 'lifecycle_transition']
stamps = {e['data']['next']: e['event_time_ns'] for e in transitions}
phase_seconds = {e['data']['next']: (transitions[i + 1]['event_time_ns'] - e['event_time_ns']) / 1e9
                 for i, e in enumerate(transitions[:-1])}
out = root / 'runs/p1c_qualified_completion_20261028_v1'
out.mkdir(exist_ok=False)
result = dict(
    schema='pi05_p1c_scoped_qualified_completion_v1',
    recorded_at_utc=datetime.now(timezone.utc).isoformat(),
    passed=True, bounded_normal_flow_qualified=True,
    qualification_scope='P1c v11: current-start empty contact-free <=6s policy, stable return and disable; <=40s total',
    human_confirmation='方向和停止正常，未见异常',
    human_confirmation_source='Direct human response to call_a5d19f96c00e4e8ead5e09b67bb254a8',
    operator_observation_complete=True,
    preparation_sha256=p['preparation_sha256'], plan_sha256=p['plan']['plan_sha256'],
    runtime_scope_sha256=p['scope']['scope_sha256'], scene_sha256=p['scope']['scene_sha256'],
    originals_preserved=True,
    original_generic_owner_physical_tracking_qualified=r['owner']['physical_tracking_qualified'],
    generic_flag_note='Generic owner grants no physical qualification; this external scoped record combines the P1c report, independent audit and human observation.',
    evidence_sha256={str(f): sha(f) for f in (prep_path, run / 'summary.json', audit_path, run / 'runtime_events.jsonl', run / 'pipeline/pipeline_events.jsonl')},
    run=str(run), independent_audit=str(audit_path),
    observations=a['observations'], real_responses=a['responses'], rows_accounted=a['rows_accounted'],
    consumed_rows=a['consumed_rows'], independent_decoded_packets=a['independent_decoded_packets'],
    measured_policy_reference_same_direction_axes=a['measured_policy_reference_same_direction_axes'],
    maximum_tracking_error_deg=degrees,
    maximum_arm_tracking_error_deg=max(degrees[:7]), original_arm_tracking_limit_deg=.25,
    policy_actual_range_deg=[x * 180 / math.pi for x in r['policy_range_rad']],
    reference_speed_limit_deg_s=.25, non_j2_reference_acceleration_limit_deg_s2=1.,
    following_governor=dict(pause_deg=.10, resume_deg=.05, axes=[1, 3, 4, 5, 6, 7], deadlines_extended=False),
    phase_seconds=phase_seconds,
    enable_to_stopped_seconds=(stamps['STOPPED'] - stamps['ENABLING']) / 1e9,
    owner_lifecycle_seconds=(stamps['STOPPED'] - stamps['LOCKED']) / 1e9,
    control_gap_ms=a['control_gap_ms'], cycle_ms=a['cycle_ms'],
    inference_RTT_ms=a['inference_RTT_ms'], source_to_response_ms=a['source_to_response_ms'],
    peak_decoded_nominal_nm=a['peak_decoded_nominal_nm'],
    minimum_future_brake_bounds_m=a['minimum_future_brake_bounds_m'],
    native_feedback_max_age_ms=r['native_feedback_metrics']['max_feedback_age_ms'],
    bus_healthy=r['native_bus_before_close']['healthy'],
    return_completed=True, all_eight_disabled=True, automatic_retry=False,
    right_arm_read=False, right_arm_commanded=False, object_contact=False,
    gripper_final_raw_rad=r['owner']['safety_events'][-1]['feedback']['qpos_rad'][7],
    gripper_stowed=False,
    not_qualified=['larger workspace or faster task motion', 'all-axis physical motion amplitude',
                   'bottle approach/contact/holding/lifting', 'injected communication or power-loss fault recovery'],
    comparison_note='Earlier runs used other measured starts and policy outputs. This pass does not prove the governor alone caused every tracking improvement.',
    next_step='Reuse the bounded P1c/P2 noncontact evidence; assess task progress from saved images and native policy/reference motion before proposing a larger task envelope. No duplicate 6s or component test.',
)
with (out / 'summary.json').open('x') as f:
    json.dump(result, f, ensure_ascii=False, indent=2, allow_nan=False)
print(json.dumps(result, ensure_ascii=False))
