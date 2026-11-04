"""Concrete single-J2 excursion contract; no CAN access."""
import math
import numpy as np
from deployment_contract import canonical_hash

SCOPE='left_motor2_original_origin_roundtrip_static_bias_hold_v9'
Q=25/65535
PARAMETERS=dict(delta_rad=math.radians(.25),speed_rad_s=math.radians(.25),
    kp=230.,kd=2.7,command_budget_nm=1.5,feedback_stop_nm=1.7,high_effort_nm=.75,no_progress_s=2.,
    tracking_stop_rad=.005,actual_envelope_rad=math.radians(.5),inactive_drift_rad=.003,
    feedback_velocity_stop_rad_s=.15,trim_cap_rad=math.radians(.25),
    trim_step_rad=math.radians(.01),trim_period_s=.1,trim_deadband_rad=2*Q-1e-10,
    capture_unwind_rad_s=math.radians(.25),
    endpoint_tolerance_rad=2*Q,stable_span_rad=Q,minimum_hold_s=5.,
    maximum_phase_settle_s=20.,session_maximum_s=90.,disabled_return_tolerance_rad=.002)


def motion_result(before,goal,actual,recent,velocity):
    if not all(math.isfinite(x) for x in (before,goal,actual,velocity)):raise ValueError('Invalid J2 feedback')
    delta=goal-before;measured=actual-before
    active=abs(delta)>=2*Q
    direction=(not active) or measured*delta>0
    amplitude=(not active) or abs(measured)>=max(2*Q,abs(delta)-2*Q)-1e-10
    recent=np.asarray(recent,float)
    stable=len(recent)>=10 and np.isfinite(recent).all() and np.ptp(recent)<=Q+1e-10 and abs(velocity)<=.05
    return dict(passed=bool(direction and amplitude and abs(actual-goal)<=2*Q+1e-10 and stable),
        direction_correct=bool(direction),amplitude_verified=bool(amplitude),stable=bool(stable),
        endpoint_error_rad=actual-goal,actual_delta_rad=measured)


def validate_plan(plan):
    data=dict(plan);digest=data.pop('plan_sha256')
    if canonical_hash(data)!=digest or plan.get('scope')!=SCOPE or plan.get('parameters')!=PARAMETERS:
        raise ValueError('Changed J2 plan or bounds')
    if (plan.get('motor_ids_enabled')!=[2] or plan.get('right_arm_read') is not False or
        plan.get('right_arm_commanded') is not False or plan.get('gripper_enabled') is not False):
        raise ValueError('Only J2 may be actuated')
    initial=np.asarray(plan['initial_raw'],float)
    if initial.shape!=(8,) or not np.isfinite(initial).all():raise ValueError('Invalid J2 initial state')
    origin=np.asarray(plan['origin_raw'],float)
    inactive=[0,2,3,4,5,6,7]
    if origin.shape!=(8,) or not np.isfinite(origin).all() or not np.array_equal(initial[inactive],origin[inactive]) or abs(initial[1]-origin[1])>PARAMETERS['actual_envelope_rad']:
        raise ValueError('Changed original task origin or inactive references')
    phases=plan['phases']
    if [p['name'] for p in phases]!=['j2_recover_origin','j2_outward','j2_return']:raise ValueError('Wrong J2 sequence')
    start=initial.copy()
    for phase in phases:
        goal=origin.copy()
        if phase['name']=='j2_outward':goal[1]+=PARAMETERS['delta_rad']
        if not np.array_equal(phase['start_raw'],start) or not np.array_equal(phase['goal_raw'],goal):
            raise ValueError('Changed J2 route or another joint reference')
        proof=phase['qualification']
        if not (proof['passed'] and proof['validation']['passed'] and proof['continuous']['passed'] and proof['dynamics']['passed']):
            raise ValueError('Unqualified J2 route')
        from deployment_geometry import reviewed_path,trajectory_record
        expected=trajectory_record(reviewed_path([start,goal],90.)[0])
        if canonical_hash(expected)!=canonical_hash(phase['trajectory']):raise ValueError('Changed J2 timing/reference')
        start=goal
    if not plan['safety_sweep']['passed']:raise ValueError('Unqualified J2 actual/trim envelope')


def validate_authorization(plan,auth,now):
    validate_plan(plan)
    if (auth.get('scope')!=SCOPE or auth.get('plan_sha256')!=plan['plan_sha256'] or
        auth.get('hardware_execution_authorized') is not True or auth.get('operator_present_and_clear') is not True or
        not now<auth.get('expires_at_unix',0)<=now+240):raise ValueError('Fresh supervised J2 authority required')
