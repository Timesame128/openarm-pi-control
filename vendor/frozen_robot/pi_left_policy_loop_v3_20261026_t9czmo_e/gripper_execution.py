"""Reviewed endpoint intent, separate from the persistent local trajectory.

This module owns no CAN socket. Mission remains the only eight-motor owner.
An endpoint is a bounded transaction admitted with the original observation
timestamp, not a repeatedly refreshed cloud lease or a one-cycle position step.
"""
import math
import numpy as np
from deployment_contract import canonical_hash

MODE = 'endpoint_intent_v1'
LEGACY = 'bounded_prefix_v1'
SEMANTICS = 'positive_close_negative_open_zero_hold'


def endpoint_profile(mapping):
    """A candidate scope, never an authorization or physical qualification."""
    return dict(mode=MODE, action_semantics=SEMANTICS,
        measured_profile_sha256=canonical_hash(mapping.data),
        closed_rad=float(mapping.closed), open_rad=float(mapping.open),
        speed_rad_s=.025, acceleration_rad_s2=.05,
        maximum_motion_s=90., endpoint_tolerance_rad=.01,
        stable_span_rad=.002, stable_speed_rad_s=.05,
        high_effort_nm=.12, no_progress_s=2.)


def execution_profile(container):
    """Missing mode keeps the historical micro-prefix behavior unchanged."""
    p=container.get('gripper_execution')
    if p is None:return None
    if not isinstance(p,dict):raise ValueError('Malformed gripper execution scope')
    keys={'mode','action_semantics','measured_profile_sha256','closed_rad','open_rad',
        'speed_rad_s','acceleration_rad_s2','maximum_motion_s','endpoint_tolerance_rad',
        'stable_span_rad','stable_speed_rad_s','high_effort_nm','no_progress_s'}
    if set(p)!=keys or p['mode']!=MODE or p['action_semantics']!=SEMANTICS:
        raise ValueError('Unknown gripper execution scope')
    if not isinstance(p['measured_profile_sha256'],str) or len(p['measured_profile_sha256'])!=64:
        raise ValueError('Measured gripper profile must be bound to the plan')
    numeric=keys-{'mode','action_semantics','measured_profile_sha256'}
    if any(type(p[k]) not in (int,float) or not math.isfinite(p[k]) for k in numeric):
        raise ValueError('Non-finite gripper execution scope')
    if not 0<=p['closed_rad']<p['open_rad']<=.7854:raise ValueError('Invalid measured endpoints')
    # One concrete version, not an arbitrary tuning interface.
    fixed=dict(speed_rad_s=.025,acceleration_rad_s2=.05,maximum_motion_s=90.,
        endpoint_tolerance_rad=.01,stable_span_rad=.002,stable_speed_rad_s=.05,
        high_effort_nm=.12,no_progress_s=2.)
    if any(p[k]!=v for k,v in fixed.items()):raise ValueError('Unreviewed endpoint execution parameters')
    return p


def bind_mapping(p,mapping):
    if p!=endpoint_profile(mapping):raise ValueError('Measured gripper mapping changed')


def intent_record(mapping,start,action,p):
    bind_mapping(p,mapping)
    start=mapping.check_position(float(start))
    if not math.isfinite(action):raise ValueError('Non-finite gripper action')
    intent='hold' if abs(action)<=1e-6 else 'close' if action>0 else 'open'
    endpoint=start if intent=='hold' else p['closed_rad'] if intent=='close' else p['open_rad']
    return dict(mode=MODE,action_semantics=SEMANTICS,model_action=float(action),intent=intent,
        endpoint_rad=float(endpoint),start_reference_rad=start,
        reference_profile='persistent_quintic',execution_scope_sha256=canonical_hash(p))


def verify_intent(record,start,goal,p):
    if record.get('execution_scope_sha256')!=canonical_hash(p):raise ValueError('Wrong endpoint execution scope')
    action=record.get('model_action')
    if type(action) not in (int,float) or not math.isfinite(action):raise ValueError('Malformed model gripper action')
    for name in ('start_reference_rad','endpoint_rad'):
        if type(record.get(name)) not in (int,float) or not math.isfinite(record[name]):raise ValueError('Malformed intent position')
    intent='hold' if abs(action)<=1e-6 else 'close' if action>0 else 'open'
    endpoint=start if intent=='hold' else p['closed_rad'] if intent=='close' else p['open_rad']
    if (record.get('mode')!=MODE or record.get('action_semantics')!=SEMANTICS
        or record.get('reference_profile')!='persistent_quintic' or record.get('intent')!=intent
        or abs(record.get('start_reference_rad',math.inf)-start)>1e-10
        or abs(record.get('endpoint_rad',math.inf)-endpoint)>1e-10 or abs(goal-endpoint)>1e-10
        or not p['closed_rad']<=start<=p['open_rad']):
        raise ValueError('Endpoint intent and position trajectory disagree')


def goal_in_scope(start,goal,p,legacy_step):
    if p is None:return abs(goal-start)<=legacy_step+1e-10
    return p['closed_rad']<=start<=p['open_rad'] and p['closed_rad']<=goal<=p['open_rad']


def reference_at(start,goal,elapsed,duration):
    """Reference advances from the accepted reference, never from stalled q.

    The caller supplies a monotonic clock, retains start/goal for this action,
    and checks local feedback and stop/return requests on every tick.
    """
    if not all(math.isfinite(x) for x in (elapsed,duration)) or elapsed<0 or duration<=0:
        raise ValueError('Invalid trajectory clock')
    u=min(elapsed/duration,1.);blend=10*u**3-15*u**4+6*u**5
    return np.asarray(start,float)+blend*(np.asarray(goal,float)-np.asarray(start,float))


def validate_policy_trajectory(trajectory,start,goal,p):
    """Rebuild the exact reference the CAN owner will actually evaluate."""
    from deployment_geometry import reviewed_path,trajectory_record
    path=reviewed_path([start,goal],p['maximum_motion_s'],gripper_execution=p)[0]
    expected=endpoint_trajectory_record(path) if trajectory.get('schema')=='endpoint_reference_v1' else trajectory_record(path)
    if canonical_hash(trajectory)!=canonical_hash(expected):
        raise ValueError('Reviewed path differs from the persistent runtime reference')


def endpoint_trajectory_record(path):
    """A small exact reference descriptor, not thousands of repeated samples.

    The planner qualifies the full path. The owner regenerates the identical
    quintic from these endpoints and the source-bound timing rules. This keeps
    serialization/hash work out of the original-observation admission budget.
    """
    if len(path['segments'])!=1:raise ValueError('Endpoint descriptor requires one monotone segment')
    return dict(schema='endpoint_reference_v1',reference_profile='persistent_quintic',
        positions=path['positions'][[0,-1]].tolist(),times_s=[0.,float(path['duration_s'])],
        duration_s=float(path['duration_s']),temporal_reference_samples=len(path['positions']),
        analytic_peak_velocity_rad_s=path['analytic_peak_velocity_rad_s'].tolist(),
        analytic_peak_acceleration_rad_s2=path['analytic_peak_acceleration_rad_s2'].tolist())


def endpoint_stable(samples,p):
    q=np.asarray(samples,float)
    return len(q)>=10 and np.ptp(q[:,7])<=p['stable_span_rad']+1e-10


def authorize_endpoint_mode(plan,authorization):
    p=execution_profile(plan)
    if p is not None and (authorization.get('gripper_endpoint_mode_authorized') is not True
        or authorization.get('gripper_execution_scope_sha256')!=canonical_hash(p)):
        raise ValueError('Endpoint range/speed requires explicit new supervised authorization')


def observer_duration_limit(context):
    if context is None:return 60.
    if execution_profile(context) is None:return 130.
    window=context.get('policy_window_s')
    if type(window) not in (int,float) or not math.isfinite(window) or not 0<window<=360:
        raise ValueError('Endpoint observer needs the reviewed policy window')
    return window+5.


def verify_endpoint_scope(plan):
    p=execution_profile(plan)
    if p is None:return
    scope=plan.get('gripper_scope_qualification',{})
    anchor=np.asarray(plan['staged_targets'][-1],float)
    predecessor=np.asarray(plan['staged_targets'][-2],float)
    if (scope.get('passed') is not True or scope.get('execution_scope_sha256')!=canonical_hash(p)
        or scope.get('physical_validation_complete') is not False
        or scope.get('scope')!='central_anchor_endpoint_sweeps_and_direct_exits'
        or not np.array_equal(scope.get('anchor_raw'),anchor)
        or plan.get('gripper_speed_rad_s')!=p['speed_rad_s']):
        raise ValueError('Missing endpoint sweep and return qualification')
    observer_duration_limit(plan)
    if set(scope.get('paths',{}))!={'close','open','close_return','open_return'}:
        raise ValueError('Both endpoint sweeps and direct exits are required')
    for intent,endpoint in [('close',p['closed_rad']),('open',p['open_rad'])]:
        target=anchor.copy();target[7]=endpoint
        for name,start,goal in [(intent,anchor,target),(intent+'_return',target,predecessor)]:
            record=scope['paths'][name];report=record['qualification']
            if (not np.array_equal(record['start_raw'],start) or not np.array_equal(record['goal_raw'],goal)
                or not (report.get('passed') and report['continuous']['passed'] and report['dynamics']['passed'])):
                raise ValueError('Endpoint sweep/exit identity or qualification changed')
            validate_policy_trajectory(record['trajectory'],start,goal,p)

