"""A distinct supported-object scope. No inherited full-close-into-object proof."""
import hashlib,time
from dataclasses import asdict
from pathlib import Path
import numpy as np
from deployment_contract import canonical_hash,DeploymentContract
from task_profile import PROFILE,NAME,BUDGET,FEEDBACK_STOP
from contact_control import Profile,verify_alignment,ContactStop


def verify_task_plan(plan,source):
    value=dict(plan);claimed=value.pop('plan_sha256')
    if canonical_hash(value)!=claimed:raise ValueError('Task plan changed')
    if (plan.get('actuator_profile')!=NAME or plan.get('task_profile')!=PROFILE
        or plan.get('contact_profile')!=asdict(Profile())
        or plan.get('task_contact_scope_pending') is not False
        or plan.get('maximum_policy_steps')!=0 or plan.get('lift_authorized') is not False
        or plan.get('session_maximum_s')!=PROFILE['session_maximum_s']
        or plan.get('outward_soft_deadline_s')!=PROFILE['outward_soft_deadline_s']):
        raise ValueError('Unsealed or unreviewed supported-contact scope')
    if not np.array_equal(plan['command_budget_nm'],BUDGET) or not np.array_equal(plan['feedback_stop_nm'],FEEDBACK_STOP):
        raise ValueError('Task actuator limits changed')
    from gripper_execution import execution_profile
    from gripper_control import control_profile,clock_certificate
    from joint2_control import control_profile as j2_profile,goal_in_scope
    execution_profile(plan);control_profile(plan);j2_profile(plan)
    if plan.get('endpoint_tube') is not None:raise ValueError('Legacy full-close tube cannot authorize object contact')
    required={'supported_executor.py','supported_contract.py','task_profile.py','task_scene.py',
              'contact_control.py','mission_executor.py','live_observation.py','policy_worker.py',
              'execution_core.py','deployment_geometry.py','endpoint_path.py','joint2_control.py'}
    if not required.issubset(plan['source_code_sha256']):raise ValueError('Task source closure incomplete')
    for name,digest in plan['source_code_sha256'].items():
        if Path(name).name!=name or hashlib.sha256((Path(source)/name).read_bytes()).hexdigest()!=digest:
            raise ValueError('Reviewed task source changed: '+name)
    for name,digest in plan['source_sha256'].items():
        if hashlib.sha256((Path(plan['source_plan_run'])/name).read_bytes()).hexdigest()!=digest:
            raise ValueError('Reviewed task scene changed: '+name)
    knots=np.asarray(plan['staged_targets'],float);home=np.asarray(plan['home_raw'],float)
    if knots.ndim!=2 or knots.shape[1]!=8 or not np.isfinite(knots).all() or not np.array_equal(knots[0],home):
        raise ValueError('Malformed approach route')
    if not np.all(knots[1:,7]==plan['gripper_execution']['open_rad']):raise ValueError('Approach must keep fingers fully open')
    if any(not goal_in_scope(plan,q) for q in knots):raise ValueError('J2 left accepted local scope')
    forward=plan['forward_segments'];reverse=plan['reverse_segments']
    if len(forward)!=len(knots)-1 or len(reverse)!=len(forward)+1:raise ValueError('Route certificates incomplete')
    for i,item in enumerate(forward):
        if not np.array_equal(item['start_raw'],knots[i]) or not np.array_equal(item['goal_raw'],knots[i+1]):raise ValueError('Forward certificate endpoint changed')
    for i,item in enumerate(reverse[:-1]):
        if not np.array_equal(item['start_raw'],knots[i+1]) or not np.array_equal(item['goal_raw'],knots[i]):raise ValueError('Return certificate endpoint changed')
    if not np.array_equal(reverse[-1]['start_raw'],home) or not np.array_equal(reverse[-1]['goal_raw'],plan['return_home_raw']):raise ValueError('Home stow proof changed')
    for item in forward+reverse+[plan['contact_envelope']]:
        q=item['qualification']
        if not(q['passed'] and q['continuous']['passed'] and q['dynamics']['passed']):raise ValueError('Path not qualified')
        if q.get('governed_reference')!=clock_certificate(item['trajectory']):raise ValueError('Reference clock proof changed')
    envelope=plan['contact_envelope']
    if (not np.array_equal(envelope['start_raw'][:7],knots[-1,:7])
        or not np.array_equal(envelope['goal_raw'][:7],knots[-1,:7])
        or envelope['start_raw'][7]!=plan['gripper_execution']['open_rad']
        or envelope.get('only_intentional_contacts')!=['openarm_left_ee_link1','openarm_left_ee_link2']):
        raise ValueError('Contact envelope permits unreviewed body motion/contact')
    return True


def authorize_task(plan,auth,now=None):
    now=time.time() if now is None else now
    required=dict(hardware_execution_authorized=True,operator_present_and_path_clear=True,
                  supported_object_contact_authorized=True,lift_authorized=False,
                  increased_j1_j4_output_and_j1_trim_authorized=True,
                  gripper_qualified_hold_authorized=True,
                  plan_sha256=plan['plan_sha256'],task_profile_sha256=canonical_hash(PROFILE),
                  contact_profile_sha256=canonical_hash(plan['contact_profile']),
                  joint2_control_sha256=canonical_hash(plan['joint2_control']),
                  gripper_control_sha256=canonical_hash(plan['gripper_control']))
    if any(type(auth.get(k)) is not type(v) or auth.get(k)!=v for k,v in required.items()):
        raise ValueError('Concrete supported-contact and actuator authorization required')
    if not now<auth.get('expires_at_unix',0)<=now+PROFILE['session_maximum_s']:
        raise ValueError('Fresh bounded task authorization required')


def alignment_gate(evidence,now_ns,session,generation):
    verify_alignment(evidence,now_ns,session,generation,.065,
                     operator_max_age_s=PROFILE['operator_alignment_valid_s'])
    if evidence.get('palm_and_wrist_clear_verified') is not True:
        raise ContactStop('Palm and wrist clearance must be locally confirmed')


def contact_intent(response,actions,observation_raw,feedback,contract,last_sequence,session):
    actions=np.asarray(actions,float)
    if actions.shape!=(10,7) or not np.isfinite(actions).all():raise ValueError('Malformed checkpoint actions')
    proposal=dict(response,observation_raw=list(observation_raw))
    admission=contract.admit(proposal,feedback,time.time_ns(),last_sequence,session)
    return dict(passed=bool(admission['passed'] and actions[0,6]>1e-6),admission=admission,
                original_first_row=actions[0].tolist(),executed_arm_rows=[],
                intent='close' if actions[0,6]>1e-6 else 'open' if actions[0,6]<-1e-6 else 'hold',
                no_forced_close=True,only_first_row=True)


def supported_passed(stats):
    return bool(stats.get('initialization_qualified') and stats.get('fresh_policy_close_admitted')
                and stats.get('supported_contact_hold_qualified') and stats.get('contact_released')
                and stats.get('return_completed') and stats.get('all_left_motors_disabled_after')
                and not stats.get('error'))
