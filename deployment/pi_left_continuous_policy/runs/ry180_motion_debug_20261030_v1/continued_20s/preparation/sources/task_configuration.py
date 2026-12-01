"""Task description and operating scope over the existing robot executor.

Robot limits/rates come from registered URDF and the existing controller.
Task files contain language, run duration and gripper/end behavior only.
Task references use the existing device-command rate cap without a
commissioning-speed overlay or measured-error pause scheduler.
"""
import copy
import math
import numpy as np

from runtime_scope import RuntimeScope, proposed_scope, canonical, DEG

TASK_SCHEMA = 'pi05_task_configuration_v1'
SCOPE_SCHEMA = 'pi05_robot_task_scope_v1'


def validate_task(task):
    keys = {'schema','name','prompt','maximum_policy_s','maximum_requests',
            'maximum_total_s','gripper_mode','finish_behavior'}
    if not isinstance(task,dict) or set(task)-{'action_frame'}!=keys or task['schema']!=TASK_SCHEMA:
        raise ValueError('Expected task language, duration and behavior configuration')
    for key in ('name','prompt'):
        if not isinstance(task[key],str) or not task[key].strip():raise ValueError('Missing '+key)
    for key in ('maximum_policy_s','maximum_total_s'):
        x=task[key]
        if type(x) not in (int,float) or not math.isfinite(x) or x<=0:raise ValueError('Invalid '+key)
    if type(task['maximum_requests']) is not int or task['maximum_requests']<=0:raise ValueError('Invalid request count')
    if task['gripper_mode'] not in ('hold_current','empty_endpoints','supported_bottle'):raise ValueError('Unsupported gripper driver mode')
    if task['finish_behavior']!='return_to_start':raise ValueError('Unsupported task finish behavior')
    if task.get('action_frame','policy_world') not in ('policy_world','ry180_trial'):raise ValueError('Unknown action frame candidate')
    # Derived from existing startup, speed-bounded motion, quintic return and
    # settling. This reserves time for the chosen task, rather than forcing6s.
    required=25.+2.875*task['maximum_policy_s']
    if task['maximum_total_s']<required or task['maximum_total_s']>600.:
        raise ValueError('Task duration must reserve the existing controlled return within owner600s')
    return copy.deepcopy(task)


def task_episode(task, gripper_profile):
    task=validate_task(task)
    return dict(schema='pi05_task_episode_v1',maximum_policy_s=float(task['maximum_policy_s']),
        maximum_requests=task['maximum_requests'],maximum_total_s=float(task['maximum_total_s']),
        maximum_gripper_excursion_rad=0. if task['gripper_mode']=='hold_current' else float(gripper_profile['open_rad']-gripper_profile['closed_rad']),
        intent_mode=task['gripper_mode'],finish_behavior=task['finish_behavior'],
        no_object_contact=task['gripper_mode']!='supported_bottle',automatic_retry=False,task_configuration_sha256=canonical(task))


def task_registration(task,registration):
    from cartesian_reference import Registration
    task=validate_task(task)
    rotation=np.diag([-1.,1.,-1.]) if task.get('action_frame')=='ry180_trial' else np.eye(3)
    return Registration(registration.world_from_base,registration.tcp_to_eef,registration.sign,registration.offset,
        action_to_world=rotation)


def proposed_task_scope(modules,model,registration,start,*,seed_sha256,scene_sha256):
    # One operating profile, reused across tasks. J2's current driver range is
    # taken from its component configuration, separately from URDF limits.
    value=proposed_scope(modules,start,seed_sha256=seed_sha256,scene_sha256=scene_sha256,
        return_settle_deadline_s=10.,continuous_support=True)
    # Remove the extra0.25deg/s reference throttle. The device-command cap
    # remains the robot operating limit, including the separate J2 profile.
    value['reference_speed_rad_s']=value['wire_speed_rad_s'][:7].copy()
    value['reference_speed_choice_deg_s']=float(np.rad2deg(value['reference_speed_rad_s'][0]))
    lo=(np.asarray(model.lower)-registration.offset)/registration.sign
    hi=(np.asarray(model.upper)-registration.offset)/registration.sign
    low=np.minimum(lo,hi);high=np.maximum(lo,hi)
    p=modules['plan'];j2_range=p['joint2_control']['policy_cumulative_reference_rad']
    anchor=p['joint2_reference_anchor_raw']
    low[1]=max(low[1],anchor-j2_range);high[1]=min(high[1],anchor+j2_range)
    start=np.asarray(start,float)
    envelope=np.maximum(np.abs(low-start[:7]),np.abs(high-start[:7]));envelope[1]=j2_range
    value.pop('scope_sha256')
    value.update(schema=SCOPE_SCHEMA,reference_lower_raw=low.tolist(),reference_upper_raw=high.tolist(),
        reference_envelope_rad=envelope.tolist(),
        scene_distance_role='diagnostic_only',
        model_load_reserve_fraction=1.0,
        historical_load_residual_role='diagnostic_only',
        braking_position_bounds='registered_joint_and_component_limits',
        operating_profile='registered_urdf_existing_wire_rate_v2',
        joint_bounds_source='registered URDF; J2 component operating range',
        registered_motor_sign=registration.sign.tolist(),registered_motor_offset_rad=registration.offset.tolist(),
        action_to_world_rotation=registration.action_to_world.tolist(),
        registered_model_lower=np.asarray(model.lower).tolist(),registered_model_upper=np.asarray(model.upper).tolist())
    value['scope_sha256']=canonical(value)
    return value


class TaskRuntimeScope(RuntimeScope):
    def __init__(self,value,modules):
        from cartesian_reference import Registration
        from types import SimpleNamespace
        reg=Registration(np.eye(4),np.eye(4),value['registered_motor_sign'],value['registered_motor_offset_rad'],
            action_to_world=value['action_to_world_rotation'])
        model=SimpleNamespace(lower=value['registered_model_lower'],upper=value['registered_model_upper'])
        expected=proposed_task_scope(modules,model,reg,value['start_raw'],
            seed_sha256=value['seed_sha256'],scene_sha256=value['scene_sha256'])
        if value!=expected:raise ValueError('Changed task operating profile')
        self._load_state(value,modules,value['scope_sha256'])


def load_runtime_scope(value,modules):
    return TaskRuntimeScope(value,modules) if value.get('schema')==SCOPE_SCHEMA else RuntimeScope(value,modules)
