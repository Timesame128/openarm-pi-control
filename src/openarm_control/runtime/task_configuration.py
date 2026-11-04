"""Task description and operating scope over the existing robot executor.

Robot limits/rates come from registered URDF and the existing controller.
Task files contain language, run duration and gripper/end behavior only.
Task references use the existing device-command rate cap without a
commissioning-speed overlay or measured-error pause scheduler.
"""
import copy
import math
import numpy as np

from openarm_control.runtime.runtime_scope import RuntimeScope, proposed_scope, canonical, DEG

TASK_SCHEMA = 'pi05_task_configuration_v1'
SCOPE_SCHEMA = 'pi05_robot_task_scope_v1'
ARM_ARRIVAL_TOLERANCE_RAD = .002


def task_actuator_profile(modules):
    """Installed shoulder/elbow load profile; the other six axes are inherited."""
    core=modules['execution_core']
    if core.TYPES[0]!=core.oa.MotorType.DM8009:raise ValueError('J1 load profile requires installed DM8009')
    if core.TYPES[3]!=core.oa.MotorType.DM4340:raise ValueError('J4 load profile requires installed DM4340')
    if core.oa.Motor.get_limit_param(core.TYPES[0]).tMax<5.1:raise ValueError('J1 SDK torque range is incompatible')
    if core.oa.Motor.get_limit_param(core.TYPES[3]).tMax<6.1:raise ValueError('J4 SDK torque range is incompatible')
    budget,stop=core.actuator_profile(modules['plan']['actuator_profile'])
    budget=budget.copy();stop=stop.copy();budget[0]=5.;stop[0]=5.1;budget[3]=6.;stop[3]=6.1
    return dict(name='installed_dm8009_j1_5nm_dm4340_j4_6nm_v2',command_budget_nm=budget.tolist(),feedback_stop_nm=stop.tolist())


def validate_task(task):
    keys = {'schema','name','prompt','maximum_policy_s','maximum_requests',
            'maximum_total_s','gripper_mode','finish_behavior'}
    optional={'initial_arm_waypoints_raw','policy_surface_height_m'}
    if not isinstance(task,dict) or set(task)-optional!=keys or task['schema']!=TASK_SCHEMA:
        raise ValueError('Expected task language, duration and behavior configuration')
    for key in ('name','prompt'):
        if not isinstance(task[key],str) or not task[key].strip():raise ValueError('Missing '+key)
    for key in ('maximum_policy_s','maximum_total_s'):
        x=task[key]
        if type(x) not in (int,float) or not math.isfinite(x) or x<=0:raise ValueError('Invalid '+key)
    if type(task['maximum_requests']) is not int or task['maximum_requests']<=0:raise ValueError('Invalid request count')
    if task['gripper_mode'] not in ('hold_current','empty_endpoints','supported_bottle','pick_bottle'):raise ValueError('Unsupported gripper driver mode')
    if task['finish_behavior']!='return_to_start':raise ValueError('Unsupported task finish behavior')
    if optional.intersection(task) and task['gripper_mode']!='pick_bottle':raise ValueError('Working pose belongs to the complete pick task')
    if 'initial_arm_waypoints_raw' in task:
        q=np.asarray(task['initial_arm_waypoints_raw'],float)
        if q.ndim!=2 or q.shape[1]!=7 or len(q)==0 or not np.isfinite(q).all():raise ValueError('Expected finite seven-axis task waypoints')
    if 'policy_surface_height_m' in task:
        h=task['policy_surface_height_m']
        if type(h) not in (int,float) or not math.isfinite(h) or h<0:raise ValueError('Invalid task surface height')
    # Derived from existing startup, speed-bounded motion, quintic return and
    # settling. This reserves time for the chosen task, rather than forcing6s.
    required=25.+2.875*task['maximum_policy_s']
    if task['maximum_total_s']<required or task['maximum_total_s']>600.:
        raise ValueError('Task duration must reserve the existing controlled return within owner600s')
    return copy.deepcopy(task)


def task_policy_frame(task,registration):
    """Translate the virtual policy table origin; preserve all axis directions."""
    from openarm_control.motion.cartesian_reference import Registration
    task=validate_task(task);world=registration.world_from_base.copy()
    world[2,3]-=task.get('policy_surface_height_m',0.)
    return Registration(world,registration.tcp_to_eef,registration.sign,registration.offset)


def task_episode(task, gripper_profile):
    task=validate_task(task)
    return dict(schema='pi05_task_episode_v1',maximum_policy_s=float(task['maximum_policy_s']),
        maximum_requests=task['maximum_requests'],maximum_total_s=float(task['maximum_total_s']),
        maximum_gripper_excursion_rad=0. if task['gripper_mode']=='hold_current' else float(gripper_profile['open_rad']-gripper_profile['closed_rad']),
        intent_mode=task['gripper_mode'],finish_behavior=task['finish_behavior'],
        no_object_contact=task['gripper_mode'] not in ('supported_bottle','pick_bottle'),automatic_retry=False,task_configuration_sha256=canonical(task))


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
    # A task starts at its query-bound pose. The accepted J2 component keeps
    # its excursion/rate/output parameters; its local origin is this start,
    # rather than the origin of the historical commissioning experiment.
    start=np.asarray(start,float);anchor=float(start[1])
    low[1]=max(low[1],anchor-j2_range);high[1]=min(high[1],anchor+j2_range)
    envelope=np.maximum(np.abs(low-start[:7]),np.abs(high-start[:7]));envelope[1]=j2_range
    value.pop('scope_sha256')
    actuator=task_actuator_profile(modules)
    value.update(schema=SCOPE_SCHEMA,reference_lower_raw=low.tolist(),reference_upper_raw=high.tolist(),
        reference_envelope_rad=envelope.tolist(),
        scene_distance_role='diagnostic_only',
        model_load_reserve_fraction=1.0,
        historical_load_residual_role='diagnostic_only',
        braking_position_bounds='registered_joint_and_component_limits',
        operating_profile='registered_urdf_existing_wire_rate_j1_5nm_j4_6nm_v4',
        task_actuator_profile=actuator['name'],command_budget_nm=actuator['command_budget_nm'],feedback_stop_nm=actuator['feedback_stop_nm'],
        native_reference_support=dict(schema='pi05_reviewed_native_support_v1',
            joint1_trim_cap_rad=float(np.deg2rad(.6)),
            joint4_trim_cap_rad=float(np.deg2rad(1.)),joint7_trim_cap_rad=float(np.deg2rad(.6)),
            bootstrap='same_existing_quiet_direction_update_and_admission_rules',
            policy_provenance='native_reference_is_not_a_policy_response'),
        joint_bounds_source='registered URDF; J2 component operating range',
        joint2_origin_raw=anchor,joint2_reference_anchor_raw=anchor,
        registered_motor_sign=registration.sign.tolist(),registered_motor_offset_rad=registration.offset.tolist(),
        registered_model_lower=np.asarray(model.lower).tolist(),registered_model_upper=np.asarray(model.upper).tolist())
    value['scope_sha256']=canonical(value)
    return value


class TaskRuntimeScope(RuntimeScope):
    def __init__(self,value,modules):
        from openarm_control.motion.cartesian_reference import Registration
        from types import SimpleNamespace
        reg=Registration(np.eye(4),np.eye(4),value['registered_motor_sign'],value['registered_motor_offset_rad'])
        model=SimpleNamespace(lower=value['registered_model_lower'],upper=value['registered_model_upper'])
        expected=proposed_task_scope(modules,model,reg,value['start_raw'],
            seed_sha256=value['seed_sha256'],scene_sha256=value['scene_sha256'])
        if value!=expected:raise ValueError('Changed task operating profile')
        self._load_state(value,modules,value['scope_sha256'])


def load_runtime_scope(value,modules):
    return TaskRuntimeScope(value,modules) if value.get('schema')==SCOPE_SCHEMA else RuntimeScope(value,modules)
