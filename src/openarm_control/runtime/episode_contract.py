"""Concrete contact-free P1c bounds; separate from hardware authorization."""
import copy
import numpy as np
from openarm_control.runtime.runtime_scope import canonical

CONTRACT=dict(schema='pi05_p1c_contactless_6s_v1',maximum_policy_s=6.,maximum_requests=24,
    maximum_gripper_excursion_rad=.18,maximum_total_s=40.,intent_mode='empty_endpoints',
    no_object_contact=True,automatic_retry=False)


def validate_episode(contract):
    if contract==CONTRACT:return
    keys={'schema','maximum_policy_s','maximum_requests','maximum_total_s','maximum_gripper_excursion_rad',
          'intent_mode','finish_behavior','no_object_contact','automatic_retry','task_configuration_sha256'}
    if 'action_source' in contract:
        keys.add('action_source')
        from openarm_control.sensing.active_keyboard_profile import prepared_action_source
        source=contract['action_source']
        task=dict(gripper_mode=contract['intent_mode'],finish_behavior=contract['finish_behavior'])
        if source!=prepared_action_source(source['profile'],task):raise ValueError('Unbound keyboard episode source')
    if set(contract)!=keys or contract['schema']!='pi05_task_episode_v1':raise ValueError('Unknown episode configuration')
    from openarm_control.runtime.task_configuration import validate_task
    validate_task(dict(schema='pi05_task_configuration_v1',name='episode',prompt='bound task',
        maximum_policy_s=contract['maximum_policy_s'],maximum_requests=contract['maximum_requests'],
        maximum_total_s=contract['maximum_total_s'],gripper_mode=contract['intent_mode'],finish_behavior=contract['finish_behavior']))
    delta=contract['maximum_gripper_excursion_rad']
    if type(delta) not in (int,float) or not np.isfinite(delta) or delta<0:raise ValueError('Invalid jaw excursion')
    if contract['intent_mode']=='hold_current' and delta!=0:raise ValueError('Hold-current task moves jaw')
    if contract['no_object_contact'] is not (contract['intent_mode'] not in ('supported_bottle','pick_bottle')) or contract['automatic_retry'] is not False:raise ValueError('Unsupported task interaction mode')
    if not isinstance(contract['task_configuration_sha256'],str) or len(contract['task_configuration_sha256'])!=64:raise ValueError('Missing task identity')


def bind_episode(plan,contract):
    validate_episode(contract)
    value=copy.deepcopy(plan);value.pop('plan_sha256')
    value['episode_contract']=copy.deepcopy(contract);value['plan_sha256']=canonical(value);return value


def check_episode_reference(contract,start,desired):
    validate_episode(contract)
    if abs(float(desired[7])-float(start[7]))>contract['maximum_gripper_excursion_rad']+1e-10:
        raise ValueError('Bounded gripper excursion exceeded')
