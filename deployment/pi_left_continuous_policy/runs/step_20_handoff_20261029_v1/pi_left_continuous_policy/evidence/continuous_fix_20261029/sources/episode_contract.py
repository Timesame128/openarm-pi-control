"""Concrete contact-free P1c bounds; separate from hardware authorization."""
import copy
import numpy as np
from runtime_scope import canonical

CONTRACT=dict(schema='pi05_p1c_contactless_6s_v1',maximum_policy_s=6.,maximum_requests=24,
    maximum_gripper_excursion_rad=.18,maximum_total_s=40.,intent_mode='empty_endpoints',
    no_object_contact=True,automatic_retry=False)


def bind_episode(plan,contract):
    if contract!=CONTRACT:raise ValueError('Unreviewed episode bounds')
    value=copy.deepcopy(plan);value.pop('plan_sha256')
    value['episode_contract']=copy.deepcopy(contract);value['plan_sha256']=canonical(value);return value


def check_episode_reference(contract,start,desired):
    if contract!=CONTRACT:raise ValueError('Episode contract changed')
    if abs(float(desired[7])-float(start[7]))>contract['maximum_gripper_excursion_rad']+1e-10:
        raise ValueError('Bounded gripper excursion exceeded')
