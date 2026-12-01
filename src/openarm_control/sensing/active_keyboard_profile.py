"""Explicit active arm-input configuration; no operational defaults or I/O."""
import copy
import math

from openarm_control.compat.dora_collection import CARTESIAN_KEY_MAP
from openarm_control.runtime.runtime_scope import canonical
from openarm_control.sensing.observations import integer


KEYBOARD_HOLD_REASONS = frozenset({
    'keyboard_waiting_observation', 'keyboard_observation_stale',
    'keyboard_deadman_released', 'keyboard_neutral', 'keyboard_input_timeout',
    'keyboard_focus_lost', 'keyboard_gripper_rejected', 'keyboard_suspended',
    'keyboard_stop_latched', 'keyboard_waiting_fresh_press',
    'keyboard_input_fault',
})


def validate_keyboard_profile(value, task):
    keys = {'schema', 'input_location', 'translation_m', 'yaw_deg', 'deadman_key',
            'input_timeout_ns', 'gripper_mode', 'finish_behavior', 'input_semantics'}
    if not isinstance(value, dict) or set(value) != keys:
        raise ValueError('Specify every keyboard source field explicitly; no movement defaults')
    if (value['schema'] != 'active_keyboard_profile_v1'
            or value['input_location'] != 'robot_host_local_tk'
            or value['input_semantics'] != 'held_key_target_offset'
            or value['gripper_mode'] != 'hold_current'
            or value['finish_behavior'] != 'return_to_start'):
        raise ValueError('Only local arm keyboard input with hold_current and explicit return_to_start is supported')
    if (not isinstance(task, dict) or task.get('gripper_mode') != 'hold_current'
            or task.get('finish_behavior') != value['finish_behavior']
            or task.get('initial_arm_waypoints_raw')):
        raise ValueError('Keyboard input requires the hold_current task scope without waypoints')
    for key, upper in (('translation_m', .05), ('yaw_deg', math.degrees(.5))):
        x = value[key]
        if type(x) not in (int, float) or not math.isfinite(x) or not 0 < x <= upper:
            raise ValueError('Specify a positive bounded keyboard amplitude: ' + key)
    key = value['deadman_key']
    if (not isinstance(key, str) or not key or key in CARTESIAN_KEY_MAP
            or key in ('Escape', 'space')):
        raise ValueError('Specify a distinct deadman character (use a literal space for Space)')
    if integer(value['input_timeout_ns'], 'input_timeout_ns') <= 0:
        raise ValueError('Specify a positive keyboard input timeout')
    return copy.deepcopy(value)


def keyboard_bindings(profile):
    # native_targets applies 0.05 m / 0.5 rad exactly once. These values are
    # normalized offsets, never velocities or delta-time-integrated steps.
    axes = {'X +': (0, 1), 'X -': (0, -1), 'Y +': (1, 1), 'Y -': (1, -1),
            'Z +': (2, 1), 'Z -': (2, -1), 'Yaw +': (5, 1), 'Yaw -': (5, -1)}
    bindings = {}
    for key, meaning in CARTESIAN_KEY_MAP.items():
        if meaning not in axes:
            continue  # g/h are explicitly rejected by the source, not actuated.
        axis, sign = axes[meaning]
        row = [0.] * 7
        row[axis] = sign * (profile['translation_m'] / .05 if axis < 3
                            else math.radians(profile['yaw_deg']) / .5)
        bindings[key] = row
    return bindings


def prepared_action_source(profile, task):
    p = validate_keyboard_profile(profile, task)
    return dict(kind='keyboard', profile=p, profile_sha256=canonical(p))


def validate_action_source(preparation):
    source = preparation.get('action_source', {'kind': 'policy'})
    if source == {'kind': 'policy'}:
        if preparation.get('contract', {}).get('action_source') is not None:
            raise ValueError('Episode and preparation action sources differ')
        return source
    if (not isinstance(source, dict) or set(source) != {'kind', 'profile', 'profile_sha256'}
            or source['kind'] != 'keyboard' or preparation.get('execution_kind') != 'task'):
        raise ValueError('Unknown or unbound action source')
    expected = prepared_action_source(source['profile'], preparation['task_configuration'])
    if source != expected or preparation.get('contract', {}).get('action_source') != expected:
        raise ValueError('Prepared keyboard profile changed')
    return copy.deepcopy(source)


def validate_keyboard_event(event, state, profile_sha256, identity):
    """Both holds and actions require the prepared source's live identity.

    A policy hold cannot acquire keyboard support just by adding a label.
    The identity callback belongs to the selected pipeline, not to an event.
    """
    if profile_sha256 is None:
        if event.get('source_kind') == 'keyboard':
            raise ValueError('Keyboard event is not bound to the prepared source')
        return
    if not callable(identity):
        raise ValueError('Missing prepared live keyboard identity')
    expected = identity()
    if (event.get('source_kind') != 'keyboard'
            or event.get('keyboard_profile_sha256') != profile_sha256
            or event.get('session') != state.get('session')
            or type(event.get('generation')) is not int or event['generation'] < 1
            or event['generation'] != state.get('generation')
            or expected != dict(session=event['session'], generation=event['generation'],
                                source_epoch=event.get('source_epoch'), profile_sha256=profile_sha256)
            or type(event.get('source_epoch')) is not int or event['source_epoch'] < 1):
        raise ValueError('Keyboard event differs from the prepared live source identity')
    if event.get('hardware_control') is not False or event.get('execution_eligible') is not False:
        raise ValueError('Keyboard software source cannot grant hardware authority')
    if event.get('kind') not in ('hold', 'action_shadow'):
        raise ValueError('Unknown keyboard event kind')
    if event.get('kind') == 'hold' and event.get('reason') not in KEYBOARD_HOLD_REASONS:
        raise ValueError('Unreviewed keyboard hold reason')
