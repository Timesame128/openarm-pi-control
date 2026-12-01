"""Restricted real-CAN test contract; no conversion from mock or learned actions."""
import base64
import math
import time

import cv2
import numpy as np

NS = '/openarm_left_real'
SCHEMA = 'openarm_left_real_test_v1'
JOINTS = [f'openarm_left_joint{i}' for i in range(1, 8)] + ['openarm_left_gripper_motor_joint']
GROUPS = {'left_joint_trajectory_controller': JOINTS[:7], 'left_gripper_motor_controller': JOINTS[7:]}
VIEWS = ('main', 'left_wrist')
PERIOD = 1.0


def vector(value):
    result = np.asarray(value, dtype=float)
    if result.shape != (8,) or not np.isfinite(result).all():
        raise ValueError('Exactly eight finite raw motor radians are required')
    return result


def validate_observation(obs):
    if (obs.get('schema') != SCHEMA or obs.get('arm_side') != 'left' or
            obs.get('state_source') != 'real_can1_ros2' or obs.get('state_unit') != 'raw_motor_rad' or
            obs.get('joint_order') != JOINTS or obs.get('gripper_unit') != 'raw_motor_rad' or
            obs.get('hardware_control') is not True or not isinstance(obs.get('session'), str) or
            not obs['session'] or type(obs.get('sequence')) is not int or obs['sequence'] < 0 or
            not isinstance(obs.get('prompt'), str) or not obs['prompt'].strip()):
        raise ValueError('Wrong real-left test observation contract')
    q, anchor = vector(obs['state']), vector(obs['anchor'])
    if obs.get('view_order') != list(VIEWS) or set(obs.get('images', {})) != set(VIEWS):
        raise ValueError('Both real views are required')
    stamps, decoded, devices = [int(obs['state_timestamp_ns'])], {}, []
    for view in VIEWS:
        item = obs['images'][view]
        if item.get('source') != 'real' or item.get('encoding') != 'jpeg_224x224' or item.get('view') != view:
            raise ValueError('Wrong camera source or image encoding')
        jpeg = base64.b64decode(item['jpeg_base64'], validate=True)
        image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        if image is None or image.shape != (224, 224, 3):
            raise ValueError('Invalid image payload')
        decoded[view] = image
        stamps.append(int(item['timestamp_ns']))
        devices.append(item['device'])
    now = time.time_ns()
    if any(not -5_000_000 <= now - stamp <= 500_000_000 for stamp in stamps):
        raise ValueError('Stale or future observation')
    if max(stamps) - min(stamps) > 150_000_000 or len(set(devices)) != 2:
        raise ValueError('Unpaired views/state or duplicate cameras')
    return q, anchor, decoded


def test_policy(obs, phase):
    q, anchor, images = validate_observation(obs)
    means = {v: float(images[v].mean()) / 255 for v in VIEWS}
    target = anchor.copy()
    if phase == 0:
        factor = 0.8 + 0.1 * sum(means.values())
        target[6] += math.radians(1) * factor
        target[7] += 0.08 * factor
    elif phase != 1:
        raise ValueError('Only outward and return test chunks are supported')
    return {'schema': SCHEMA, 'source': 'bounded_real_left_test_service', 'learned_policy': False,
            'hardware_control': True, 'arm_side': 'left', 'session': obs['session'],
            'sequence': obs['sequence'], 'request_id': obs['request_id'],
            'joint_order': JOINTS, 'semantics': 'absolute_raw_motor_rad', 'phase': phase,
            'observation_timestamp_ns': obs['state_timestamp_ns'], 'issued_timestamp_ns': time.time_ns(),
            'sample_period_s': PERIOD, 'actions': np.linspace(q, target, 6)[1:].tolist(),
            'validated_views': list(VIEWS), 'image_means': means}


def validate_chunk(chunk, obs):
    if (chunk.get('schema') != SCHEMA or chunk.get('source') != 'bounded_real_left_test_service' or
            chunk.get('learned_policy') is not False or chunk.get('hardware_control') is not True or
            chunk.get('arm_side') != 'left' or chunk.get('joint_order') != JOINTS or
            chunk.get('semantics') != 'absolute_raw_motor_rad' or chunk.get('sample_period_s') != PERIOD or
            chunk.get('validated_views') != list(VIEWS) or
            any(chunk.get(k) != obs[k] for k in ('session', 'sequence', 'request_id')) or
            chunk.get('observation_timestamp_ns') != obs['state_timestamp_ns']):
        raise ValueError('Foreign, replayed, mock, learned or misordered action response')
    now = time.time_ns()
    if any(not -5_000_000 <= now - int(chunk[k]) <= 1_000_000_000
           for k in ('observation_timestamp_ns', 'issued_timestamp_ns')):
        raise ValueError('Expired action response')
    actions = np.asarray(chunk['actions'], dtype=float)
    if actions.shape != (5, 8) or not np.isfinite(actions).all():
        raise ValueError('Expected five by eight finite raw motor targets')
    anchor, q = vector(obs['anchor']), vector(obs['state'])
    delta = actions - anchor
    if (np.any(abs(delta[:, :6]) > 0.003) or np.any(abs(delta[:, 6]) > math.radians(1.1)) or
            np.any(delta[:, 7] < -0.005) or np.any(delta[:, 7] > 0.085)):
        raise ValueError('Action leaves the narrow physical test envelope')
    steps = np.abs(np.diff(np.vstack([q, actions]), axis=0))
    speed = np.array([math.radians(1)] * 7 + [0.025])
    if np.any(1.5 * steps / PERIOD > speed + 1e-8):
        raise ValueError('Cubic trajectory exceeds command speed cap')
    return actions
