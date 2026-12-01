import base64
import copy
import time
import unittest
import cv2
import numpy as np
from contract import JOINTS, SCHEMA, VIEWS, test_policy, validate_chunk, validate_observation


class ContractTests(unittest.TestCase):
    def setUp(self):
        okay, jpeg = cv2.imencode('.jpg', np.zeros((224, 224, 3), np.uint8))
        self.assertTrue(okay)
        self.obs = {'schema': SCHEMA, 'arm_side': 'left', 'state_source': 'real_can1_ros2',
                    'state_unit': 'raw_motor_rad', 'gripper_unit': 'raw_motor_rad',
                    'hardware_control': True, 'session': 'test-only', 'sequence': 1, 'request_id': 'test:1',
                    'prompt': 'bounded flow check', 'joint_order': JOINTS, 'state': [0.] * 8, 'anchor': [0.] * 8,
                    'state_timestamp_ns': time.time_ns(), 'view_order': list(VIEWS), 'images': {}}
        for v in VIEWS:
            self.obs['images'][v] = {'source': 'real', 'view': v, 'encoding': 'jpeg_224x224',
                                    'device': '/dev/' + v, 'timestamp_ns': time.time_ns(),
                                    'jpeg_base64': base64.b64encode(jpeg).decode()}

    def test_roundtrip_and_return(self):
        chunk = test_policy(self.obs, 0)
        actions = validate_chunk(chunk, self.obs)
        self.assertGreater(actions[-1, 6], 0)
        self.assertGreater(actions[-1, 7], 0)
        self.obs['state'] = actions[-1].tolist()
        returning = validate_chunk(test_policy(self.obs, 1), self.obs)
        np.testing.assert_allclose(returning[-1], 0)

    def test_model_finger_units_and_right_arm_rejected(self):
        for key, value in [('state_unit', 'model_joint_rad'), ('gripper_unit', 'jaw_width_m'),
                           ('arm_side', 'right'), ('state_source', 'ros2_mock')]:
            obs = copy.deepcopy(self.obs); obs[key] = value
            with self.assertRaises(ValueError): validate_observation(obs)

    def test_replay_and_learned_response_rejected(self):
        for key, value in [('session', 'old'), ('sequence', 0), ('learned_policy', True),
                           ('semantics', 'absolute_model_joint_rad')]:
            chunk = test_policy(self.obs, 0); chunk[key] = value
            with self.assertRaises(ValueError): validate_chunk(chunk, self.obs)

    def test_nan_proximal_motion_and_speed_rejected(self):
        for axis, value in [(0, 0.004), (6, float('nan')), (7, 0.09), (7, -0.01)]:
            chunk = test_policy(self.obs, 0); chunk['actions'][0][axis] = value
            with self.assertRaises(ValueError): validate_chunk(chunk, self.obs)
        chunk = test_policy(self.obs, 0); chunk['actions'][0][7] = 0.08
        with self.assertRaises(ValueError): validate_chunk(chunk, self.obs)

    def test_stale_and_unsynchronized_images_rejected(self):
        self.obs['images']['main']['timestamp_ns'] -= 200_000_000
        with self.assertRaises(ValueError): validate_observation(self.obs)
        self.obs['images']['main']['timestamp_ns'] -= 1_000_000_000
        with self.assertRaises(ValueError): validate_observation(self.obs)


if __name__ == '__main__': unittest.main()
