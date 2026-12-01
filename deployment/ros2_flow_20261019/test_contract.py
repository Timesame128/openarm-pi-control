import base64
import copy
import time
import unittest

import cv2
import numpy as np

from flow_contract import (JOINTS, PERIOD, SCHEMA, bounded_targets, load_mock_model,
                           test_policy, validate_observation)


class Contracts(unittest.TestCase):
    def setUp(self):
        _, encoded = cv2.imencode(".jpg", np.full((224, 224, 3), 80, np.uint8))
        now = time.time_ns()
        self.obs = {"schema": SCHEMA, "hardware_control": False, "state_source": "ros2_mock",
                    "joint_order": JOINTS, "state": [0.0] * 16, "prompt": "test",
                    "sequence": 1, "request_id": "test:1", "image_timestamp_ns": now,
                    "state_timestamp_ns": now, "image_encoding": "jpeg_224x224",
                    "image_jpeg_base64": base64.b64encode(encoded).decode()}
        _, self.manifest = load_mock_model()

    def test_real_state_cannot_masquerade_as_mock(self):
        self.obs["state_source"] = "real_can"
        with self.assertRaises(ValueError):
            validate_observation(self.obs)

    def test_old_or_unpaired_observation_rejected(self):
        self.obs["image_timestamp_ns"] -= 200_000_000
        with self.assertRaises(ValueError):
            validate_observation(self.obs)

    def test_malformed_or_nonfinite_action_rejected(self):
        chunk = test_policy(self.obs)
        for actions in ([[0.0] * 8] * 5, [[float("nan")] * 16] * 5):
            chunk["actions"] = actions
            with self.assertRaises(ValueError):
                bounded_targets(chunk, np.zeros(16), np.zeros(16), self.manifest)

    def test_checkpoint_response_not_implicitly_joint_angles(self):
        chunk = test_policy(self.obs)
        chunk.update(source="checkpoint", learned_policy=True, semantics="end_effector_delta")
        with self.assertRaises(ValueError):
            bounded_targets(chunk, np.zeros(16), np.zeros(16), self.manifest)

    def test_cubic_command_bounds_and_model_limits(self):
        chunk = test_policy(self.obs)
        chunk["actions"] = [[100.0] * 16] * 5
        targets, clipped = bounded_targets(chunk, np.zeros(16), np.zeros(16), self.manifest)
        self.assertGreater(clipped, 0)
        steps = np.diff(np.vstack([np.zeros(16), targets]), axis=0)
        self.assertLessEqual(np.max(abs(steps)) * 1.5 / PERIOD, np.deg2rad(2) + 1e-12)
        self.assertLessEqual(np.max(abs(steps)) * 6 / PERIOD ** 2, np.deg2rad(8) + 1e-12)
        for index, joint in enumerate(JOINTS):
            spec = self.manifest["joints"][joint]
            self.assertTrue(np.all(targets[:, index] >= spec["lower"]))
            self.assertTrue(np.all(targets[:, index] <= spec["upper"]))
        self.assertTrue(np.all(targets[:, 15] <= 0))  # Right gripper direction.


if __name__ == "__main__":
    unittest.main()
