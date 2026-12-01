import base64
import copy
import time
import unittest
from xml.etree import ElementTree as ET

import cv2
import numpy as np

from single_contract import PERIOD, SCHEMA, VIEWS, bounded_targets, test_policy, validate_observation
from single_model import JOINTS, controller_joints, load_model, validate_description


class SingleArmContract(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.description, cls.manifest = load_model()

    def setUp(self):
        now = time.time_ns()
        _, jpeg = cv2.imencode(".jpg", np.full((224, 224, 3), 100, np.uint8))
        self.obs = {"schema": SCHEMA, "arm_side": "left", "hardware_control": False, "state_source": "ros2_mock",
                    "state_unit": "model_joint_rad", "joint_order": JOINTS, "state": [0.0] * 8,
                    "state_timestamp_ns": now, "sequence": 1, "request_id": "test:1", "prompt": "test left arm",
                    "view_order": list(VIEWS), "images": {v: {"view": v, "camera_source": "real", "device": f"/dev/{v}",
                        "timestamp_ns": now, "encoding": "jpeg_224x224", "jpeg_base64": base64.b64encode(jpeg).decode()} for v in VIEWS}}

    def test_valid_single_arm_contract(self):
        result = test_policy(self.obs)
        targets, _ = bounded_targets(result, np.zeros(8), np.zeros(8), self.manifest)
        self.assertEqual(targets.shape, (5, 8))
        self.assertEqual(set(result["validated_views"]), set(VIEWS))

    def test_sixteen_dimensional_state_is_rejected(self):
        self.obs["state"] = [0.0] * 16
        with self.assertRaises(ValueError):
            validate_observation(self.obs)

    def test_sixteen_dimensional_actions_are_rejected(self):
        result = test_policy(self.obs)
        result["actions"] = [[0.0] * 16] * 5
        with self.assertRaises(ValueError):
            bounded_targets(result, np.zeros(8), np.zeros(8), self.manifest)

    def test_right_arm_label_is_rejected(self):
        self.obs["arm_side"] = "right"
        with self.assertRaises(ValueError):
            validate_observation(self.obs)

    def test_right_controller_is_rejected(self):
        for controller in ("right_joint_trajectory_controller", "right_gripper_controller"):
            with self.assertRaises(ValueError):
                controller_joints(controller)

    def test_real_hardware_plugin_is_rejected(self):
        with self.assertRaises(ValueError):
            validate_description(self.description.replace("mock_components/GenericSystem", "openarm_hardware/OpenArmHW"))

    def test_extra_hardware_component_is_rejected(self):
        root = ET.fromstring(self.description)
        ET.SubElement(root, "ros2_control", name="unexpected_right_hardware")
        with self.assertRaises(ValueError):
            validate_description(ET.tostring(root, encoding="unicode"))

    def test_stale_wrist_image_is_rejected(self):
        self.obs["images"]["left_wrist"]["timestamp_ns"] -= 300_000_000
        with self.assertRaises(ValueError):
            validate_observation(self.obs)

    def test_nonfinite_action_is_rejected(self):
        result = test_policy(self.obs)
        result["actions"][0][0] = float("nan")
        with self.assertRaises(ValueError):
            bounded_targets(result, np.zeros(8), np.zeros(8), self.manifest)

    def test_cubic_curve_speed_acceleration_and_limits(self):
        result = test_policy(self.obs)
        result["actions"] = [[100.0] * 8] * 5
        targets, _ = bounded_targets(result, np.zeros(8), np.zeros(8), self.manifest)
        increments = np.diff(np.vstack([np.zeros(8), targets]), axis=0)
        self.assertLessEqual(float(abs(increments).max()) * 1.5 / PERIOD, np.deg2rad(2) + 1e-12)
        self.assertLessEqual(float(abs(increments).max()) * 6 / PERIOD ** 2, np.deg2rad(8) + 1e-12)
        for i, name in enumerate(JOINTS):
            self.assertTrue(np.all(targets[:, i] >= self.manifest["joints"][name]["lower"]))
            self.assertTrue(np.all(targets[:, i] <= self.manifest["joints"][name]["upper"]))


if __name__ == "__main__":
    unittest.main()
