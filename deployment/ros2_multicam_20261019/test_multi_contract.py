import base64
import copy
import json
import sys
import time
import unittest
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "ros2_flow_20261019"))
from flow_contract import JOINTS, SCHEMA
from multi_contract import IMAGE_FIELDS, VIEWS, dual_test_policy, validate_dual


def jpeg(value):
    okay, encoded = cv2.imencode(".jpg", np.full((224, 224, 3), value, np.uint8))
    assert okay
    return base64.b64encode(encoded).decode()


class DualContract(unittest.TestCase):
    def setUp(self):
        now = time.time_ns()
        images = {view: {"view": view, "camera_source": "real", "device": f"/dev/test_{view}",
                         "image_timestamp_ns": now, "image_encoding": "jpeg_224x224",
                         "image_jpeg_base64": jpeg(80 + 50 * index)} for index, view in enumerate(VIEWS)}
        self.obs = {"schema": SCHEMA, "hardware_control": False, "state_source": "ros2_mock",
                    "joint_order": JOINTS, "state": [0.0] * 16, "state_timestamp_ns": now,
                    "sequence": 1, "request_id": "dual:1", "prompt": "test dual camera",
                    "view_order": list(VIEWS), "images": images,
                    **{field: images["main"][field] for field in IMAGE_FIELDS}}

    def test_two_images_decode_and_reach_policy(self):
        response = dual_test_policy(self.obs)
        self.assertEqual(response["validated_views"], list(VIEWS))
        self.assertGreater(response["image_means"]["left_wrist"], response["image_means"]["main"])

    def test_missing_wrist_is_rejected(self):
        del self.obs["images"]["left_wrist"]
        with self.assertRaises(ValueError):
            validate_dual(self.obs)

    def test_same_device_cannot_fill_both_views(self):
        self.obs["images"]["left_wrist"]["device"] = self.obs["images"]["main"]["device"]
        with self.assertRaises(ValueError):
            validate_dual(self.obs)

    def test_stale_wrist_is_rejected_even_when_main_is_fresh(self):
        self.obs["images"]["left_wrist"]["image_timestamp_ns"] -= 300_000_000
        with self.assertRaises(ValueError):
            validate_dual(self.obs)

    def test_corrupt_wrist_is_rejected(self):
        self.obs["images"]["left_wrist"]["image_jpeg_base64"] = base64.b64encode(b"not an image").decode()
        with self.assertRaises(ValueError):
            validate_dual(self.obs)

    def test_wrist_image_changes_test_policy_response(self):
        first = dual_test_policy(self.obs)["actions"][-1][14]
        self.obs["images"]["left_wrist"]["image_jpeg_base64"] = jpeg(240)
        second = dual_test_policy(self.obs)["actions"][-1][14]
        self.assertNotEqual(first, second)


if __name__ == "__main__":
    unittest.main()
