import json
import os
import sys
import tempfile
import types
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import numpy as np

from test_left_collection import Bus, module
from openarm_tools.openarm_teach import realsense_intrinsics


class CollectionCameraTests(unittest.TestCase):
    def test_main_selects_only_unique_realsense_rgb_capture_interface(self):
        with tempfile.TemporaryDirectory() as tmp, patch.dict(os.environ, {}, clear=True), \
                patch.dict(sys.modules, {"dora": types.SimpleNamespace(Node=Mock())}):
            camera = module("capture_rgb", "../src/openarm_tools/openarm_teach/wrist_camera.py")
            root = Path(tmp)

            def add(number, role, index):
                node = root / f"video{number}"
                (node / "device").mkdir(parents=True)
                (node / "device/interface").write_text(f"Intel(R) RealSense(TM) Depth Camera 436  {role}\n")
                (node / "index").write_text(str(index))

            add(0, "Depth", 0)
            add(5, "RGB", 1)
            with self.assertRaisesRegex(RuntimeError, "0 台"):
                camera.main_camera_device(root)
            add(8, "RGB", 0)
            self.assertEqual(camera.main_camera_device(root), "/dev/video8")
            add(4, "RGB", 0)
            with self.assertRaisesRegex(RuntimeError, "2 台"):
                camera.main_camera_device(root)
            os.environ["OPENARM_MAIN_CAPTURE_PATH"] = "/dev/video4"
            self.assertEqual(camera.main_camera_device(root), "/dev/video4")

    def test_each_view_uses_its_device_and_timestamps_after_read(self):
        for view, device, width, height, fps, factory in (
            ("main", "/dev/video4", 640, 480, 15, False),
            ("main", "/dev/video4", 640, 480, 15, True),
            ("wrist_left", "/dev/v4l/by-id/usb-Arducam_Arducam_B0495__USB3_2.3MP_-video-index0", 960, 600, 10, False),
        ):
            with self.subTest(view=view, factory=factory):
                cap = Mock()
                props = {}
                cap.set.side_effect = props.__setitem__
                cap.get.side_effect = props.__getitem__
                frame = np.zeros((height, width, 3), dtype=np.uint8)
                cap.read.return_value = True, frame
                cv = types.SimpleNamespace(
                    VideoCapture=Mock(return_value=cap), CAP_V4L2=200,
                    VideoWriter_fourcc=lambda *chars: int.from_bytes("".join(chars).encode(), "little"),
                    CAP_PROP_FOURCC=1, CAP_PROP_FRAME_WIDTH=2, CAP_PROP_FRAME_HEIGHT=3, CAP_PROP_FPS=4,
                    CAP_PROP_BUFFERSIZE=5, IMWRITE_JPEG_QUALITY=6,
                    imencode=Mock(return_value=(True, np.array([255, 216, 255, 217], dtype=np.uint8))),
                )
                bus = Bus([{"type": "INPUT", "id": "tick", "metadata": {"timestamp": 123}}, {"type": "STOP"}])
                def timestamp():
                    cap.read.assert_called_once()
                    cv.imencode.assert_not_called()
                    return 1700000000000123456

                intrinsics = {"image_size": [width, height], "intrinsics_source": {"serial": "camera-4"}}
                args = ["rgb", "--view", view] + (["--factory-intrinsics"] if factory else [])
                with patch.dict(sys.modules, {"cv2": cv, "dora": types.SimpleNamespace(Node=lambda: bus)}), \
                        patch.dict(os.environ, {"OPENARM_MAIN_CAPTURE_PATH": "/dev/video4"}, clear=True), \
                        patch.object(sys, "argv", args), \
                        patch.object(realsense_intrinsics, "read_factory_rgb_intrinsics", return_value=intrinsics) as read:
                    camera = module("capture_rgb", "../src/openarm_tools/openarm_teach/wrist_camera.py")
                    with patch.object(camera.time, "time_ns", timestamp):
                        camera.main()
                expected_device = str(Path(device).resolve()) if factory else device
                cv.VideoCapture.assert_called_once_with(expected_device, cv.CAP_V4L2)
                self.assertEqual((props[2], props[3], props[4]), (width, height, fps))
                cap.release.assert_called_once()
                key, encoded, meta = bus.outputs[0]
                self.assertEqual((key, encoded.to_pylist()), ("image", [255, 216, 255, 217]))
                self.assertNotIn("timestamp", meta)
                self.assertEqual((meta["capture_time_ns"], meta["width"], meta["height"], meta["encoding"]),
                                 (1700000000000123456, width, height, "jpeg"))
                if factory:
                    read.assert_called_once_with(expected_device, (width, height), fps)
                    self.assertEqual(json.loads(meta[realsense_intrinsics.RGB_INTRINSICS_METADATA]), intrinsics)
                else:
                    read.assert_not_called()
                    self.assertNotIn(realsense_intrinsics.RGB_INTRINSICS_METADATA, meta)
