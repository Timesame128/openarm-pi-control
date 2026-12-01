"""Two configured RGB streams with profile and distinct-device checks."""
import json
import os
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "ros2_flow_20261019"))
from camera_capture import letterbox_rgb
from probe_video import enumerate_node

VIEWS = ("main", "left_wrist")


def load_profiles(path=None):
    path = Path(path) if path else Path(__file__).resolve().with_name("camera_profiles.json")
    profiles = json.loads(path.read_text())
    if set(profiles) != set(VIEWS):
        raise ValueError("Exactly main and left_wrist cameras must be configured")
    if len({os.path.realpath(c["device"]) for c in profiles.values()}) != 2:
        raise ValueError("The main and wrist cameras must be distinct devices")
    return profiles


def check_profile(config):
    node = os.path.realpath(config["device"])
    info = enumerate_node(node)
    if not info["name"].startswith(config["expected_name_prefix"]):
        raise ValueError(f"Camera identity mismatch at {config['device']}: {info['name']}")
    choices = [size for fmt in info["formats"] if fmt["fourcc"] == config["fourcc"]
               for size in fmt["sizes"] if (size["width"], size["height"]) ==
               (config["width"], config["height"]) and config["fps"] in size["fps"]]
    if not choices:
        raise ValueError(f"Camera does not advertise the configured RGB profile: {config}")
    return info


class RGBStream:
    def __init__(self, view, config, run_dir, *, full_frame_sink=None):
        self.view, self.config, self.run_dir = view, config, Path(run_dir)
        self.identity = check_profile(config)
        self.latest = None
        self.error = None
        self.negotiated = None
        self.full_frame_sink = full_frame_sink
        self.timestamps = []
        self.stop = threading.Event()
        self.worker = threading.Thread(target=self.capture, daemon=True, name=f"rgb_{view}")
        self.worker.start()

    def capture(self):
        cap = cv2.VideoCapture(self.config["device"], cv2.CAP_V4L2)
        try:
            if not cap.isOpened():
                raise RuntimeError("Cannot open camera")
            for prop, value in (
                (cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*self.config["fourcc"])),
                (cv2.CAP_PROP_FRAME_WIDTH, self.config["width"]),
                (cv2.CAP_PROP_FRAME_HEIGHT, self.config["height"]),
                (cv2.CAP_PROP_FPS, self.config["fps"]), (cv2.CAP_PROP_BUFFERSIZE, 1)):
                cap.set(prop, value)
            self.negotiated = {key: cap.get(prop) for key, prop in (
                ("width", cv2.CAP_PROP_FRAME_WIDTH), ("height", cv2.CAP_PROP_FRAME_HEIGHT),
                ("fps", cv2.CAP_PROP_FPS))}
            fourcc = int(cap.get(cv2.CAP_PROP_FOURCC))
            self.negotiated["fourcc"] = "".join(chr((fourcc >> (8 * n)) & 255) for n in range(4))
            if any(self.negotiated[k] != self.config[k] for k in ("width", "height", "fps", "fourcc")):
                raise RuntimeError(f"Camera profile negotiation changed: {self.negotiated}")
            while not self.stop.is_set():
                okay, bgr = cap.read()
                stamp = time.time_ns()
                if not okay or bgr is None or bgr.ndim != 3 or bgr.shape[2] != 3:
                    raise RuntimeError("Camera stopped returning RGB-compatible frames")
                if self.full_frame_sink is not None:self.full_frame_sink(stamp,bgr)
                if not self.timestamps:
                    okay, jpeg = cv2.imencode(".jpg", bgr)
                    if not okay:
                        raise RuntimeError("Preview encoding failed")
                    (self.run_dir / f"{self.view}_full.jpg").write_bytes(jpeg.tobytes())
                self.timestamps.append(stamp)
                self.latest = (stamp, letterbox_rgb(bgr), list(bgr.shape))
        except Exception as exc:
            self.error = f"{self.view}: {type(exc).__name__}: {exc}"
        finally:
            cap.release()

    def read(self):
        if self.error:
            raise RuntimeError(self.error)
        return self.latest

    def close(self):
        self.stop.set()
        self.worker.join(timeout=3)
        if self.worker.is_alive():
            raise RuntimeError(f"Camera worker did not close: {self.view}")

    def summary(self):
        times = self.timestamps
        return {"view": self.view, "device": self.config["device"], "identity": self.identity,
                "negotiated": self.negotiated, "frames": len(times), "error": self.error,
                "measured_fps": (len(times) - 1) * 1e9 / (times[-1] - times[0]) if len(times) > 1 else 0,
                "max_gap_ms": float(np.max(np.diff(times)) / 1e6) if len(times) > 1 else None}
