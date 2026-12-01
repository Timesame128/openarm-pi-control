"""USB camera acquisition without ROS2, using the tested Arducam settings."""
from pathlib import Path
import threading
import time
import cv2
import numpy as np


def fresh_frame(stamp, previous_stamp, now_ns):
    """Never issue the same frame twice or pair a stale frame with current state."""
    return stamp != previous_stamp and -5_000_000 <= now_ns - stamp <= 150_000_000


def letterbox_rgb(bgr):
    h, w = bgr.shape[:2]
    scale = min(224 / w, 224 / h)
    nw, nh = max(1, round(w * scale)), max(1, round(h * scale))
    output = np.zeros((224, 224, 3), dtype=np.uint8)
    left, top = (224 - nw) // 2, (224 - nh) // 2
    output[top:top + nh, left:left + nw] = cv2.cvtColor(
        cv2.resize(bgr, (nw, nh), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2RGB)
    return output


class Camera:
    def __init__(self, mode, device=None, capture_dir=None):
        self.mode = mode
        self.latest = None
        self.error = None
        self.negotiated = None
        self.stop = threading.Event()
        self.worker = None
        self.paths = []
        self.index = 0
        if mode == "replay":
            base = Path(capture_dir).resolve()
            self.paths = sorted((base / "frames").glob("*.jpg"))
            if not self.paths:
                raise ValueError("Replay directory has no frames/*.jpg")
        elif mode == "real":
            if not device or not str(device).startswith("/dev/"):
                raise ValueError("A real /dev/v4l/by-id camera path is required")
            self.device = device
            self.worker = threading.Thread(target=self.capture, daemon=True)
            self.worker.start()
        elif mode != "synthetic":
            raise ValueError("Unknown camera mode")

    def capture(self):
        cap = cv2.VideoCapture(self.device, cv2.CAP_V4L2)
        try:
            if not cap.isOpened():
                raise RuntimeError("Cannot open camera")
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"YUYV"))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, 960)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 600)
            cap.set(cv2.CAP_PROP_FPS, 10)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            self.negotiated = {name: cap.get(prop) for name, prop in (
                ("width", cv2.CAP_PROP_FRAME_WIDTH), ("height", cv2.CAP_PROP_FRAME_HEIGHT),
                ("fps", cv2.CAP_PROP_FPS))}
            while not self.stop.is_set():
                ok, bgr = cap.read()
                stamp = time.time_ns()
                if not ok:
                    raise RuntimeError("Camera stopped returning frames")
                self.latest = (stamp, letterbox_rgb(bgr), tuple(bgr.shape))
        except Exception as error:
            self.error = str(error)
        finally:
            cap.release()

    def read(self):
        if self.error:
            raise RuntimeError(self.error)
        if self.mode == "real":
            return self.latest
        if self.mode == "replay":
            bgr = cv2.imread(str(self.paths[self.index % len(self.paths)]))
            self.index += 1
            if bgr is None:
                raise ValueError("Unreadable replay image")
            return time.time_ns(), letterbox_rgb(bgr), tuple(bgr.shape)
        bgr = np.zeros((224, 224, 3), dtype=np.uint8)
        bgr[:, :, 1] = 80
        bgr[70:150, 70:150] = (30, 180, 240)
        return time.time_ns(), letterbox_rgb(bgr), tuple(bgr.shape)

    def close(self):
        self.stop.set()
        if self.worker:
            self.worker.join(3)
            if self.worker.is_alive():
                raise RuntimeError("Camera worker did not stop within three seconds")
