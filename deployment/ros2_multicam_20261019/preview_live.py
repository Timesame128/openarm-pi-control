"""Live side-by-side native camera or ROS2-topic viewer. No robot commands."""
import argparse
import json
import threading
import time
import uuid
from collections import deque
from datetime import datetime, timezone
from pathlib import Path

import cv2
import numpy as np

from camera_io import VIEWS, check_profile, load_profiles

TITLE = "OpenArm cameras - MAIN | LEFT WRIST"
LABELS = {"main": "MAIN / RealSense RGB", "left_wrist": "LEFT WRIST / Arducam"}


class CameraFeed:
    def __init__(self, profile):
        self.profile = profile
        check_profile(profile)
        self.latest = None
        self.error = None
        self.frames = 0
        self.times = deque(maxlen=150)
        self.stop = threading.Event()
        self.worker = threading.Thread(target=self.capture, daemon=True)
        self.worker.start()

    def capture(self):
        cap = cv2.VideoCapture(self.profile["device"], cv2.CAP_V4L2)
        try:
            if not cap.isOpened():
                raise RuntimeError("Camera is unavailable or already in use")
            for prop, value in (
                (cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*self.profile["fourcc"])),
                (cv2.CAP_PROP_FRAME_WIDTH, self.profile["width"]),
                (cv2.CAP_PROP_FRAME_HEIGHT, self.profile["height"]),
                (cv2.CAP_PROP_FPS, self.profile["fps"]), (cv2.CAP_PROP_BUFFERSIZE, 1)):
                cap.set(prop, value)
            while not self.stop.is_set():
                okay, bgr = cap.read()
                if not okay or bgr is None:
                    raise RuntimeError("Camera stopped returning frames")
                stamp = time.monotonic()
                self.frames += 1
                self.times.append(stamp)
                self.latest = (stamp, bgr)
        except Exception as exc:
            self.error = str(exc)
        finally:
            cap.release()

    def close(self):
        self.stop.set()
        self.worker.join(timeout=3)
        if self.worker.is_alive():
            raise RuntimeError("Camera did not close within three seconds")


class TopicFeed:
    def __init__(self):
        self.latest = None
        self.error = None
        self.frames = 0
        self.times = deque(maxlen=150)

    def receive(self, msg):
        bgr = cv2.imdecode(np.frombuffer(msg.data, dtype=np.uint8), cv2.IMREAD_COLOR)
        if bgr is None:
            self.error = "Invalid compressed image received"
            return
        stamp = time.monotonic()
        self.frames += 1
        self.times.append(stamp)
        self.latest = (stamp, bgr)
        self.error = None

    def close(self):
        pass


def feed_status(feed):
    times = list(feed.times)
    return {"frames": feed.frames, "fps": (len(times) - 1) / (times[-1] - times[0]) if len(times) > 1 else 0,
            "age_s": time.monotonic() - feed.latest[0] if feed.latest else None, "error": feed.error}


def panel(view, feed):
    out = np.full((538, 640, 3), 24, dtype=np.uint8)
    latest = feed.latest
    stats = feed_status(feed)
    if latest is not None:
        bgr = latest[1]
        height, width = bgr.shape[:2]
        scale = min(640 / width, 480 / height)
        resized = cv2.resize(bgr, (round(width * scale), round(height * scale)))
        rh, rw = resized.shape[:2]
        left, top = (640 - rw) // 2, 58 + (480 - rh) // 2
        out[top:top + rh, left:left + rw] = resized
        detail = f"{width}x{height}  {stats['fps']:.1f} FPS  age {stats['age_s']:.2f}s"
    else:
        detail = "Waiting for camera frames..."
    color = (90, 220, 100) if stats["age_s"] is not None and stats["age_s"] < 0.5 else (70, 110, 255)
    cv2.putText(out, LABELS[view], (12, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.65, color, 2)
    cv2.putText(out, detail, (12, 47), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)
    if feed.error:
        cv2.rectangle(out, (0, 250), (639, 295), (20, 20, 20), -1)
        cv2.putText(out, feed.error[:75], (8, 276), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (50, 80, 255), 1)
    return out


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--source", choices=["camera", "ros"], default="camera")
    parser.add_argument("--namespace", default="/openarm_mock", help="ROS2 image topic namespace")
    parser.add_argument("--duration", type=float, default=0, help="Optional bounded display test in seconds")
    args = parser.parse_args()
    root = Path(__file__).resolve().parent
    run_dir = root / "previews" / (datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ") + "_" + uuid.uuid4().hex[:8])
    run_dir.mkdir(parents=True, exist_ok=False)
    feeds, node, ros, visible = {}, None, None, False
    status = {"source": args.source, "hardware_control": False, "run_dir": str(run_dir), "running": True}
    print(f"Preview source={args.source}. Click the video window and press Q/Esc to close, S to save. Log: {run_dir}", flush=True)
    code = 0
    try:
        if args.source == "camera":
            for view, profile in load_profiles().items():
                feeds[view] = CameraFeed(profile)
        else:
            import rclpy
            from rclpy.node import Node
            from rclpy.qos import qos_profile_sensor_data
            from sensor_msgs.msg import CompressedImage
            ros = rclpy
            ros.init()
            namespace = args.namespace.rstrip("/")
            node = Node("live_camera_preview", namespace=namespace)
            for view in VIEWS:
                feeds[view] = TopicFeed()
                node.create_subscription(CompressedImage, f"{namespace}/cameras/{view}/image/compressed",
                                         feeds[view].receive, qos_profile_sensor_data)
        cv2.namedWindow(TITLE, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(TITLE, 1280, 582)
        started, saved_check, last_status = time.monotonic(), False, 0
        while True:
            if node is not None:
                ros.spin_once(node, timeout_sec=0.001)
            canvas = np.full((582, 1280, 3), 24, dtype=np.uint8)
            canvas[:538] = np.hstack([panel(view, feeds[view]) for view in VIEWS])
            hint = "Q / Esc: close     S: save snapshot     "
            hint += "Camera mode: close before running the ROS2 flow" if args.source == "camera" else "ROS2 topic mode: start the dual-camera flow in another terminal"
            cv2.putText(canvas, hint, (12, 567), cv2.FONT_HERSHEY_SIMPLEX, 0.49, (220, 220, 220), 1)
            cv2.imshow(TITLE, canvas)
            key = cv2.waitKey(15) & 0xFF
            try:
                # OpenCV 4.5 GTK does not implement WND_PROP_VISIBLE.
                # AUTOSIZE is supported and becomes invalid when the window closes.
                showing = cv2.getWindowProperty(TITLE, cv2.WND_PROP_AUTOSIZE) >= 0
            except cv2.error:
                showing = False
            visible = visible or showing
            now = time.monotonic()
            if args.duration and not saved_check and all(feed.frames >= 5 for feed in feeds.values()):
                cv2.imwrite(str(run_dir / "display_check.jpg"), canvas)
                saved_check = True
            if key in (ord("q"), ord("Q"), 27) or not showing:
                break
            if key in (ord("s"), ord("S")):
                prefix = f"snapshot_{time.time_ns()}"
                cv2.imwrite(str(run_dir / f"{prefix}_both.jpg"), canvas)
                for view, feed in feeds.items():
                    if feed.latest:
                        cv2.imwrite(str(run_dir / f"{prefix}_{view}.jpg"), feed.latest[1])
                print(f"Saved {prefix} in {run_dir}", flush=True)
            if now - last_status >= 1:
                status.update(gui_visible=showing, cameras={v: feed_status(f) for v, f in feeds.items()})
                (run_dir / "status.json").write_text(json.dumps(status, indent=2) + "\n")
                last_status = now
            if args.duration and now - started >= args.duration:
                break
        if args.duration and not (visible and all(feed.frames >= 5 for feed in feeds.values())):
            raise RuntimeError("Bounded preview check did not show both video streams")
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        status["error"] = f"{type(exc).__name__}: {exc}"
        print(status["error"], flush=True)
        code = 1
    finally:
        for view, feed in feeds.items():
            try:
                feed.close()
            except Exception as exc:
                status.setdefault("close_errors", {})[view] = str(exc)
                code = 1
        if node:
            node.destroy_node()
        if ros and ros.ok():
            ros.shutdown()
        cv2.destroyAllWindows()
        status.update(running=False, gui_was_visible=visible, exit_code=code,
                      cameras={v: feed_status(f) for v, f in feeds.items()})
        (run_dir / "status.json").write_text(json.dumps(status, indent=2) + "\n")
        print(json.dumps(status), flush=True)
    return code


if __name__ == "__main__":
    raise SystemExit(main())
