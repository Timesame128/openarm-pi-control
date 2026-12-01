"""Record left-wrist RGB frames and fresh, disabled left-arm feedback. No actions."""
import argparse
from bisect import bisect_left
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import queue
import threading
import time
import uuid

import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String


def nearest_index(stamps, target):
    index = bisect_left(stamps, target)
    candidates = [i for i in (index - 1, index) if 0 <= i < len(stamps)]
    return min(candidates, key=lambda i: abs(stamps[i] - target))


class Recorder(Node):
    def __init__(self, args):
        super().__init__("openarm_left_wrist_observer")
        self.args = args
        self.samples = []
        self.frames = []
        self.invalid_feedback = 0
        self.failure = None
        self.capture_error = None
        self.pending = queue.Queue(maxsize=1)
        self.stop_capture = threading.Event()
        name = datetime.now(timezone.utc).strftime("left_wrist_%Y%m%dT%H%M%SZ_") + uuid.uuid4().hex[:8]
        self.output = Path(args.output_root).resolve() / name
        self.output.mkdir(parents=True, exist_ok=False)
        (self.output / "frames").mkdir()
        self.states_file = (self.output / "states.jsonl").open("x", encoding="utf-8")
        self.frames_file = (self.output / "frames.jsonl").open("x", encoding="utf-8")
        self.publisher = self.create_publisher(CompressedImage, "/openarm_left/wrist/image_raw/compressed", 2)
        self.subscription = self.create_subscription(String, "/openarm_left/raw_motor_feedback", self.on_state, 20)
        self.capture = cv2.VideoCapture(args.device, cv2.CAP_V4L2)
        if not self.capture.isOpened():
            self.capture.release()
            self.states_file.close()
            self.frames_file.close()
            raise RuntimeError(f"Cannot open camera: {args.device}; output retained at {self.output}")
        self.capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*args.fourcc))
        self.capture.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
        self.capture.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
        self.capture.set(cv2.CAP_PROP_FPS, args.fps)
        self.capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.negotiated = {"width": self.capture.get(cv2.CAP_PROP_FRAME_WIDTH),
                           "height": self.capture.get(cv2.CAP_PROP_FRAME_HEIGHT),
                           "fps": self.capture.get(cv2.CAP_PROP_FPS),
                           "fourcc": "".join(chr((int(self.capture.get(cv2.CAP_PROP_FOURCC)) >> (8 * i)) & 255) for i in range(4))}
        # Do not throttle an already rate-limited camera a second time: small
        # timestamp jitter around 100 ms otherwise discards valid 10 FPS frames.
        camera_fps = self.negotiated["fps"]
        self.minimum_frame_interval_ns = (
            int(1e9 / args.fps) if camera_fps <= 0 or camera_fps > args.fps * 1.05 else 0
        )
        self.worker = threading.Thread(target=self.capture_frames, daemon=True)
        self.worker.start()
        self.timer = self.create_timer(0.01, self.on_frame)
        self.get_logger().info(f"Observation-only output: {self.output}")

    def capture_frames(self):
        try:
            while not self.stop_capture.is_set():
                ok, frame = self.capture.read()
                stamp = time.time_ns()
                if not ok:
                    self.capture_error = "Camera stopped returning images"
                    return
                try:
                    self.pending.get_nowait()
                except queue.Empty:
                    pass
                self.pending.put((stamp, frame))
        except Exception as error:
            self.capture_error = str(error)
        finally:
            self.capture.release()

    def on_state(self, message):
        try:
            state = json.loads(message.data)
            if state["arm_side"] != "left" or state["interface"] != "can1":
                raise ValueError("Wrong arm or interface")
            if state["joint_order"] != [f"motor_{i}" for i in range(1, 9)]:
                raise ValueError("Unexpected motor ordering")
            if state["motor_status_codes"] != [0] * 8:
                raise ValueError("This observation check requires all eight motors disabled")
            for key in ("qpos_rad", "qvel_rad_s", "qtorque_nm"):
                if len(state[key]) != 8 or not all(math.isfinite(v) for v in state[key]):
                    raise ValueError("Invalid eight-motor feedback")
            age = (time.time_ns() - int(state["timestamp_ns"])) / 1e9
            if not 0 <= age <= 0.5:
                raise ValueError("Stale motor feedback")
            state["ros_receive_timestamp_ns"] = time.time_ns()
            self.samples.append(state)
            self.states_file.write(json.dumps(state) + "\n")
        except (KeyError, ValueError, TypeError) as error:
            self.invalid_feedback += 1
            self.failure = str(error)

    def on_frame(self):
        try:
            stamp, frame = self.pending.get_nowait()
        except queue.Empty:
            return
        if self.frames and stamp - self.frames[-1]["timestamp_ns"] < self.minimum_frame_interval_ns:
            return
        if time.time_ns() - stamp > 500_000_000:
            self.failure = "Stale camera frame"
            return
        ok, jpeg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 90])
        if not ok:
            self.failure = "JPEG encoding failed"
            return
        filename = f"frames/{len(self.frames):06d}_{stamp}.jpg"
        (self.output / filename).write_bytes(jpeg.tobytes())
        record = {"timestamp_ns": stamp, "file": filename, "width": frame.shape[1], "height": frame.shape[0]}
        self.frames.append(record)
        self.frames_file.write(json.dumps(record) + "\n")
        message = CompressedImage()
        message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
        message.header.frame_id = "left_wrist_camera"
        message.format = "bgr8; jpeg compressed bgr8"
        message.data = jpeg.tobytes()
        self.publisher.publish(message)

    def finish(self):
        self.stop_capture.set()
        self.worker.join(timeout=2)
        self.states_file.close()
        self.frames_file.close()
        states = sorted(self.samples, key=lambda s: s["timestamp_ns"])
        stamps = [s["timestamp_ns"] for s in states]
        offsets = []
        paired = []
        for frame in self.frames:
            if not stamps:
                break
            index = nearest_index(stamps, frame["timestamp_ns"])
            delta_ms = (stamps[index] - frame["timestamp_ns"]) / 1e6
            offsets.append(abs(delta_ms))
            paired.append({"image": frame["file"], "image_timestamp_ns": frame["timestamp_ns"],
                           "state_timestamp_ns": stamps[index], "state_offset_ms": delta_ms,
                           "qpos_rad": states[index]["qpos_rad"],
                           "motor_status_codes": states[index]["motor_status_codes"]})
        (self.output / "paired_observations.jsonl").write_text(
            "".join(json.dumps(row) + "\n" for row in paired), encoding="utf-8")
        camera_span = (self.frames[-1]["timestamp_ns"] - self.frames[0]["timestamp_ns"]) / 1e9 if len(self.frames) > 1 else 0
        state_span = (stamps[-1] - stamps[0]) / 1e9 if len(stamps) > 1 else 0
        sorted_offsets = sorted(offsets)
        p95 = sorted_offsets[math.ceil(0.95 * len(offsets)) - 1] if offsets else None
        passed = (not self.failure and not self.capture_error and self.invalid_feedback == 0
                  and len(self.frames) >= self.args.duration * 3 and len(states) >= self.args.duration * 3
                  and camera_span >= self.args.duration * 0.7 and state_span >= self.args.duration * 0.7
                  and bool(offsets) and max(offsets) <= 200 and p95 <= 150
                  and not self.worker.is_alive())
        summary = {"passed": passed, "kind": "observation_only_no_actions_not_demonstrations",
                   "arm_side": "left", "interface": "can1", "camera_role": "left_wrist",
                   "camera_device": self.args.device, "negotiated_camera": self.negotiated,
                   "camera_timestamp": "host_unix_ns_at_read_complete_not_exposure_time",
                   "state_timestamp": "host_unix_ns_after_all_eight_fresh_motor_replies",
                   "synchronization": "nearest_host_timestamp_not_hardware_synchronized",
                   "gripper_unit": "motor_radians_not_jaw_width", "camera_calibration": "not_provided",
                   "frames": len(self.frames), "state_samples": len(states),
                   "frame_rate_recorded": (len(self.frames) - 1) / camera_span if camera_span else 0,
                   "state_rate": (len(states) - 1) / state_span if state_span else 0,
                   "camera_span_s": camera_span, "state_span_s": state_span,
                   "pair_offset_abs_ms_p95": p95, "pair_offset_abs_ms_max": max(offsets) if offsets else None,
                   "invalid_feedback": self.invalid_feedback, "failure": self.failure,
                   "capture_error": self.capture_error, "output_directory": str(self.output)}
        (self.output / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
        print(json.dumps(summary, indent=2), flush=True)
        return passed


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", required=True, help="Prefer a /dev/v4l/by-id/...-video-index0 path")
    parser.add_argument("--duration", type=float, default=10)
    parser.add_argument("--width", type=int, default=960)
    parser.add_argument("--height", type=int, default=600)
    parser.add_argument("--fourcc", choices=["YUYV", "MJPG"], default="YUYV")
    parser.add_argument("--fps", type=float, default=10)
    parser.add_argument("--output-root", default=str(Path(__file__).resolve().parent / "captures"))
    args = parser.parse_args()
    if not 1 <= args.duration <= 60 or not 1 <= args.fps <= 30:
        parser.error("Duration must be 1..60 seconds and FPS 1..30")
    rclpy.init()
    node = Recorder(args)
    passed = False
    try:
        deadline = time.monotonic() + args.duration
        while rclpy.ok() and time.monotonic() < deadline and not node.failure and not node.capture_error:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        node.failure = "Interrupted"
    finally:
        passed = node.finish()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(0 if passed else 1)


if __name__ == "__main__":
    main()
