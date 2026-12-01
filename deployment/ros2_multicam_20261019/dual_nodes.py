"""Dual RGB ROS2 observation and test policy client; reuse the mock-only executor."""
import argparse
import base64
import json
import sys
import time
from pathlib import Path

import cv2
import rclpy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "ros2_flow_20261019"))
from flow_nodes import Base, Executor, PolicyClient
from flow_contract import JOINTS, NAMESPACE, SCHEMA
from camera_io import RGBStream, load_profiles
from multi_contract import IMAGE_FIELDS, VIEWS, validate_dual


class DualObserver(Base):
    def __init__(self, args):
        super().__init__(args)
        self.streams = {}
        self.previous = {view: 0 for view in VIEWS}
        self.last_publish = 0
        self.sequence = 0
        self.pub = self.create_publisher(String, f"{NAMESPACE}/observations", 1)
        self.image_pubs = {view: self.create_publisher(
            CompressedImage, f"{NAMESPACE}/cameras/{view}/image/compressed", 1) for view in VIEWS}
        self.stats.update(observations=0, max_pair_difference_ms=0.0,
                          max_camera_difference_ms=0.0, view_order=list(VIEWS))

    def prepare(self):
        super().prepare()
        for view, profile in load_profiles(self.args.profiles).items():
            self.streams[view] = RGBStream(view, profile, self.args.run_dir)

    def step(self):
        if time.monotonic() - self.last_publish < 0.2:
            return
        frames = {view: self.streams[view].read() for view in VIEWS}
        now = time.time_ns()
        if now - self.q_time > 200_000_000 or any(
            frame is None or frame[0] == self.previous[view] or not 0 <= now - frame[0] <= 150_000_000
            for view, frame in frames.items()):
            return
        pair_ms = max(abs(frame[0] - self.q_time) for frame in frames.values()) / 1e6
        camera_ms = abs(frames["main"][0] - frames["left_wrist"][0]) / 1e6
        if max(pair_ms, camera_ms) > 150:
            return
        images, payloads = {}, {}
        for view in VIEWS:
            stamp, rgb, original_shape = frames[view]
            okay, jpeg = cv2.imencode(".jpg", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR),
                                      [cv2.IMWRITE_JPEG_QUALITY, 90])
            if not okay:
                raise RuntimeError(f"JPEG encoding failed: {view}")
            payloads[view] = jpeg.tobytes()
            images[view] = {
                "view": view, "camera_source": "real", "device": self.streams[view].config["device"],
                "image_timestamp_ns": stamp, "image_encoding": "jpeg_224x224",
                "image_jpeg_base64": base64.b64encode(payloads[view]).decode("ascii"),
                "original_shape": original_shape,
            }
        self.sequence += 1
        obs = {
            "schema": SCHEMA, "hardware_control": False, "state_source": "ros2_mock",
            "camera_source": "real_dual", "joint_order": JOINTS, "state": self.q.tolist(),
            "state_timestamp_ns": self.q_time, "view_order": list(VIEWS), "images": images,
            "sequence": self.sequence, "request_id": f"{self.args.run_dir.name}:{self.sequence}",
            "prompt": "Exercise dual RGB observation with the ROS2 mock robot",
            **{field: images["main"][field] for field in IMAGE_FIELDS},
        }
        validate_dual(obs)
        self.pub.publish(String(data=json.dumps(obs)))
        for view in VIEWS:
            msg = CompressedImage()
            stamp = images[view]["image_timestamp_ns"]
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
            msg.header.frame_id = f"{view}_camera_unconfigured"
            msg.format = "jpeg"
            msg.data = payloads[view]
            self.image_pubs[view].publish(msg)
            if self.sequence == 1:
                (self.args.run_dir / f"{view}_input.jpg").write_bytes(payloads[view])
        self.log("observation", sequence=self.sequence, state=self.q.tolist(),
                 state_timestamp_ns=self.q_time, image_timestamps_ns={v: frames[v][0] for v in VIEWS},
                 pair_difference_ms=pair_ms, camera_difference_ms=camera_ms, views=list(VIEWS))
        self.previous = {view: frames[view][0] for view in VIEWS}
        self.last_publish = time.monotonic()
        self.stats["observations"] += 1
        self.stats["max_pair_difference_ms"] = max(self.stats["max_pair_difference_ms"], pair_ms)
        self.stats["max_camera_difference_ms"] = max(self.stats["max_camera_difference_ms"], camera_ms)

    def finish(self):
        close_errors = []
        for stream in self.streams.values():
            try:
                stream.close()
            except Exception as exc:
                close_errors.append(str(exc))
        self.stats["cameras"] = {view: stream.summary() for view, stream in self.streams.items()}
        if close_errors:
            self.stats.update(failed=True, close_errors=close_errors)
        super().finish()


class DualPolicyClient(PolicyClient):
    def on_observation(self, msg):
        obs = json.loads(msg.data)
        validate_dual(obs)
        self.latest = obs


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("role", choices=["observer", "policy", "executor"])
    parser.add_argument("--run-dir", type=Path, required=True)
    parser.add_argument("--duration", type=float, default=20)
    parser.add_argument("--profiles", type=Path, default=Path(__file__).with_name("camera_profiles.json"))
    parser.add_argument("--url", default="")
    args = parser.parse_args()
    rclpy.init()
    node = {"observer": DualObserver, "policy": DualPolicyClient, "executor": Executor}[args.role](args)
    code = 0
    try:
        node.prepare()
        end = time.monotonic() + args.duration
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)
            node.step()
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        node.stats.update(failed=True, error=f"{type(exc).__name__}: {exc}")
        node.log("failure", detail=node.stats["error"])
        code = 1
    finally:
        try:
            node.finish()
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
    return code


if __name__ == "__main__":
    raise SystemExit(main())
