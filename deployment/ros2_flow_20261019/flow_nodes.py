"""ROS2 observation -> HTTP test policy -> four trajectory actions -> feedback."""
import argparse
import base64
import json
import time
import urllib.error
import urllib.request
from pathlib import Path

import cv2
import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration, Time
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListHardwareComponents
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectoryPoint

from camera_capture import Camera, fresh_frame
from flow_contract import (JOINTS, NAMESPACE, PERIOD, PLUGIN, SCHEMA, bounded_targets,
                           load_mock_model, state_vector, validate_observation)


class Base(Node):
    def __init__(self, args):
        super().__init__(f"flow_{args.role}", namespace=NAMESPACE)
        self.args = args
        self.stats = {"role": args.role, "hardware_control": False, "failed": False,
                      "feedback_messages": 0}
        self.events = (args.run_dir / f"{args.role}.events.jsonl").open("x", buffering=1)
        self.q = None
        self.q_time = 0
        self.anchor = None
        _, self.manifest = load_mock_model()
        self.create_subscription(JointState, f"{NAMESPACE}/joint_states", self.on_state,
                                 qos_profile_sensor_data)
        self.hw_client = self.create_client(ListHardwareComponents,
                                             f"{NAMESPACE}/controller_manager/list_hardware_components")

    def log(self, event, **details):
        self.events.write(json.dumps({"timestamp_ns": time.time_ns(), "event": event, **details}) + "\n")

    def on_state(self, msg):
        values = dict(zip(msg.name, msg.position))
        if not set(JOINTS).issubset(values):
            return
        self.q = state_vector([values[j] for j in JOINTS])
        self.q_time = time.time_ns()  # Host receipt time, not hardware synchronization.
        self.stats["feedback_messages"] += 1
        if self.anchor is not None:
            delta = float(np.max(np.abs(self.q - self.anchor)))
            self.stats["max_feedback_motion_rad"] = max(self.stats.get("max_feedback_motion_rad", 0), delta)

    def future(self, future, timeout=4.0):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.01)
            if future.done():
                return future.result()
        raise RuntimeError("ROS2 operation timed out")

    def guard(self):
        if not self.hw_client.wait_for_service(timeout_sec=3.0):
            raise RuntimeError("Mock hardware manager is unavailable")
        components = self.future(self.hw_client.call_async(ListHardwareComponents.Request())).component
        if (len(components) != 2 or {c.name for c in components} != set(self.manifest["components"]) or
                any(c.class_type != PLUGIN or c.state.id != 3 for c in components)):
            raise RuntimeError("Refusing real or inactive hardware: two active GenericSystem components required")

    def prepare(self):
        self.guard()
        deadline = time.monotonic() + 5
        while self.q is None and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)
        if self.q is None:
            raise RuntimeError("16-joint feedback unavailable")
        self.anchor = self.q.copy()
        self.stats["initial_state"] = self.anchor.tolist()

    def finish(self):
        if self.q is not None:
            self.stats["final_state"] = self.q.tolist()
        self.events.close()
        (self.args.run_dir / f"{self.args.role}.stats.json").write_text(
            json.dumps(self.stats, indent=2) + "\n", encoding="utf-8")


class Observer(Base):
    def __init__(self, args):
        super().__init__(args)
        self.camera = None
        self.last_image = 0
        self.sequence = 0
        self.last_publish = 0
        self.pub = self.create_publisher(String, f"{NAMESPACE}/observations", 1)
        self.image_pub = self.create_publisher(CompressedImage,
                                               f"{NAMESPACE}/camera/image/compressed", 1)

    def prepare(self):
        super().prepare()
        self.camera = Camera(self.args.camera, self.args.device)
        self.stats.update(camera_source=self.args.camera, observations=0,
                          max_pair_difference_ms=0.0)

    def step(self):
        if time.monotonic() - self.last_publish < 0.2:
            return
        frame = self.camera.read()
        now = time.time_ns()
        if frame is None or not fresh_frame(frame[0], self.last_image, now) or now - self.q_time > 200_000_000:
            return
        image_time, rgb, original_shape = frame
        pair_ms = abs(image_time - self.q_time) / 1e6
        if pair_ms > 150:
            return
        okay, encoded = cv2.imencode(".jpg", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR),
                                     [cv2.IMWRITE_JPEG_QUALITY, 90])
        if not okay:
            raise RuntimeError("JPEG encoding failed")
        self.sequence += 1
        obs = {"schema": SCHEMA, "hardware_control": False, "state_source": "ros2_mock",
               "camera_source": self.args.camera, "joint_order": JOINTS,
               "state": self.q.tolist(), "state_timestamp_ns": self.q_time,
               "image_timestamp_ns": image_time, "sequence": self.sequence,
               "request_id": f"{self.args.run_dir.name}:{self.sequence}",
               "prompt": "Exercise the ROS2 mock pipeline", "image_encoding": "jpeg_224x224",
               "image_jpeg_base64": base64.b64encode(encoded.tobytes()).decode("ascii")}
        validate_observation(obs)
        self.pub.publish(String(data=json.dumps(obs)))
        msg = CompressedImage()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "flow_camera_unconfigured"
        msg.format = "jpeg"
        msg.data = encoded.tobytes()
        self.image_pub.publish(msg)
        if self.sequence == 1:
            (self.args.run_dir / "camera_preview.jpg").write_bytes(encoded.tobytes())
        self.log("observation", sequence=self.sequence, image_timestamp_ns=image_time,
                 state_timestamp_ns=self.q_time, pair_difference_ms=pair_ms,
                 state=self.q.tolist(), original_image_shape=original_shape)
        self.last_publish, self.last_image = time.monotonic(), image_time
        self.stats["observations"] += 1
        self.stats["max_pair_difference_ms"] = max(self.stats["max_pair_difference_ms"], pair_ms)

    def finish(self):
        if self.camera:
            self.stats["camera_negotiated"] = self.camera.negotiated
            self.camera.close()
        super().finish()


class PolicyClient(Base):
    def __init__(self, args):
        super().__init__(args)
        self.latest = None
        self.last_request = 0
        self.pub = self.create_publisher(String, f"{NAMESPACE}/action_chunks", 1)
        self.create_subscription(String, f"{NAMESPACE}/observations", self.on_observation, 1)
        self.stats.update(successful_requests=0, service_errors=0, max_rpc_ms=0.0)

    def on_observation(self, msg):
        self.latest = json.loads(msg.data)

    def step(self):
        if self.latest is None or time.monotonic() - self.last_request < 1.25:
            return
        obs, self.latest = self.latest, None
        validate_observation(obs)
        self.last_request = started = time.monotonic()
        request = urllib.request.Request(self.args.url, data=json.dumps(obs).encode(),
                                         headers={"Content-Type": "application/json"}, method="POST")
        try:
            with urllib.request.urlopen(request, timeout=0.5) as response:
                chunk = json.loads(response.read(2_000_000))
            if chunk["request_id"] != obs["request_id"] or chunk["sequence"] != obs["sequence"]:
                raise ValueError("Policy response/request mismatch")
            self.pub.publish(String(data=json.dumps(chunk)))
            elapsed = (time.monotonic() - started) * 1000
            self.stats["successful_requests"] += 1
            self.stats["max_rpc_ms"] = max(self.stats["max_rpc_ms"], elapsed)
            self.log("policy_response", request_id=chunk["request_id"], rpc_ms=elapsed)
        except (urllib.error.URLError, TimeoutError) as exc:
            self.stats["service_errors"] += 1
            self.log("policy_service_unavailable", detail=str(exc))


class Executor(Base):
    def __init__(self, args):
        super().__init__(args)
        self.latest = None
        self.last_sequence = -1
        self.last_policy_time = None
        self.holding = False
        self.hold_samples = []
        self.handles = []
        self.create_subscription(String, f"{NAMESPACE}/action_chunks", self.on_chunk, 1)
        self.clients_by_name = {}
        self.stats.update(chunks_completed=0, goals_succeeded=0, clipped_values=0,
                          watchdog_holds=0, rejected_chunks=0)

    def on_chunk(self, msg):
        chunk = json.loads(msg.data)
        if chunk["sequence"] <= self.last_sequence:
            self.stats["rejected_chunks"] += 1
            return
        self.latest = chunk

    def cancel(self):
        for handle in self.handles:
            if handle.accepted:
                self.future(handle.cancel_goal_async(), 2.0)
        self.handles = []

    def step(self):
        now = time.monotonic()
        if self.last_policy_time is not None and now - self.last_policy_time > 1.8:
            if not self.holding:
                self.cancel()
                self.holding = True
                self.stats["watchdog_holds"] += 1
                self.log("policy_timeout_hold")
            if time.time_ns() - self.q_time > 500_000_000:
                raise RuntimeError("Feedback stale while holding")
            self.hold_samples.append(self.q.copy())
        if self.latest is None:
            return
        chunk, self.latest = self.latest, None
        self.guard()  # Check the running hardware classes before any action group.
        if time.time_ns() - self.q_time > 300_000_000:
            raise RuntimeError("Feedback stale before action")
        try:
            targets, clipped = bounded_targets(chunk, self.q, self.anchor, self.manifest)
        except (ValueError, KeyError, TypeError) as exc:
            self.stats["rejected_chunks"] += 1
            self.log("chunk_rejected", detail=str(exc))
            return
        self.last_sequence = chunk["sequence"]
        self.last_policy_time = now
        self.holding = False
        self.stats["clipped_values"] += clipped
        initial = self.q.copy()
        start_ns = self.get_clock().now().nanoseconds + 200_000_000
        for side, arm_indexes, grip_index in (("left", list(range(7)), 7),
                                              ("right", list(range(8, 15)), 15)):
            for suffix, indexes in (("joint_trajectory_controller", arm_indexes),
                                    ("gripper_controller", [grip_index])):
                controller = f"{side}_{suffix}"
                if controller not in self.clients_by_name:
                    self.clients_by_name[controller] = ActionClient(
                        self, FollowJointTrajectory, f"{NAMESPACE}/{controller}/follow_joint_trajectory")
                client = self.clients_by_name[controller]
                if not client.wait_for_server(timeout_sec=2.0):
                    raise RuntimeError(f"Action server missing: {controller}")
                goal = FollowJointTrajectory.Goal()
                goal.trajectory.joint_names = [JOINTS[i] for i in indexes]
                goal.trajectory.header.stamp = Time(sec=start_ns // 10**9, nanosec=start_ns % 10**9)
                for step, row in enumerate(np.vstack([initial, targets])):
                    offset_ns = 50_000_000 + step * int(PERIOD * 1e9)
                    point = JointTrajectoryPoint()
                    point.positions = [float(row[i]) for i in indexes]
                    point.velocities = [0.0] * len(indexes)
                    point.time_from_start = Duration(sec=offset_ns // 10**9, nanosec=offset_ns % 10**9)
                    goal.trajectory.points.append(point)
                handle = self.future(client.send_goal_async(goal))
                if not handle.accepted:
                    raise RuntimeError(f"Action rejected: {controller}")
                self.handles.append(handle)
        results = [h.get_result_async() for h in self.handles]
        for result in results:
            response = self.future(result, 3.0)
            if response.status != GoalStatus.STATUS_SUCCEEDED or response.result.error_code != 0:
                raise RuntimeError(f"Trajectory failed: {response.status}, {response.result}")
            self.stats["goals_succeeded"] += 1
        self.handles = []
        self.stats["chunks_completed"] += 1
        self.log("chunk_executed", request_id=chunk["request_id"], target=targets[-1].tolist(),
                 feedback=self.q.tolist(), clipped_values=clipped)

    def finish(self):
        self.cancel()
        if self.hold_samples:
            self.stats["hold_position_span_rad"] = float(np.max(np.ptp(self.hold_samples, axis=0)))
            self.stats["hold_samples"] = len(self.hold_samples)
        super().finish()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("role", choices=["observer", "policy", "executor"])
    parser.add_argument("--run-dir", type=Path, required=True)
    parser.add_argument("--duration", type=float, default=20)
    parser.add_argument("--camera", choices=["real", "synthetic"], default="real")
    parser.add_argument("--device", default="/dev/v4l/by-id/usb-Arducam_Arducam_B0495__USB3_2.3MP_-video-index0")
    parser.add_argument("--url", default="")
    args = parser.parse_args()
    rclpy.init()
    node = {"observer": Observer, "policy": PolicyClient, "executor": Executor}[args.role](args)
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
