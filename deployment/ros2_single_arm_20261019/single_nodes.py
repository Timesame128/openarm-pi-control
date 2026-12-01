"""Single-left-arm ROS2 nodes: two-view observation, policy, execution and audit."""
import argparse
import base64
import json
import sys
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
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents
from rclpy.action import ActionClient, get_action_names_and_types, get_action_client_names_and_types_by_node
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, JointState
from std_msgs.msg import String

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "ros2_multicam_20261019"))
from camera_io import RGBStream, load_profiles
from single_contract import PERIOD, SCHEMA, VIEWS, bounded_targets, validate_observation, vector
from single_model import COMPONENT, CONTROLLERS, GROUPS, JOINTS, NAMESPACE, PLUGIN, controller_joints, load_model


class Base(Node):
    def __init__(self, args):
        super().__init__(f"single_{args.role}", namespace=NAMESPACE)
        self.args = args
        self.stats = {"role": args.role, "hardware_control": False, "failed": False, "feedback_messages": 0}
        self.events = (args.run_dir / f"{args.role}.events.jsonl").open("x", buffering=1)
        _, self.manifest = load_model()
        self.q, self.q_time, self.anchor = None, 0, None
        self.create_subscription(JointState, f"{NAMESPACE}/joint_states", self.on_state, qos_profile_sensor_data)
        self.hardware_client = self.create_client(ListHardwareComponents, f"{NAMESPACE}/controller_manager/list_hardware_components")
        self.controller_client = self.create_client(ListControllers, f"{NAMESPACE}/controller_manager/list_controllers")

    def log(self, event, **details):
        self.events.write(json.dumps({"timestamp_ns": time.time_ns(), "event": event, **details}) + "\n")

    def on_state(self, msg):
        if len(msg.name) != 8 or set(msg.name) != set(JOINTS) or len(msg.position) != 8:
            raise ValueError(f"Unexpected joint feedback: {msg.name}")
        by_name = dict(zip(msg.name, msg.position))
        self.q = vector([by_name[j] for j in JOINTS])
        self.q_time = time.time_ns()
        self.stats["feedback_messages"] += 1
        if self.anchor is not None:
            self.stats["max_feedback_motion_rad"] = max(
                self.stats.get("max_feedback_motion_rad", 0), float(np.max(abs(self.q - self.anchor))))

    def future(self, pending, timeout=4):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.01)
            if pending.done():
                return pending.result()
        raise RuntimeError("ROS2 response timed out")

    def guard(self):
        for client in (self.hardware_client, self.controller_client):
            if not client.wait_for_service(timeout_sec=3):
                raise RuntimeError("Single-left mock manager is unavailable")
        hardware = self.future(self.hardware_client.call_async(ListHardwareComponents.Request())).component
        if len(hardware) != 1 or hardware[0].name != COMPONENT or hardware[0].class_type != PLUGIN or hardware[0].state.id != 3:
            raise RuntimeError("Exactly one active LEFT GenericSystem mock is required")
        controllers = self.future(self.controller_client.call_async(ListControllers.Request())).controller
        if len(controllers) != 3 or {c.name for c in controllers} != set(CONTROLLERS) or any(c.state != "active" for c in controllers):
            raise RuntimeError("Unexpected controllers: only the left arm, gripper and state broadcaster are allowed")
        self.stats["hardware"] = [{"name": h.name, "plugin": h.class_type, "state": h.state.label} for h in hardware]
        self.stats["controllers"] = [{"name": c.name, "state": c.state, "claimed_interfaces": list(c.claimed_interfaces)} for c in controllers]

    def prepare(self):
        self.guard()
        deadline = time.monotonic() + 5
        while self.q is None and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)
        if self.q is None:
            raise RuntimeError("Eight left-arm/gripper feedback values were not received")
        self.anchor = self.q.copy()
        self.stats["initial_state"] = self.anchor.tolist()

    def finish(self):
        if self.q is not None:
            self.stats["final_state"] = self.q.tolist()
        self.events.close()
        (self.args.run_dir / f"{self.args.role}.stats.json").write_text(json.dumps(self.stats, indent=2) + "\n")


class Observer(Base):
    def __init__(self, args):
        super().__init__(args)
        self.streams, self.previous = {}, {v: 0 for v in VIEWS}
        self.sequence, self.last_publish = 0, 0
        self.pub = self.create_publisher(String, f"{NAMESPACE}/observations", 1)
        self.image_pubs = {v: self.create_publisher(CompressedImage, f"{NAMESPACE}/cameras/{v}/image/compressed", 1) for v in VIEWS}
        self.stats.update(observations=0, max_timestamp_spread_ms=0)

    def prepare(self):
        super().prepare()
        for view, profile in load_profiles(Path(__file__).with_name("camera_profiles.json")).items():
            self.streams[view] = RGBStream(view, profile, self.args.run_dir)

    def step(self):
        if time.monotonic() - self.last_publish < 0.2:
            return
        frames = {v: self.streams[v].read() for v in VIEWS}
        now = time.time_ns()
        if now - self.q_time > 200_000_000 or any(
            f is None or f[0] == self.previous[v] or not 0 <= now - f[0] <= 150_000_000 for v, f in frames.items()):
            return
        stamps = [self.q_time, *[f[0] for f in frames.values()]]
        spread = (max(stamps) - min(stamps)) / 1e6
        if spread > 150:
            return
        images, payloads = {}, {}
        for view, (stamp, rgb, original_shape) in frames.items():
            okay, jpeg = cv2.imencode(".jpg", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 90])
            if not okay:
                raise RuntimeError(f"JPEG encoding failed: {view}")
            payloads[view] = jpeg.tobytes()
            images[view] = {"view": view, "camera_source": "real", "device": self.streams[view].config["device"],
                            "timestamp_ns": stamp, "encoding": "jpeg_224x224",
                            "jpeg_base64": base64.b64encode(payloads[view]).decode(), "original_shape": original_shape}
        self.sequence += 1
        obs = {"schema": SCHEMA, "arm_side": "left", "hardware_control": False, "state_source": "ros2_mock",
               "state_unit": "model_joint_rad", "joint_order": JOINTS, "state": self.q.tolist(),
               "state_timestamp_ns": self.q_time, "images": images, "view_order": list(VIEWS),
               "sequence": self.sequence, "request_id": f"{self.args.run_dir.name}:{self.sequence}",
               "prompt": "Exercise the single LEFT arm and gripper mock flow"}
        validate_observation(obs)
        self.pub.publish(String(data=json.dumps(obs)))
        for view, data in payloads.items():
            msg = CompressedImage()
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(images[view]["timestamp_ns"], 10**9)
            msg.header.frame_id = f"{view}_camera_unconfigured"
            msg.format, msg.data = "jpeg", data
            self.image_pubs[view].publish(msg)
            if self.sequence == 1:
                (self.args.run_dir / f"{view}_input.jpg").write_bytes(data)
        self.log("observation", sequence=self.sequence, joint_order=JOINTS, state=self.q.tolist(),
                 image_timestamps_ns={v: images[v]["timestamp_ns"] for v in VIEWS}, timestamp_spread_ms=spread)
        self.stats["observations"] += 1
        self.stats["max_timestamp_spread_ms"] = max(self.stats["max_timestamp_spread_ms"], spread)
        self.previous = {v: f[0] for v, f in frames.items()}
        self.last_publish = time.monotonic()

    def finish(self):
        for view, stream in self.streams.items():
            try:
                stream.close()
            except Exception as exc:
                self.stats.update(failed=True, close_error=f"{view}: {exc}")
        self.stats["cameras"] = {v: s.summary() for v, s in self.streams.items()}
        super().finish()


class Policy(Base):
    def __init__(self, args):
        super().__init__(args)
        self.latest, self.last_request = None, 0
        self.create_subscription(String, f"{NAMESPACE}/observations", self.receive, 1)
        self.pub = self.create_publisher(String, f"{NAMESPACE}/action_chunks", 1)
        self.stats.update(successful_requests=0, service_errors=0, max_rpc_ms=0)

    def receive(self, msg):
        self.latest = json.loads(msg.data)

    def step(self):
        if self.latest is None or time.monotonic() - self.last_request < 1.25:
            return
        obs, self.latest = self.latest, None
        validate_observation(obs)
        self.last_request = time.monotonic()
        request = urllib.request.Request(self.args.url, data=json.dumps(obs).encode(),
                                         headers={"Content-Type": "application/json"}, method="POST")
        try:
            with urllib.request.urlopen(request, timeout=0.5) as response:
                chunk = json.loads(response.read(2_000_000))
            if (chunk["request_id"] != obs["request_id"] or chunk["sequence"] != obs["sequence"] or
                    chunk["joint_order"] != JOINTS or chunk["validated_views"] != list(VIEWS)):
                raise ValueError("Policy response does not match the single-left observation")
            self.pub.publish(String(data=json.dumps(chunk)))
            elapsed = (time.monotonic() - self.last_request) * 1000
            self.stats["successful_requests"] += 1
            self.stats["max_rpc_ms"] = max(self.stats["max_rpc_ms"], elapsed)
            self.log("policy_response", request_id=chunk["request_id"], action_shape=list(np.asarray(chunk["actions"]).shape), rpc_ms=elapsed)
        except (urllib.error.URLError, TimeoutError) as exc:
            self.stats["service_errors"] += 1
            self.log("policy_service_unavailable", detail=str(exc))


class Executor(Base):
    def __init__(self, args):
        super().__init__(args)
        self.latest, self.last_sequence, self.last_policy_time = None, -1, None
        self.holding, self.hold_samples, self.handles, self.action_clients_by_name = False, [], [], {}
        self.create_subscription(String, f"{NAMESPACE}/action_chunks", self.receive, 1)
        self.stats.update(chunks_completed=0, goals_succeeded=0, rejected_chunks=0, clipped_values=0, watchdog_holds=0)

    def receive(self, msg):
        chunk = json.loads(msg.data)
        if type(chunk.get("sequence")) is not int or chunk["sequence"] <= self.last_sequence:
            self.stats["rejected_chunks"] += 1
            return
        self.latest = chunk

    def cancel(self):
        for handle in self.handles:
            if handle.accepted:
                self.future(handle.cancel_goal_async(), 2)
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
                raise RuntimeError("Joint feedback became stale while holding")
            self.hold_samples.append(self.q.copy())
        if self.latest is None:
            return
        chunk, self.latest = self.latest, None
        self.guard()
        if time.time_ns() - self.q_time > 300_000_000:
            raise RuntimeError("Joint feedback is stale before execution")
        try:
            targets, clipped = bounded_targets(chunk, self.q, self.anchor, self.manifest)
        except (ValueError, KeyError, TypeError) as exc:
            self.stats["rejected_chunks"] += 1
            self.log("chunk_rejected", detail=str(exc))
            return
        self.last_sequence, self.last_policy_time, self.holding = chunk["sequence"], now, False
        self.stats["clipped_values"] += clipped
        initial, start_ns = self.q.copy(), self.get_clock().now().nanoseconds + 200_000_000
        for controller in GROUPS:
            names = controller_joints(controller)
            indexes = [JOINTS.index(j) for j in names]
            if controller not in self.action_clients_by_name:
                self.action_clients_by_name[controller] = ActionClient(
                    self, FollowJointTrajectory, f"{NAMESPACE}/{controller}/follow_joint_trajectory")
            client = self.action_clients_by_name[controller]
            if not client.wait_for_server(timeout_sec=2):
                raise RuntimeError(f"Action unavailable: {controller}")
            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = names
            goal.trajectory.header.stamp = Time(sec=start_ns // 10**9, nanosec=start_ns % 10**9)
            from trajectory_msgs.msg import JointTrajectoryPoint
            for index, row in enumerate(np.vstack([initial, targets])):
                offset_ns = 50_000_000 + index * int(PERIOD * 1e9)
                point = JointTrajectoryPoint()
                point.positions = [float(row[i]) for i in indexes]
                point.velocities = [0.0] * len(indexes)
                point.time_from_start = Duration(sec=offset_ns // 10**9, nanosec=offset_ns % 10**9)
                goal.trajectory.points.append(point)
            handle = self.future(client.send_goal_async(goal))
            if not handle.accepted:
                raise RuntimeError(f"Goal rejected: {controller}")
            self.handles.append(handle)
            self.log("goal_sent", controller=controller, joint_names=names, request_id=chunk["request_id"])
        results = [h.get_result_async() for h in self.handles]
        for pending in results:
            response = self.future(pending, 3)
            if response.status != GoalStatus.STATUS_SUCCEEDED or response.result.error_code != 0:
                raise RuntimeError(f"Action failed: {response.status}, {response.result}")
            self.stats["goals_succeeded"] += 1
        self.handles = []
        self.stats["chunks_completed"] += 1
        self.log("chunk_executed", request_id=chunk["request_id"], target=targets[-1].tolist(), feedback=self.q.tolist())

    def finish(self):
        try:
            self.cancel()
        except Exception as exc:
            self.stats.update(failed=True, cancel_error=str(exc))
        self.stats["action_clients"] = sorted(self.action_clients_by_name)
        if self.hold_samples:
            self.stats.update(hold_samples=len(self.hold_samples), hold_position_span_rad=float(np.max(np.ptp(self.hold_samples, axis=0))))
        super().finish()


class Audit(Base):
    def __init__(self, args):
        super().__init__(args)
        self.last_check = 0
        self.stats.update(observations_seen=0, chunks_seen=0, graph_checks=0, unexpected_targets=[])
        self.create_subscription(String, f"{NAMESPACE}/observations", self.observe, 10)
        self.create_subscription(String, f"{NAMESPACE}/action_chunks", self.chunk, 10)

    def observe(self, msg):
        obs = json.loads(msg.data)
        validate_observation(obs)
        self.stats["observations_seen"] += 1

    def chunk(self, msg):
        chunk = json.loads(msg.data)
        bounded_targets(chunk, self.q, self.anchor, self.manifest)
        self.stats["chunks_seen"] += 1

    def step(self):
        if time.monotonic() - self.last_check < 0.5:
            return
        self.guard()
        expected = {f"{NAMESPACE}/{c}/follow_joint_trajectory" for c in GROUPS}
        actions = {name for name, _ in get_action_names_and_types(self) if name.startswith(NAMESPACE + "/")}
        clients = ({name for name, _ in get_action_client_names_and_types_by_node(self, "single_executor", NAMESPACE)}
                   if ("single_executor", NAMESPACE) in self.get_node_names_and_namespaces() else set())
        if not actions.issubset(expected) or not clients.issubset(expected):
            self.stats["unexpected_targets"] = sorted((actions | clients) - expected)
            raise RuntimeError(f"Unexpected action interfaces: actions={actions}, clients={clients}")
        if actions != expected:
            self.last_check = time.monotonic()
            return
        seen_clients = set(self.stats.get("executor_client_targets", [])) | clients
        self.stats.update(action_interfaces=sorted(actions), executor_client_targets=sorted(seen_clients))
        self.stats["graph_checks"] += 1
        self.last_check = time.monotonic()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("role", choices=["observer", "policy", "executor", "audit"])
    parser.add_argument("--run-dir", type=Path, required=True)
    parser.add_argument("--duration", type=float, default=20)
    parser.add_argument("--url", default="")
    args = parser.parse_args()
    rclpy.init()
    node = {"observer": Observer, "policy": Policy, "executor": Executor, "audit": Audit}[args.role](args)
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
