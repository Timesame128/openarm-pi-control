"""Bounded integration check; rejects real hardware before sending action goals."""
import json
import math
import time
import uuid
from datetime import datetime, timezone
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

from mock_model import (CONTROLLERS, JOINTS, NAMESPACE, PLUGIN, arm_joints,
                        gripper_joint, load_mock_model)


class Check(Node):
    def __init__(self):
        super().__init__("offline_verification", namespace=NAMESPACE)
        self.positions = {}
        self.last_feedback = 0.0
        self.feedback_count = 0
        self.active_goal = None
        self.create_subscription(JointState, f"{NAMESPACE}/joint_states", self.on_state,
                                 qos_profile_sensor_data)
        self.action_clients = {}
        _, self.manifest = load_mock_model()
        self.report = {"passed": False, "hardware_control": False,
                       "model": self.manifest, "checks": []}

    def on_state(self, msg):
        positions = dict(zip(msg.name, msg.position))
        if not set(JOINTS).issubset(positions):
            return
        if not all(math.isfinite(positions[j]) for j in JOINTS):
            return
        self.positions = positions
        self.last_feedback = time.monotonic()
        self.feedback_count += 1

    def wait(self, predicate, timeout, label):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)
            if predicate():
                return
        raise RuntimeError(f"Timeout waiting for {label}")

    def future(self, pending, timeout=8.0):
        self.wait(pending.done, timeout, "ROS response")
        return pending.result()

    def service(self, service_type, suffix):
        client = self.create_client(service_type, f"{NAMESPACE}/controller_manager/{suffix}")
        try:
            if not client.wait_for_service(timeout_sec=4.0):
                raise RuntimeError(f"Missing service: {suffix}")
            return self.future(client.call_async(service_type.Request()))
        finally:
            self.destroy_client(client)

    def mock_guard(self):
        components = self.service(ListHardwareComponents, "list_hardware_components").component
        expected = self.manifest["components"]
        if (len(components) != 2 or {c.name for c in components} != set(expected) or
                any(c.class_type != PLUGIN or c.state.id != 3 for c in components)):
            raise RuntimeError("Refusing action: hardware must be exactly two active GenericSystem mocks")
        self.report["hardware"] = [
            {"name": c.name, "plugin": c.class_type, "state": c.state.label} for c in components]

    def goal(self, controller, joints, target, seconds):
        self.mock_guard()  # Check the running manager before EVERY action.
        self.wait(lambda: self.positions and time.monotonic() - self.last_feedback < 0.5,
                  3.0, "fresh joint feedback")
        for name, value in zip(joints, target):
            spec = self.manifest["joints"][name]
            if not math.isfinite(value) or not spec["lower"] <= value <= spec["upper"]:
                raise RuntimeError(f"Mock target violates model limits: {name}={value}")
        if controller not in self.action_clients:
            self.action_clients[controller] = ActionClient(
                self, FollowJointTrajectory, f"{NAMESPACE}/{controller}/follow_joint_trajectory")
        client = self.action_clients[controller]
        if not client.wait_for_server(timeout_sec=4.0):
            raise RuntimeError(f"Missing action server: {controller}")
        request = FollowJointTrajectory.Goal()
        request.trajectory.joint_names = joints
        for values, offset in (([self.positions[j] for j in joints], 0.1),
                               (target, seconds + 0.1)):
            point = JointTrajectoryPoint()
            point.positions = values
            point.velocities = [0.0] * len(joints)
            point.time_from_start = Duration(sec=int(offset),
                                            nanosec=int(round((offset % 1) * 1e9)))
            request.trajectory.points.append(point)
        handle = self.future(client.send_goal_async(request))
        if not handle.accepted:
            raise RuntimeError("Mock trajectory rejected")
        self.active_goal = handle
        return handle

    def move(self, controller, joints, target, seconds=1.2):
        handle = self.goal(controller, joints, target, seconds)
        response = self.future(handle.get_result_async(), seconds + 4.0)
        self.active_goal = None
        if response.status != GoalStatus.STATUS_SUCCEEDED or response.result.error_code != 0:
            raise RuntimeError(f"Mock action failed: {response.status}, {response.result}")
        self.wait(lambda: all(abs(self.positions[j] - v) < 0.001 for j, v in zip(joints, target)),
                  2.0, "target position feedback")
        self.report["checks"].append({"action": controller, "status": "succeeded",
                                      "joints": joints, "target": target})

    def run(self):
        self.mock_guard()
        self.wait(lambda: self.feedback_count >= 5, 5.0, "16 joint feedback values")
        response = self.service(ListControllers, "list_controllers")
        active = sorted(c.name for c in response.controller if c.state == "active")
        if active != sorted(CONTROLLERS):
            raise RuntimeError(f"Unexpected active controllers: {active}")
        self.report["active_controllers"] = active
        self.report["joint_count"] = len(JOINTS)
        initial = dict(self.positions)
        for side in ("left", "right"):
            joints = arm_joints(side)
            base = [initial[j] for j in joints]
            target = list(base)
            target[-1] += math.radians(0.5)
            self.move(f"{side}_joint_trajectory_controller", joints, target)
            self.move(f"{side}_joint_trajectory_controller", joints, base)
            name = gripper_joint(side)
            if self.manifest["joints"][name]["unit"] != "rad":
                raise RuntimeError("This test expects the installed revolute gripper model")
            limits = self.manifest["joints"][name]
            delta = 0.01 if initial[name] + 0.01 <= limits["upper"] else -0.01
            self.move(f"{side}_gripper_controller", [name], [initial[name] + delta])
            self.move(f"{side}_gripper_controller", [name], [initial[name]])

        joints = arm_joints("left")
        base = [self.positions[j] for j in joints]
        target = list(base)
        target[-1] += math.radians(0.5)
        handle = self.goal("left_joint_trajectory_controller", joints, target, 3.0)
        started = time.monotonic()
        self.wait(lambda: time.monotonic() - started >= 0.6, 1.5, "cancel test delay")
        canceled = self.future(handle.cancel_goal_async())
        if not canceled.goals_canceling:
            raise RuntimeError("Cancel request was not accepted")
        response = self.future(handle.get_result_async(), 3.0)
        self.active_goal = None
        if response.status != GoalStatus.STATUS_CANCELED:
            raise RuntimeError(f"Expected CANCELED, got {response.status}")
        settled = time.monotonic()
        self.wait(lambda: time.monotonic() - settled >= 0.2, 1.0, "mock hold settle")
        values = []
        started = time.monotonic()
        while time.monotonic() - started < 0.6:
            rclpy.spin_once(self, timeout_sec=0.02)
            if time.monotonic() - self.last_feedback > 0.5:
                raise RuntimeError("Feedback went stale during hold verification")
            values.append(self.positions[joints[-1]])
        span = max(values) - min(values)
        if span > 0.0001:
            raise RuntimeError(f"Mock position did not hold after cancellation: {span}")
        self.report["cancel"] = {"status": "canceled", "hold_span_rad": span,
                                  "measurement_seconds": 0.6}
        self.move("left_joint_trajectory_controller", joints, base)
        self.report["feedback_messages"] = self.feedback_count
        self.report["passed"] = True


def main():
    rclpy.init()
    checker = None
    result_dir = (Path(__file__).resolve().parent / "results" /
                  (datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ") + "_" + uuid.uuid4().hex[:8]))
    result_dir.mkdir(parents=True, exist_ok=False)
    report = {"passed": False, "hardware_control": False}
    try:
        checker = Check()
        report = checker.report
        checker.run()
    except Exception as exc:
        report["error"] = f"{type(exc).__name__}: {exc}"
    finally:
        if checker:
            if checker.active_goal is not None:
                try:
                    checker.future(checker.active_goal.cancel_goal_async(), 2.0)
                except Exception:
                    pass
            checker.destroy_node()
        rclpy.shutdown()
        result_path = result_dir / "result.json"
        result_path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        print(json.dumps({"passed": report["passed"], "result": str(result_path),
                          "error": report.get("error")}), flush=True)
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
