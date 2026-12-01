"""Plan (default) or execute a 1 degree joint-7 excursion and return over 8 seconds."""
import argparse
import math
from pathlib import Path
import tempfile
import time
import json

import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--execute", action="store_true", help="Requires an already-enabled on-site-supervised driver")
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node("left_arm_small_step")
    names = [f"openarm_left_joint{i}" for i in range(1, 8)]
    samples = []

    def receive(message):
        if set(message.name) != set(names) or len(message.position) != 7:
            return
        mapped = dict(zip(message.name, message.position))
        positions = [mapped[name] for name in names]
        if all(map(math.isfinite, positions)):
            samples.append((time.monotonic(), positions))

    node.create_subscription(JointState, "/openarm_left/joint_states", receive, qos_profile_sensor_data)
    client = ActionClient(node, FollowJointTrajectory,
                          "/openarm_left/left_joint_trajectory_controller/follow_joint_trajectory")
    handle = None
    try:
        deadline = time.monotonic() + 5
        while not samples and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        if not samples:
            raise RuntimeError("No fresh left joint state; first start the read-only/commissioning entry")
        if args.execute:
            # DDS action discovery can take time. Keep processing state callbacks
            # instead of blocking in wait_for_server and aging the last sample.
            deadline = time.monotonic() + 5
            while not client.server_is_ready() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
            if not client.server_is_ready():
                raise RuntimeError("No active trajectory server; read-only mode intentionally has none")
            refresh_since = time.monotonic()
            deadline = refresh_since + 1
            while samples[-1][0] <= refresh_since and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
            if time.monotonic() - samples[-1][0] > 0.2:
                raise RuntimeError("State feedback is stale")
        reference = samples[-1][1]
        target = reference.copy()
        target[6] += math.radians(1)
        print(json.dumps({"joint_names": names, "start_rad": reference,
                          "joint7_out_rad": target[6], "out_seconds": 4, "return_seconds": 8,
                          "execute": args.execute}), flush=True)
        if not args.execute:
            print("PLAN ONLY: no trajectory was sent")
            return
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = names
        for seconds, nanoseconds, positions in ((0, 100000000, reference), (4, 0, target), (8, 0, reference)):
            point = JointTrajectoryPoint()
            point.positions = positions
            point.velocities = [0.0] * 7
            point.time_from_start.sec = seconds
            point.time_from_start.nanosec = nanoseconds
            goal.trajectory.points.append(point)
        future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, future, timeout_sec=3)
        if not future.done() or not future.result().accepted:
            raise RuntimeError("Trajectory goal was not accepted")
        handle = future.result()
        result = handle.get_result_async()
        started = time.monotonic()
        while not result.done() and time.monotonic() - started < 18:
            rclpy.spin_once(node, timeout_sec=0.05)
            if time.monotonic() - samples[-1][0] > 0.25:
                raise RuntimeError("Feedback stopped during the test; canceling")
        if not result.done():
            raise RuntimeError("Trajectory result timeout; canceling")
        response = result.result()
        if response.status != GoalStatus.STATUS_SUCCEEDED or response.result.error_code != 0:
            raise RuntimeError(f"Trajectory did not succeed: status={response.status}; {response.result.error_string}")
        measurements = [q for timestamp, q in samples if timestamp >= started]
        peak = max(q[6] - reference[6] for q in measurements)
        end_error = abs(samples[-1][1][6] - reference[6])
        report = {"timestamp_ns": time.time_ns(), "commanded_joint7_degrees": 1,
                  "measured_peak_degrees": math.degrees(peak),
                  "measured_return_error_degrees": math.degrees(end_error),
                  "passed": peak >= math.radians(0.5) and end_error <= math.radians(0.5)}
        with tempfile.NamedTemporaryFile(mode="w", prefix="motion_result_", suffix=".json",
                                         dir=Path(__file__).resolve().parent, delete=False) as stream:
            json.dump(report, stream, indent=2)
            print(f"Report: {stream.name}")
        print(json.dumps(report))
        if not report["passed"]:
            raise RuntimeError("Measured motion/return did not meet the small-step acceptance check")
    finally:
        if handle is not None and rclpy.ok():
            pending = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(node, pending, timeout_sec=2)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
