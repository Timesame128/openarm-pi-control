"""Measure cancellation while joint 7 is moving, then return toward its start."""
import json
import math
from pathlib import Path
import tempfile
import time
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from control_msgs.action import FollowJointTrajectory
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint


def main():
    rclpy.init()
    node = rclpy.create_node("left_cancel_acceptance")
    names = [f"openarm_left_joint{i}" for i in range(1, 8)]
    samples = []
    def receive(message):
        if set(message.name) == set(names) and len(message.position) == 7:
            values = dict(zip(message.name, message.position))
            samples.append((time.monotonic(), [values[name] for name in names]))
    node.create_subscription(JointState, "/openarm_left/joint_states", receive, qos_profile_sensor_data)
    path = "/openarm_left/left_joint_trajectory_controller/follow_joint_trajectory"
    action = ActionClient(node, FollowJointTrajectory, path)
    cancel = node.create_client(CancelGoal, path + "/_action/cancel_goal")
    def spin_until(predicate, seconds):
        deadline = time.monotonic() + seconds
        while not predicate() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.02)
        if not predicate():
            raise RuntimeError("Cancellation acceptance test timed out")
    def send(start, target, seconds):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = names
        for q, sec, nano in ((start, 0, 100000000), (target, seconds, 0)):
            point = JointTrajectoryPoint()
            point.positions = q
            point.velocities = [0.0] * 7
            point.time_from_start.sec = sec
            point.time_from_start.nanosec = nano
            goal.trajectory.points.append(point)
        future = action.send_goal_async(goal)
        spin_until(future.done, 3)
        if not future.result().accepted:
            raise RuntimeError("Goal rejected")
        return future.result()
    try:
        spin_until(lambda: samples and action.server_is_ready() and cancel.service_is_ready(), 6)
        reference = samples[-1][1]
        target = reference.copy()
        target[6] += math.radians(1)
        handle = send(reference, target, 8)
        result = handle.get_result_async()
        spin_until(lambda: samples[-1][1][6] - reference[6] >= math.radians(0.2) or result.done(), 8)
        if result.done():
            raise RuntimeError("Goal ended before a moving cancellation could be tested")
        moved = samples[-1][1][6] - reference[6]
        request = cancel.call_async(CancelGoal.Request())
        spin_until(request.done, 3)
        reply = request.result()
        if reply.return_code != 0 or not reply.goals_canceling:
            raise RuntimeError("Cancel request did not select an active goal")
        spin_until(result.done, 3)
        if result.result().status != GoalStatus.STATUS_CANCELED:
            raise RuntimeError("Goal did not reach CANCELED state")
        settled_after = time.monotonic() + 0.3
        while time.monotonic() < settled_after:
            rclpy.spin_once(node, timeout_sec=0.02)
        first = len(samples)
        until = time.monotonic() + 1
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.02)
        stopped_samples = [q[6] for _, q in samples[first:]]
        if len(stopped_samples) < 20:
            raise RuntimeError("Insufficient feedback to verify stopping")
        drift = max(stopped_samples) - min(stopped_samples)
        report = {"moved_before_cancel_degrees": math.degrees(moved),
                  "post_cancel_one_second_range_degrees": math.degrees(drift),
                  "action_status": result.result().status,
                  "passed": drift <= math.radians(0.15)}
        with tempfile.NamedTemporaryFile(mode="w", prefix="cancel_result_", suffix=".json",
                                         dir=Path(__file__).resolve().parent, delete=False) as stream:
            json.dump(report, stream, indent=2)
            print(f"Report: {stream.name}", flush=True)
        print(json.dumps(report), flush=True)
        if not report["passed"]:
            raise RuntimeError("Position did not settle after cancellation")
        return_handle = send(samples[-1][1], reference, 4)
        returned = return_handle.get_result_async()
        spin_until(returned.done, 10)
        if returned.result().status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError("Post-cancel return did not succeed")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
