"""Publish unassigned, raw motor feedback to ROS2. No motor command interface.

Run with Ubuntu's Python 3.10 after sourcing ROS2 Humble. The CAN reader runs
in the separate Python 3.12 environment; only JSON crosses that boundary.
"""
import argparse
import json
import os
from pathlib import Path
import queue
import subprocess
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState


class ReadOnlyFeedback(Node):
    def __init__(self, interface, arm_side):
        super().__init__("openarm_readonly_feedback")
        root = Path(__file__).resolve().parent
        self.pending = queue.Queue(maxsize=1)
        self.arm_side = arm_side
        self.publisher = self.create_publisher(JointState, "/openarm/raw_joint_states", 10)
        child_env = os.environ.copy()
        # ROS2 Humble's Python 3.10 modules must not enter the Python 3.12 reader.
        for name in ("PYTHONPATH", "PYTHONHOME", "VIRTUAL_ENV"):
            child_env.pop(name, None)
        self.reader = subprocess.Popen(
            [os.environ.get("OPENARM_READER_PYTHON", str(Path.home() / "openarm_reproduce_20261017/.venv/bin/python")),
             str(root / "read_feedback.py"),
             "--interface", interface, "--count", "1000000000"],
            stdout=subprocess.PIPE, text=True, bufsize=1, env=child_env,
        )
        self.worker = threading.Thread(target=self.receive, daemon=True)
        self.worker.start()
        self.timer = self.create_timer(0.05, self.publish_latest)
        self.get_logger().info(
            f"Read-only {interface} -> /openarm/raw_joint_states; side {arm_side}; "
            "motor_8 position is motor angle in radians, not jaw opening in metres"
        )

    def receive(self):
        for line in self.reader.stdout:
            try:
                state = json.loads(line)
            except json.JSONDecodeError:
                continue
            try:
                self.pending.get_nowait()
            except queue.Empty:
                pass
            self.pending.put((time.monotonic(), state))

    def publish_latest(self):
        if self.reader.poll() is not None:
            self.get_logger().error("CAN reader exited; stopping feedback publication")
            self.timer.cancel()
            return
        try:
            arrival, state = self.pending.get_nowait()
        except queue.Empty:
            return
        if time.monotonic() - arrival > 0.5:
            return
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = f"{self.arm_side}_arm"
        message.name = state["joint_order"]
        message.position = state["qpos_rad"]
        message.velocity = state["qvel_rad_s"]
        message.effort = state["qtorque_nm"]
        self.publisher.publish(message)

    def close(self):
        if self.reader.poll() is None:
            self.reader.terminate()
            try:
                self.reader.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.reader.kill()
                self.reader.wait(timeout=3)
        self.worker.join(timeout=1)
        self.reader.stdout.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--interface", choices=["can0", "can1"], default="can1")
    parser.add_argument("--arm-side", choices=["left", "right", "unassigned"], default="unassigned")
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = ReadOnlyFeedback(args.interface, args.arm_side)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
