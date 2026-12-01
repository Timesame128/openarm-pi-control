"""Extend the existing read-only bridge with source timestamps and full feedback."""
import json
from pathlib import Path
import queue
import signal
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import rclpy
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from ros2_readonly_feedback import ReadOnlyFeedback


class ObservationFeedback(ReadOnlyFeedback):
    def __init__(self):
        super().__init__("can1", "left")
        self.full_feedback = self.create_publisher(String, "/openarm_left/raw_motor_feedback", 10)

    def publish_latest(self):
        if self.reader.poll() is not None:
            self.get_logger().error("CAN reader exited; feedback publication stopped")
            self.timer.cancel()
            return
        try:
            arrival, state = self.pending.get_nowait()
        except queue.Empty:
            return
        if time.monotonic() - arrival > 0.5:
            return
        stamp = int(state["timestamp_ns"])
        message = JointState()
        message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
        message.header.frame_id = "left_arm"
        message.name = state["joint_order"]
        message.position = state["qpos_rad"]
        message.velocity = state["qvel_rad_s"]
        message.effort = state["qtorque_nm"]
        self.publisher.publish(message)
        state["arm_side"] = "left"
        state["timestamp_meaning"] = "host_unix_ns_after_all_eight_fresh_motor_replies"
        state["gripper_unit"] = "motor_radians_not_jaw_width"
        self.full_feedback.publish(String(data=json.dumps(state)))


def main():
    def terminate(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, terminate)
    rclpy.init()
    node = ObservationFeedback()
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
