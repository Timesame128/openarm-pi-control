"""Request cancellation of trajectories on this left-arm controller only.

This is a ROS2 software request, not a physical emergency stop or power cut.
"""
import rclpy
from action_msgs.srv import CancelGoal


def main():
    rclpy.init()
    node = rclpy.create_node("cancel_left_trajectory")
    client = node.create_client(CancelGoal,
        "/openarm_left/left_joint_trajectory_controller/follow_joint_trajectory/_action/cancel_goal")
    try:
        if not client.wait_for_service(timeout_sec=3):
            raise RuntimeError("No active trajectory cancellation service; use the on-site stop if needed")
        # Installed action_msgs policy: zero UUID and zero timestamp cancel all
        # goals on this particular action server, without touching other arms.
        future = client.call_async(CancelGoal.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=3)
        if not future.done():
            raise RuntimeError("Cancellation response timeout; use the on-site stop if needed")
        response = future.result()
        print(f"return_code={response.return_code}; goals_canceling={len(response.goals_canceling)}")
        if response.return_code != CancelGoal.Response.ERROR_NONE:
            raise RuntimeError("Cancellation rejected; check controller feedback and the physical arm")
        if not response.goals_canceling:
            print("No trajectory entered CANCELING; this does not prove the physical arm has stopped")
        else:
            print("Cancellation accepted; confirm actual stopping from feedback and on-site observation")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
