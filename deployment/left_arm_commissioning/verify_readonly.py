"""Integration test on real can1: ROS2 state + no non-query motor frames."""
import json
import math
import os
from pathlib import Path
import select
import signal
import socket
import struct
import subprocess
import tempfile
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState


def main():
    root = Path(__file__).resolve().parent
    os.environ["ROS_DOMAIN_ID"] = "78"
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    report = {"mode": "real_CAN_read_only", "can_interface": "can1"}
    fd, log_name = tempfile.mkstemp(prefix="readonly_", suffix=".log", dir=root)
    channel = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    channel.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
    channel.bind(("can1",))
    channel.setblocking(False)
    rclpy.init()
    node = rclpy.create_node("verify_left_readonly")
    states = []
    node.create_subscription(JointState, "/openarm_left/joint_states", states.append, qos_profile_sensor_data)
    seen = []
    unexpected = []
    with os.fdopen(fd, "w") as log:
        process = subprocess.Popen(["bash", str(root / "run_left_ros2.sh")],
                                   stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            deadline = time.monotonic() + 15
            while time.monotonic() < deadline and len(states) < 30:
                rclpy.spin_once(node, timeout_sec=0.02)
                while select.select([channel], [], [], 0)[0]:
                    frame = channel.recv(72)
                    can_id, length = struct.unpack_from("=IB", frame)
                    if can_id not in range(0x11, 0x19):
                        data = frame[8:8 + length]
                        seen.append({"id": can_id, "data": data.hex()})
                        # State request only. No enable/disable, zero, mode, or MIT commands.
                        if not (can_id == 0x7FF and len(data) == 8 and
                                1 <= data[0] <= 7 and data[1:] == bytes([0, 0xCC, 0, 0, 0, 0, 0])):
                            unexpected.append(seen[-1])
                if process.poll() is not None:
                    raise RuntimeError(f"Launch exited early ({process.returncode}); see {log_name}")
            assert len(states) >= 30, f"Received only {len(states)} JointState messages; see {log_name}"
            expected = [f"openarm_left_joint{i}" for i in range(1, 8)]
            # JointState array order is not an API guarantee. Consumers must
            # map by name, as small_step.py does, before forming model inputs.
            assert set(states[-1].name) == set(expected), states[-1].name
            assert len(states[-1].position) == 7 and all(map(math.isfinite, states[-1].position))
            assert len(seen) >= 7, seen
            assert not unexpected, unexpected[:10]
            # The motion client's default path must be plan-only even while a
            # real robot is connected. No action controller is started here.
            plan = subprocess.run(["/usr/bin/python3", str(root / "small_step.py")],
                                  capture_output=True, text=True, timeout=8)
            assert plan.returncode == 0 and "PLAN ONLY" in plan.stdout, plan.stdout + plan.stderr
            report.update(passed=True, state_messages=len(states), motor_query_frames=len(seen),
                          unexpected_motor_frames=unexpected,
                          joint_names=list(states[-1].name), positions=list(states[-1].position),
                          dry_run_plan=plan.stdout.strip())
        finally:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGTERM)
                    process.wait(timeout=3)
            channel.close()
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
    report["launch_log"] = log_name
    report["launch_exit_code"] = process.returncode
    output = Path(log_name).with_suffix(".json")
    with output.open("x") as stream:
        json.dump(report, stream, indent=2)
    print(json.dumps(report, indent=2))
    print(f"Report: {output}")


if __name__ == "__main__":
    main()
