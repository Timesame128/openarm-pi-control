"""Bounded, supervised real-left-arm hold then optional one-degree test."""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--small-step", action="store_true")
    parser.add_argument("--cancel-test", action="store_true")
    parser.add_argument("--read-only", action="store_true")
    args = parser.parse_args()
    root = Path(__file__).resolve().parent
    raw_command = [str(root.parent / ".venv/bin/python"), str(root.parent / "read_feedback.py"),
                   "--interface", "can1", "--count", "1"]
    def snapshot():
        return json.loads(subprocess.check_output(raw_command, text=True, timeout=3).splitlines()[-1])
    before = snapshot()
    if before["motor_status_codes"] != [0] * 8:
        raise RuntimeError("Preflight requires all eight motors disabled")
    reference = before["qpos_rad"][:7]
    os.environ["ROS_DOMAIN_ID"] = "78"
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    rclpy.init()
    node = rclpy.create_node("supervised_left_trial")
    states = []
    names = [f"openarm_left_joint{i}" for i in range(1, 8)]
    def receive(message):
        if set(message.name) == set(names) and len(message.position) == 7:
            mapped = dict(zip(message.name, message.position))
            states.append((time.monotonic(), [mapped[name] for name in names]))
    node.create_subscription(JointState, "/openarm_left/joint_states", receive, qos_profile_sensor_data)
    report = {"before": before, "motion_requested": args.small_step, "passed": False}
    log_fd, log_name = tempfile.mkstemp(prefix="active_trial_", suffix=".log", dir=root)
    motion = None
    with os.fdopen(log_fd, "w") as log:
        process = subprocess.Popen(["bash", str(root / "run_left_ros2.sh"),
                                    "allow_motor_enable:=" + ("false" if args.read_only else "true")],
                                   stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        def watch():
            rclpy.spin_once(node, timeout_sec=0.02)
            if process.poll() is not None:
                raise RuntimeError(f"Driver exited; see {log_name}")
            if states:
                if time.monotonic() - states[-1][0] > 0.25:
                    raise RuntimeError("ROS2 feedback stalled")
                if not all(math.isfinite(q) and abs(q - start) <= math.radians(1.5)
                           for q, start in zip(states[-1][1], reference)):
                    raise RuntimeError("Measured excursion exceeds 1.5 degrees; stopping trial")
        try:
            deadline = time.monotonic() + 10
            while not states and time.monotonic() < deadline:
                watch()
            if not states:
                raise RuntimeError("No joint state after activation")
            until = time.monotonic() + 5
            while time.monotonic() < until:
                watch()
            # Keep the ROS2 executor alive while another process reads all eight
            # motors. A blocking check_output here can age our own watchdog.
            motion = subprocess.Popen(raw_command, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
            deadline = time.monotonic() + 3
            while motion.poll() is None and time.monotonic() < deadline:
                watch()
            if motion.poll() is None or motion.returncode != 0:
                raise RuntimeError("Active snapshot failed")
            output, error = motion.communicate(timeout=1)
            enabled = json.loads(output.splitlines()[-1])
            motion = None
            report["enabled_snapshot"] = enabled
            expected_status = [0] * 8 if args.read_only else [1] * 7 + [0]
            if enabled["motor_status_codes"] != expected_status:
                raise RuntimeError("Expected seven enabled arm motors and a disabled gripper")
            print("READONLY_HOLD_PASS" if args.read_only else "HOLD_PASS: seven arm motors enabled, gripper disabled, stable feedback for five seconds", flush=True)
            if args.read_only:
                motion = subprocess.Popen(["/usr/bin/python3", str(root / "small_step.py")], stdout=log, stderr=subprocess.STDOUT)
                deadline = time.monotonic() + 8
                while motion.poll() is None and time.monotonic() < deadline:
                    watch()
                if motion.poll() is None or motion.returncode != 0:
                    raise RuntimeError("Read-only client discovery test failed")
                if args.small_step or args.cancel_test:
                    raise RuntimeError("Cannot execute a motion trial in read-only mode")
            if args.small_step:
                motion = subprocess.Popen(["/usr/bin/python3", str(root / "small_step.py"), "--execute"],
                                          stdout=log, stderr=subprocess.STDOUT)
                deadline = time.monotonic() + 22
                while motion.poll() is None and time.monotonic() < deadline:
                    watch()
                if motion.poll() is None or motion.returncode != 0:
                    raise RuntimeError("Small-step acceptance failed or timed out; see launch log")
                print("SMALL_STEP_PASS: measured one-degree excursion and return passed", flush=True)
            if args.cancel_test:
                motion = subprocess.Popen(["/usr/bin/python3", str(root / "cancel_test.py")],
                                          stdout=log, stderr=subprocess.STDOUT)
                deadline = time.monotonic() + 25
                while motion.poll() is None and time.monotonic() < deadline:
                    watch()
                if motion.poll() is None or motion.returncode != 0:
                    raise RuntimeError("Moving cancellation test failed; see launch log")
                print("CANCEL_PASS: moving goal canceled and feedback position settled", flush=True)
            report["passed"] = True
        except Exception as error:
            report["error"] = str(error)
            print(f"TRIAL_STOPPED: {error}", flush=True)
        finally:
            if motion is not None and motion.poll() is None:
                motion.terminate()
                motion.wait(timeout=3)
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=6)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGTERM)
                    process.wait(timeout=3)
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
    report["launch_log"] = log_name
    report["after"] = snapshot()
    report["all_disabled_after"] = report["after"]["motor_status_codes"] == [0] * 8
    report["passed"] = report["passed"] and report["all_disabled_after"]
    with Path(log_name).with_suffix(".json").open("x") as stream:
        json.dump(report, stream, indent=2)
    print(json.dumps(report, indent=2), flush=True)
    if not report["passed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
