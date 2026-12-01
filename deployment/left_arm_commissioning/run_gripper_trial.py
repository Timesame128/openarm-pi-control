"""Audit motor-8-only ROS2 control; default read-only, optional bounded open/return."""
import argparse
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
from std_srvs.srv import SetBool, Trigger


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--enable-motion", action="store_true")
    args = parser.parse_args()
    root = Path(__file__).resolve().parent
    def snapshot():
        command = [str(root.parent / ".venv/bin/python"), str(root.parent / "read_feedback.py"),
                   "--interface", "can1", "--count", "1"]
        return json.loads(subprocess.check_output(command, text=True, timeout=3).splitlines()[-1])
    before = snapshot()
    if before["motor_status_codes"] != [0] * 8:
        raise RuntimeError("All motors must initially be disabled")
    os.environ["ROS_DOMAIN_ID"] = "78"
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    rclpy.init()
    node = rclpy.create_node("gripper_acceptance")
    samples = []
    def receive(message):
        if message.name == ["openarm_left_gripper_motor_joint"] and len(message.position) == 1:
            samples.append((time.monotonic(), message.position[0]))
    node.create_subscription(JointState, "/openarm_left/gripper_motor_state", receive, qos_profile_sensor_data)
    step = node.create_client(SetBool, "/openarm_left/gripper/step")
    stop = node.create_client(Trigger, "/openarm_left/gripper/stop")
    channel = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    channel.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
    channel.bind(("can1",))
    channel.setblocking(False)
    report = {"before": before, "motion_enabled": args.enable_motion, "passed": False}
    unexpected = []
    counts = {"read_queries": 0, "motor8_commands": 0}
    last_status = None
    fd, log_name = tempfile.mkstemp(prefix="gripper_trial_", suffix=".log", dir=root)
    with os.fdopen(fd, "w") as log:
        command = ["bash", str(root / "run_gripper_ros2.sh"), "--ros-args", "-p",
                   "allow_motor_enable:=" + ("true" if args.enable_motion else "false")]
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        def watch():
            nonlocal last_status
            rclpy.spin_once(node, timeout_sec=0.02)
            while select.select([channel], [], [], 0)[0]:
                frame = channel.recv(72)
                can_id, length = struct.unpack_from("=IB", frame)
                data = frame[8:8 + length]
                if can_id == 24 and length == 8:
                    last_status = data[0] >> 4
                elif can_id in range(17, 24):
                    continue
                elif can_id == 0x7FF and data in (
                        bytes([8, 0, 0xCC, 0, 0, 0, 0, 0]), bytes([8, 0, 0x33, 10, 0, 0, 0, 0])):
                    counts["read_queries"] += 1
                elif args.enable_motion and can_id == 8 and length == 8 and data != bytes([255] * 7 + [0xFE]):
                    counts["motor8_commands"] += 1
                else:
                    unexpected.append({"can_id": can_id, "data": data.hex()})
            if unexpected:
                raise RuntimeError(f"Unexpected CAN traffic: {unexpected[:3]}")
            if process.poll() is not None:
                raise RuntimeError(f"Gripper node exited; see {log_name}")
            if samples:
                if time.monotonic() - samples[-1][0] > 0.25:
                    raise RuntimeError("Gripper ROS2 feedback stalled")
                if not math.isfinite(samples[-1][1]):
                    raise RuntimeError("Invalid motor angle")
        def until(predicate, seconds):
            deadline = time.monotonic() + seconds
            while not predicate() and time.monotonic() < deadline:
                watch()
            if not predicate():
                raise RuntimeError("Gripper service/feedback timeout")
        def wait(seconds):
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                watch()
        def call(client, request):
            future = client.call_async(request)
            until(future.done, 3)
            return future.result()
        try:
            until(lambda: len(samples) >= 20 and step.service_is_ready() and stop.service_is_ready(), 8)
            reference = samples[-1][1]
            report["reference_motor_rad"] = reference
            if args.enable_motion:
                wait(2)
                if last_status != 1:
                    raise RuntimeError("Motor 8 not enabled")
                request = SetBool.Request(); request.data = True
                if not call(step, request).success:
                    raise RuntimeError("Open step rejected")
                first = len(samples)
                print("GRIPPER_OPEN_STEP: bounded +0.1 rad motor-angle target", flush=True)
                wait(5.5)
                peak = max(q for _, q in samples[first:])
                request.data = False
                if not call(step, request).success:
                    raise RuntimeError("Return step rejected")
                print("GRIPPER_RETURN_STEP: returning toward initial motor angle", flush=True)
                wait(5.5)
                ending = samples[-1][1]
                report.update(opening_motor_rad=peak - reference,
                              closing_motor_rad=peak - ending,
                              return_error_motor_rad=abs(ending - reference))
                if peak - reference < 0.02 or peak - ending < 0.02 or abs(ending - reference) > 0.05:
                    raise RuntimeError("Insufficient measured opening/closing or excessive return error")
                if not call(stop, Trigger.Request()).success:
                    raise RuntimeError("Gripper stop rejected")
                wait(0.3)
                if last_status != 0:
                    raise RuntimeError("Motor 8 did not report disabled after stop")
                print("GRIPPER_MOTION_AND_STOP_PASS", flush=True)
            else:
                request = SetBool.Request(); request.data = True
                if call(step, request).success or last_status != 0:
                    raise RuntimeError("Read-only mode did not reject an actuation request")
                print("GRIPPER_READONLY_PASS: step request rejected; only motor-8 read queries observed", flush=True)
            report["passed"] = True
        except Exception as error:
            report["error"] = str(error)
            print(f"GRIPPER_TRIAL_STOPPED: {error}", flush=True)
        finally:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=6)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGTERM)
                    process.wait(timeout=3)
            channel.close()
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
    report.update(can_audit=counts, unexpected_can_frames=unexpected, launch_log=log_name, after=snapshot())
    report["all_disabled_after"] = report["after"]["motor_status_codes"] == [0] * 8
    report["passed"] = report["passed"] and report["all_disabled_after"]
    with Path(log_name).with_suffix(".json").open("x") as stream:
        json.dump(report, stream, indent=2)
    print(json.dumps(report, indent=2), flush=True)
    if not report["passed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
