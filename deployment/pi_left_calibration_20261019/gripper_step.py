"""One previously commissioned +0.1 rad motor-8 step, then disable.

Default is read-only and verifies that a step request is rejected. This uses
the existing bounded ROS2 node, without modifying its guards or zero position.
The shell entry owns the shared CAN1 lock for the whole operation.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import socket
import struct
import subprocess
import time
import uuid

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool, Trigger

TASK = Path(__file__).resolve().parent
ROOT = TASK.parent


def classify_local(can_id, payload, motion_allowed):
    if can_id == 0x7ff and payload in [bytes([i, 0, 0xcc, 0, 0, 0, 0, 0]) for i in range(1, 9)]:
        return 'state_query'
    if can_id == 0x7ff and payload == bytes([8, 0, 0x33, 10, 0, 0, 0, 0]):
        return 'mode_read'
    if motion_allowed and can_id == 8 and len(payload) == 8:
        if payload == bytes([255] * 7 + [0xfc]): return 'motor8_enable'
        if payload == bytes([255] * 7 + [0xfd]): return 'motor8_disable'
        if payload[:7] == bytes([255] * 7): raise ValueError('Prohibited special motor command')
        return 'motor8_mit'
    raise ValueError(f'Unexpected local CAN command {can_id:#x} {payload.hex()}')


def check_baseline(record, current_motor_rad, offset=.1):
    if (record.get('schema') != 'openarm_left_physical_measurement_v1'
            or record.get('arm_side') != 'left' or record.get('source_audit_passed') is not True
            or record.get('feedback_stable') is not True or record.get('hardware_control') is not False):
        raise ValueError('Need a stable, audited baseline measurement')
    baseline = float(record['motor_median_rad'][7])
    if (not math.isfinite(baseline) or not math.isfinite(current_motor_rad)
            or not math.isfinite(offset) or not 0 < abs(offset) <= .1
            or not baseline - .02 <= current_motor_rad <= baseline + .20
            or not baseline - .02 <= current_motor_rad + offset <= baseline + .20):
        raise ValueError('Calibration steps must stay within +0.20 rad of the original measured opening')
    return baseline


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--step-and-disable', action='store_true')
    parser.add_argument('--baseline-measurement', type=Path)
    parser.add_argument('--target-offset-rad', type=float,
                        help='Use the measurement node for a bounded signed offset; requires baseline even in read-only mode')
    args = parser.parse_args()
    if (args.step_and_disable or args.target_offset_rad is not None) and args.baseline_measurement is None:
        parser.error('--step-and-disable requires the original --baseline-measurement')
    run = TASK / 'gripper_steps' / (time.strftime('%Y%m%dT%H%M%SZ', time.gmtime()) + '_' + uuid.uuid4().hex[:8])
    run.mkdir(parents=True, exist_ok=False)
    offset = .1 if args.target_offset_rad is None else args.target_offset_rad
    report = {'passed': False, 'motion_enabled': args.step_and_disable, 'error': None,
              'commanded_excursion_rad': offset if args.step_and_disable else 0., 'unexpected_local_frames': []}
    clean = os.environ.copy()
    for name in ('PYTHONPATH', 'PYTHONHOME', 'VIRTUAL_ENV'): clean.pop(name, None)

    def snapshot():
        result = subprocess.run([str(ROOT / '.venv/bin/python'), str(ROOT / 'read_feedback.py'),
                                 '--interface', 'can1', '--count', '3'],
                                env=clean, capture_output=True, text=True, timeout=5)
        if result.returncode: raise RuntimeError(result.stderr)
        values = [json.loads(line) for line in result.stdout.splitlines() if line.startswith('{')]
        if len(values) != 3: raise ValueError('Expected three fresh all-motor snapshots')
        return values

    channel = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    channel.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
    channel.bind(('can1',)); channel.setblocking(False)
    frames, statuses, samples = [], {}, []

    def drain():
        while True:
            try: raw, _, flags, _ = channel.recvmsg(72)
            except BlockingIOError: break
            can_id, length = struct.unpack_from('=IB', raw)
            payload = raw[8:8 + length]
            local = bool(flags & socket.MSG_DONTROUTE)
            frame = {'stamp_ns': time.time_ns(), 'can_id': can_id, 'data_hex': payload.hex(), 'local_origin': local}
            frames.append(frame)
            if local:
                try: frame['kind'] = classify_local(can_id, payload, args.step_and_disable)
                except ValueError:
                    report['unexpected_local_frames'].append(frame)
                    raise
            elif 0x11 <= can_id <= 0x18 and len(payload) == 8 and payload[0] & 15 == can_id - 0x10:
                statuses[can_id - 0x10] = payload[0] >> 4

    node, process = None, None
    initialized = False
    try:
        report['before'] = snapshot(); drain()
        if statuses != {i: 0 for i in range(1, 9)}: raise ValueError('All eight motors must report disabled before startup')
        if args.step_and_disable or args.target_offset_rad is not None:
            report['original_measurement_motor_rad'] = check_baseline(
                json.loads(args.baseline_measurement.read_text()), report['before'][-1]['qpos_rad'][7], offset)
        rclpy.init(); initialized = True
        node = rclpy.create_node('left_gripper_calibration_step')
        def receive(message):
            if message.name == ['openarm_left_gripper_motor_joint'] and len(message.position) == 1:
                samples.append((time.monotonic(), float(message.position[0])))
        node.create_subscription(JointState, '/openarm_left/gripper_motor_state', receive, qos_profile_sensor_data)
        step = node.create_client(SetBool, '/openarm_left/gripper/step')
        stop = node.create_client(Trigger, '/openarm_left/gripper/stop')
        with (run / 'node.log').open('x') as log:
            command = ['ros2', 'run', 'openarm_left_commission', 'gripper_commission',
                       '--ros-args', '-p', 'allow_motor_enable:=' + str(args.step_and_disable).lower()]
            if args.target_offset_rad is not None:
                command[2:4] = ['openarm_gripper_measurement', 'gripper_measurement']
                command += ['-p', f'target_offset_rad:={offset}', '-p',
                            f'calibration_anchor_rad:={report["original_measurement_motor_rad"]}']
            process = subprocess.Popen(command,
                                       stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            def watch():
                rclpy.spin_once(node, timeout_sec=.02); drain()
                if process.poll() is not None: raise RuntimeError('Gripper node exited; see node.log')
                if any(statuses.get(i) != 0 for i in range(1, 8)): raise ValueError('An arm motor became enabled or faulted')
                if samples and (time.monotonic() - samples[-1][0] > .25 or not math.isfinite(samples[-1][1])):
                    raise ValueError('Stale or invalid gripper feedback')
            def until(condition, seconds):
                deadline = time.monotonic() + seconds
                while not condition() and time.monotonic() < deadline: watch()
                if not condition(): raise TimeoutError('Gripper service/feedback timeout')
            def wait(seconds):
                deadline = time.monotonic() + seconds
                while time.monotonic() < deadline: watch()
            def call(client, request):
                future = client.call_async(request); until(future.done, 2)
                return future.result()
            until(lambda: len(samples) >= 15 and step.service_is_ready() and stop.service_is_ready(), 6)
            reference = samples[-1][1]
            report['reference_rad'] = reference
            if args.step_and_disable:
                wait(2)
                if statuses.get(8) != 1: raise ValueError('Motor 8 was not enabled')
                request = SetBool.Request(); request.data = True
                if not call(step, request).success: raise ValueError('Bounded step rejected')
                wait(5.5)
                report['measured_directional_change_rad'] = max(math.copysign(1., offset) * (q - reference) for _, q in samples)
                if report['measured_directional_change_rad'] < .02: raise ValueError('Insufficient measured gripper motion')
            else:
                request = SetBool.Request(); request.data = True
                if call(step, request).success or statuses.get(8) != 0:
                    raise ValueError('Read-only mode failed to reject actuation')
                wait(.3)
            if not call(stop, Trigger.Request()).success: raise ValueError('Stop request failed')
            until(lambda: statuses.get(8) == 0, 2)
            report['stop_confirmed_raw_disabled'] = True
    except Exception as error:
        report['error'] = repr(error)
    finally:
        if process is not None and process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try: process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM); process.wait(timeout=3)
                report['error'] = report['error'] or 'Node did not exit on SIGINT'
        if node is not None: node.destroy_node()
        if initialized and rclpy.ok(): rclpy.shutdown()
        try:
            report['after'] = snapshot(); drain()
            report['all_disabled_after'] = statuses == {i: 0 for i in range(1, 9)}
            report['settled_gripper_rad'] = report['after'][-1]['qpos_rad'][7]
            report['arm_drift_rad'] = max(abs(a - b) for a, b in zip(
                report['before'][-1]['qpos_rad'][:7], report['after'][-1]['qpos_rad'][:7]))
            if report['arm_drift_rad'] > .01: raise ValueError('Arm moved while only gripper was being controlled')
        except Exception as error: report['error'] = report['error'] or repr(error)
        channel.close()
    report['passed'] = (report['error'] is None and report.get('all_disabled_after') is True
                        and report.get('stop_confirmed_raw_disabled') is True and not report['unexpected_local_frames'])
    (run / 'can_frames.json').write_text(json.dumps(frames, indent=2))
    (run / 'summary.json').write_text(json.dumps(report, indent=2))
    print(json.dumps({'passed': report['passed'], 'motion_enabled': args.step_and_disable,
                      'summary': str(run / 'summary.json'), 'error': report['error'],
                      'all_disabled_after': report.get('all_disabled_after'),
                      'settled_gripper_rad': report.get('settled_gripper_rad')}))
    return 0 if report['passed'] else 1


if __name__ == '__main__': raise SystemExit(main())
