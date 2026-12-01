"""Audited ROS2 motor-8-only endpoint positioning. Default rejects motion."""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import socket
import struct
import subprocess
import sys
import time
import uuid
import hashlib

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty
from std_srvs.srv import SetBool, Trigger

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT / 'pi_left_calibration_20261019'))
from gripper_step import classify_local


def netstats():
    p = Path('/sys/class/net/can1/statistics')
    return {k: int((p / k).read_text()) for k in ('rx_errors', 'tx_errors', 'rx_dropped', 'tx_dropped')}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--endpoint', choices=['closed', 'open'], default='closed')
    parser.add_argument('--execute', action='store_true')
    args = parser.parse_args()
    target = 0.0 if args.endpoint == 'closed' else 0.7854
    run = HERE / 'endpoint_runs' / (time.strftime('%Y%m%dT%H%M%SZ', time.gmtime()) + '_' + uuid.uuid4().hex[:8])
    run.mkdir(parents=True, exist_ok=False)
    manifest = {}
    for p in [Path(__file__), HERE/'src/openarm_gripper_fullstroke/src/gripper_node.cpp',
              HERE/'src/openarm_gripper_fullstroke/src/stroke_guard.hpp',
              HERE/'install/openarm_gripper_fullstroke/lib/openarm_gripper_fullstroke/gripper_fullstroke']:
        manifest[str(p.relative_to(HERE))] = hashlib.sha256(p.read_bytes()).hexdigest()
    with (run/'source_binary_manifest.json').open('x') as f: json.dump(manifest,f,indent=2)
    result = dict(passed=False, endpoint=args.endpoint, target_rad=target, motion_enabled=args.execute,
                  motor_ids_permitted_for_motion=[8], motor_zero_writes=0, mode_writes=0,
                  model_actions_executed=0, error=None, unexpected_local_frames=[])
    frames, states, samples, arm_reference = [], {}, [], None
    clean = os.environ.copy()
    for k in ('PYTHONPATH', 'PYTHONHOME', 'VIRTUAL_ENV'): clean.pop(k, None)

    def snapshot():
        p = subprocess.run([str(ROOT / '.venv/bin/python'), str(ROOT / 'read_feedback.py'),
                            '--interface', 'can1', '--count', '3'], capture_output=True, text=True,
                           env=clean, timeout=5)
        if p.returncode: raise RuntimeError(p.stderr)
        data = [json.loads(line) for line in p.stdout.splitlines() if line.startswith('{')]
        if len(data) != 3: raise ValueError('Three fresh all-motor snapshots required')
        return data

    channel = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    channel.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
    channel.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_RECV_OWN_MSGS, 1)
    channel.bind(('can1',))
    channel.setblocking(False)

    def drain():
        while True:
            try: raw, _, flags, _ = channel.recvmsg(72)
            except BlockingIOError: return
            ident, length = struct.unpack_from('=IB', raw)
            data = raw[8:8 + length]
            local = bool(flags & socket.MSG_DONTROUTE)
            f = dict(stamp_ns=time.time_ns(), can_id=ident, data_hex=data.hex(), local_origin=local)
            frames.append(f)
            if local:
                try: f['kind'] = classify_local(ident, data, args.execute)
                except ValueError:
                    result['unexpected_local_frames'].append(f)
                    raise
            elif ident & socket.CAN_ERR_FLAG:
                raise RuntimeError('CAN error frame')
            elif 0x11 <= ident <= 0x18 and len(data) == 8 and data[0] & 15 == ident - 0x10:
                motor = ident - 0x10
                q = ((data[1] << 8 | data[2]) / 65535) * 25 - 12.5
                status = data[0] >> 4
                states[motor] = (time.monotonic(), status, q)
                if arm_reference is not None and motor < 8:
                    if status != 0 or abs(q - arm_reference[motor - 1]) > .01:
                        raise ValueError(f'Arm motor {motor} enabled/faulted or drifted >0.01 rad')

    node, process, initialized = None, None, False
    try:
        result['bus_before'] = netstats()
        result['before'] = snapshot()
        drain()
        if {k: v[1] for k, v in states.items()} != {i: 0 for i in range(1, 9)}:
            raise ValueError('All eight motors must be disabled before startup')
        arm_reference = result['before'][-1]['qpos_rad'][:7]
        if max(abs(states[i][2] - arm_reference[i - 1]) for i in range(1, 8)) > .001:
            raise ValueError('Independent CAN angle decoder disagrees with official SDK')
        start = result['before'][-1]['qpos_rad'][7]
        if not math.isfinite(start) or not -.01 <= start <= .7954:
            raise ValueError('Start outside the official usable gripper interval')
        rclpy.init(); initialized = True
        node = rclpy.create_node('gripper_endpoint_auditor')
        heartbeat = node.create_publisher(Empty, '/openarm_left/gripper/heartbeat', 1)
        def receive(msg):
            if msg.name == ['openarm_left_gripper_motor_joint'] and len(msg.position) == 1:
                samples.append(dict(received_monotonic=time.monotonic(), motor_rad=float(msg.position[0]),
                                    velocity_rad_s=float(msg.velocity[0]), torque_nm=float(msg.effort[0])))
        node.create_subscription(JointState, '/openarm_left/gripper_motor_state', receive, qos_profile_sensor_data)
        step = node.create_client(SetBool, '/openarm_left/gripper/step')
        stop = node.create_client(Trigger, '/openarm_left/gripper/stop')
        with (run / 'node.log').open('x') as log:
            process = subprocess.Popen(['ros2', 'run', 'openarm_gripper_fullstroke', 'gripper_fullstroke',
                '--ros-args', '-p', 'allow_motor_enable:=' + str(args.execute).lower(),
                '-p', f'target_rad:={target}'], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            next_arm_query = 0
            def watch():
                nonlocal next_arm_query
                now = time.monotonic()
                if now >= next_arm_query:
                    for i in range(1, 8):
                        data = bytes([i, 0, 0xcc, 0, 0, 0, 0, 0])
                        channel.send(struct.pack('=IB3x8s', 0x7ff, 8, data))
                    next_arm_query = now + .2
                rclpy.spin_once(node, timeout_sec=.01)
                drain()
                if process.poll() is not None: raise RuntimeError('Gripper node exited')
                if any(i not in states or now - states[i][0] > .45 for i in range(1, 8)):
                    raise ValueError('Fresh disabled arm feedback missing')
                if samples and (now - samples[-1]['received_monotonic'] > .2 or
                                not math.isfinite(samples[-1]['motor_rad'])):
                    raise ValueError('Gripper feedback stale or invalid')
                # Heartbeat is sent only after the independent audit passes.
                heartbeat.publish(Empty())

            def until(condition, seconds):
                deadline = time.monotonic() + seconds
                while not condition() and time.monotonic() < deadline: watch()
                if not condition(): raise TimeoutError('ROS endpoint positioning timed out')
            def call(client, request):
                future = client.call_async(request); until(future.done, 2)
                return future.result()
            until(lambda: len(samples) >= 15 and step.service_is_ready() and stop.service_is_ready(), 6)
            until(lambda: heartbeat.get_subscription_count() > 0, 2)
            for _ in range(12): watch()
            request = SetBool.Request(); request.data = True
            answer = call(step, request)
            if args.execute:
                if not answer.success: raise ValueError('Endpoint command rejected')
                until(lambda: states.get(8, (0, 0, 0))[1] == 1, 2)
                # Require one second of consecutive settled, fresh physical feedback.
                settled_at, contact_at = None, None
                deadline = time.monotonic() + abs(target - start) / .025 + 7
                while time.monotonic() < deadline:
                    watch()
                    if states.get(8, (0, 0, 0))[1] != 1:
                        raise ValueError('Motor 8 stopped before endpoint settled; see node.log')
                    if abs(samples[-1]['motor_rad'] - target) < .008 and abs(samples[-1]['velocity_rad_s']) < .05:
                        if settled_at is None: settled_at = time.monotonic()
                        if time.monotonic() - settled_at >= 1:
                            result['endpoint_stop_reason'] = 'official_model_endpoint_settled'
                            break
                    else: settled_at = None
                    # A gently loaded stationary finger can indicate contact or
                    # a physical stop before the nominal model limit. Stop and
                    # require the operator's aperture reading; never re-zero or
                    # label this candidate as a verified endpoint automatically.
                    window = [s for s in samples if samples[-1]['received_monotonic'] - s['received_monotonic'] <= .65]
                    stationary = (len(window) >= 20 and
                                  window[-1]['received_monotonic'] - window[0]['received_monotonic'] >= .6 and
                                  max(s['motor_rad'] for s in window) - min(s['motor_rad'] for s in window) < .001)
                    if stationary and abs(samples[-1]['torque_nm']) > .18:
                        if contact_at is None: contact_at = time.monotonic()
                        if time.monotonic() - contact_at >= .15:
                            result['endpoint_stop_reason'] = 'gentle_contact_or_stall_candidate_needs_operator_check'
                            break
                    else: contact_at = None
                else: raise TimeoutError('Endpoint did not settle within the guarded duration')
                result['endpoint_reached_enabled_rad'] = samples[-1]['motor_rad']
            elif answer.success or states[8][1] != 0:
                raise ValueError('Read-only mode failed to reject actuation')
            if not call(stop, Trigger.Request()).success: raise ValueError('Stop request failed')
            until(lambda: states[8][1] == 0, 2)
            result['stop_confirmed_raw_disabled'] = True
    except Exception as e:
        result['error'] = repr(e)
    finally:
        if process is not None and process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try: process.wait(timeout=4)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM)
                process.wait(timeout=3)
                result['error'] = result['error'] or 'Node did not stop on SIGINT'
        if node is not None: node.destroy_node()
        if initialized and rclpy.ok(): rclpy.shutdown()
        try:
            result['after'] = snapshot(); drain()
            result['all_disabled_after'] = {k: v[1] for k, v in states.items()} == {i: 0 for i in range(1, 9)}
            result['settled_gripper_rad'] = result['after'][-1]['qpos_rad'][7]
            result['arm_drift_rad'] = max(abs(a-b) for a,b in zip(arm_reference, result['after'][-1]['qpos_rad'][:7]))
            if args.execute and abs(result['settled_gripper_rad'] - result['endpoint_reached_enabled_rad']) > .012:
                raise ValueError('Gripper moved >0.012 rad from endpoint after disable; remeasure at actual angle')
            if result['arm_drift_rad'] > .01: raise ValueError('Arm drift >0.01 rad')
            result['bus_after'] = netstats()
            result['no_new_bus_errors_or_drops'] = result['bus_before'] == result['bus_after']
            if not result['no_new_bus_errors_or_drops']: raise ValueError('New CAN errors/drops')
        except Exception as e: result['error'] = result['error'] or repr(e)
        channel.close()
        result['passed'] = (result['error'] is None and result.get('all_disabled_after') is True and
                            result.get('stop_confirmed_raw_disabled') is True and not result['unexpected_local_frames'])
        for name, data in [('summary.json', result), ('can_frames.json', frames), ('samples.json', samples)]:
            with (run / name).open('x') as f: json.dump(data, f, indent=2)
    print(json.dumps({k: result.get(k) for k in ('passed','endpoint','motion_enabled','error','all_disabled_after','settled_gripper_rad')}
                     | {'run_dir': str(run)}), flush=True)
    return 0 if result['passed'] else 1


if __name__ == '__main__': raise SystemExit(main())
