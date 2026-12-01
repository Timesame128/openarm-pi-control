"""Bounded real CAN/ROS2 feedback check. Never enables or commands a motor."""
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
import threading
import time
import uuid


ROOT = Path('/home/timesame/openarm_reproduce_20261017')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--interface', choices=['can1'], default='can1')
    parser.add_argument('--with-cameras', action='store_true', help='Also verify 30 real dual-view observations')
    parser.add_argument('--camera-profiles', type=Path, required=True)
    args = parser.parse_args()
    run = Path(__file__).resolve().parent / 'captures' / (
        time.strftime('%Y%m%dT%H%M%SZ', time.gmtime()) + '_' + uuid.uuid4().hex[:8])
    run.mkdir(parents=True, exist_ok=False)
    report = {'passed': False, 'interface': args.interface,
              'arm_side': 'left', 'motor_commands_enabled': False,
              'gripper_unit': 'raw_motor_radians_not_model_finger_angle_or_width',
              'run_dir': str(run), 'checks': {}, 'error': None}
    report['camera_profiles_file'] = str(args.camera_profiles.resolve())
    frames = []
    stop = threading.Event()
    monitor_errors = []
    channel = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    channel.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
    channel.bind((args.interface,))
    channel.settimeout(0.1)

    def capture():
        try:
            while not stop.is_set():
                try:
                    frame, _, flags, _ = channel.recvmsg(72)
                except socket.timeout:
                    continue
                can_id, length = struct.unpack_from('=IB', frame)
                frames.append({'host_ns': time.time_ns(), 'can_id': can_id,
                               'local_origin': bool(flags & socket.MSG_DONTROUTE),
                               'data_hex': frame[8:8 + length].hex()})
        except Exception as error:
            monitor_errors.append(repr(error))

    worker = threading.Thread(target=capture, daemon=True)
    worker.start()
    before = subprocess.run(['ip', '-j', '-details', '-statistics', 'link', 'show',
                             args.interface], capture_output=True, text=True, check=True)
    (run / 'can_before.json').write_text(before.stdout)
    bridge = None
    node = None
    ros_initialized = False
    native = []
    messages = {'joint': [], 'full': []}
    cameras = {}
    observations = []
    try:
        clean_env = os.environ.copy()
        for name in ('PYTHONPATH', 'PYTHONHOME', 'VIRTUAL_ENV'):
            clean_env.pop(name, None)
        result = subprocess.run(
            [str(ROOT / '.venv/bin/python'), str(ROOT / 'read_feedback.py'),
             '--interface', args.interface, '--count', '10'],
            env=clean_env, capture_output=True, text=True, timeout=10)
        (run / 'native_stdout.jsonl').write_text(result.stdout)
        (run / 'native_stderr.log').write_text(result.stderr)
        native = [json.loads(line) for line in result.stdout.splitlines()
                  if line.startswith('{')]
        assert result.returncode == 0, result.stderr
        assert len(native) == 10, f'Expected 10 fresh snapshots, got {len(native)}'
        for state in native:
            assert state['joint_order'] == [f'motor_{i}' for i in range(1, 9)]
            for key in ('qpos_rad', 'qvel_rad_s', 'qtorque_nm'):
                assert len(state[key]) == 8 and all(math.isfinite(x) for x in state[key])
        report['checks']['ten_native_eight_motor_snapshots'] = True

        import rclpy
        from sensor_msgs.msg import CompressedImage, JointState
        from std_msgs.msg import String
        rclpy.init()
        ros_initialized = True
        node = rclpy.create_node('verify_real_left_readonly')

        def joint_callback(message):
            messages['joint'].append({
                'stamp_ns': message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec,
                'frame_id': message.header.frame_id, 'name': list(message.name),
                'position': list(message.position), 'velocity': list(message.velocity),
                'effort': list(message.effort)})

        def full_callback(message):
            state = json.loads(message.data)
            state['subscriber_age_ms'] = (time.time_ns() - state['timestamp_ns']) / 1e6
            messages['full'].append(state)

        node.create_subscription(JointState, '/openarm/raw_joint_states', joint_callback, 10)
        node.create_subscription(String, '/openarm_left/raw_motor_feedback', full_callback, 10)
        if args.with_cameras:
            import cv2
            sys.path.insert(0, str(ROOT / 'ros2_multicam_20261019'))
            from camera_io import RGBStream, load_profiles
            for view, config in load_profiles(args.camera_profiles).items():
                cameras[view] = RGBStream(view, config, run)
            image_publishers = {
                view: node.create_publisher(
                    CompressedImage, f'/openarm_left_readonly/cameras/{view}/image/compressed', 1)
                for view in cameras}
            observation_publisher = node.create_publisher(String, '/openarm_left_readonly/observations', 1)
            previous = {view: 0 for view in cameras}
            last_pair_time = 0

            def pair_observation():
                nonlocal last_pair_time, previous
                now = time.time_ns()
                frames = {view: camera.read() for view, camera in cameras.items()}
                if not messages['full'] or any(frame is None for frame in frames.values()):
                    return
                state = messages['full'][-1]
                stamps = [state['timestamp_ns']] + [frame[0] for frame in frames.values()]
                if (now - last_pair_time < 200_000_000 or
                        not all(frame[0] > previous[view] for view, frame in frames.items()) or
                        any(not 0 <= now - stamp <= 150_000_000 for stamp in stamps) or
                        max(stamps) - min(stamps) > 150_000_000):
                    return
                observation = {
                    'schema': 'openarm_left_real_readonly_v1', 'arm_side': 'left',
                    'hardware_control': False, 'state_source': 'real_can1_motor_feedback',
                    'state_unit': 'raw_motor_rad', 'joint_order': state['joint_order'],
                    'state': state['qpos_rad'], 'state_timestamp_ns': state['timestamp_ns'],
                    'gripper_unit': report['gripper_unit'],
                    'camera_timestamp_meaning': 'host_read_completion_not_hardware_exposure_sync',
                    'host_time_spread_ms': (max(stamps) - min(stamps)) / 1e6,
                    'images': {}}
                for view, (stamp, rgb, original_shape) in frames.items():
                    assert rgb.shape == (224, 224, 3) and str(rgb.dtype) == 'uint8'
                    okay, jpeg = cv2.imencode('.jpg', cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
                    assert okay, f'JPEG encoding failed: {view}'
                    relative = f'{len(observations):04d}_{view}.jpg'
                    (run / relative).write_bytes(jpeg.tobytes())
                    observation['images'][view] = {
                        'timestamp_ns': stamp, 'jpeg_file': relative,
                        'shape': list(rgb.shape), 'original_shape': original_shape}
                    message = CompressedImage()
                    message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
                    message.header.frame_id = f'{view}_camera'
                    message.format = 'jpeg'
                    message.data = jpeg.tobytes()
                    image_publishers[view].publish(message)
                observations.append(observation)
                observation_publisher.publish(String(data=json.dumps(observation)))
                previous = {view: frame[0] for view, frame in frames.items()}
                last_pair_time = now

        with (run / 'bridge.log').open('w') as bridge_log:
            bridge = subprocess.Popen(
                ['/usr/bin/python3', str(ROOT / 'left_wrist_observation/feedback_bridge.py')],
                stdout=bridge_log, stderr=subprocess.STDOUT, start_new_session=True)
            deadline = time.monotonic() + (12 if args.with_cameras else 8)
            while time.monotonic() < deadline:
                assert bridge.poll() is None, 'Read-only ROS2 bridge exited early'
                rclpy.spin_once(node, timeout_sec=0.1)
                if args.with_cameras:
                    pair_observation()
                if (len(messages['joint']) >= 20 and len(messages['full']) >= 20 and
                        (not args.with_cameras or len(observations) >= 30)):
                    break
            assert min(map(len, messages.values())) >= 20, 'Missing ROS2 feedback samples'
            for state in messages['joint']:
                assert state['name'] == [f'motor_{i}' for i in range(1, 9)]
                assert state['frame_id'] == 'left_arm'
                for key in ('position', 'velocity', 'effort'):
                    assert len(state[key]) == 8 and all(math.isfinite(x) for x in state[key])
            for state in messages['full']:
                assert state['arm_side'] == 'left'
                assert state['gripper_unit'] == 'motor_radians_not_jaw_width'
                assert 0 <= state['subscriber_age_ms'] < 500, state['subscriber_age_ms']
            stamps = [s['timestamp_ns'] for s in messages['full']]
            assert all(b > a for a, b in zip(stamps, stamps[1:])), 'Non-increasing source stamps'
            report['checks']['twenty_ros2_eight_motor_samples'] = True
            report['checks']['source_timestamps_fresh_and_increasing'] = True
    except Exception as error:
        report['error'] = repr(error)
    finally:
        if bridge is not None and bridge.poll() is None:
            os.killpg(bridge.pid, signal.SIGTERM)
            try:
                bridge.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(bridge.pid, signal.SIGKILL)
                bridge.wait(timeout=2)
                report['error'] = report['error'] or 'Bridge did not stop cleanly'
        if node is not None:
            node.destroy_node()
        if ros_initialized:
            rclpy.shutdown()
        for camera in cameras.values():
            try:
                camera.close()
            except Exception as error:
                report['error'] = report['error'] or repr(error)
        time.sleep(0.1)
        stop.set()
        worker.join(timeout=1)
        channel.close()

    (run / 'can_frames.jsonl').write_text(''.join(json.dumps(f) + '\n' for f in frames))
    (run / 'ros2_samples.json').write_text(json.dumps(messages, indent=2))
    (run / 'observations.jsonl').write_text(''.join(json.dumps(o) + '\n' for o in observations))
    if args.with_cameras:
        report['cameras'] = {view: camera.summary() for view, camera in cameras.items()}
        report['paired_observations'] = len(observations)
        report['max_observation_host_time_spread_ms'] = max(
            (o['host_time_spread_ms'] for o in observations), default=None)
        report['checks']['thirty_real_dual_view_eight_motor_observations'] = len(observations) >= 30
        report['checks']['both_cameras_closed_normally'] = (
            len(cameras) == 2 and all(camera.error is None and not camera.worker.is_alive()
                                      for camera in cameras.values()))
    after = subprocess.run(['ip', '-j', '-details', '-statistics', 'link', 'show',
                            args.interface], capture_output=True, text=True, check=True)
    (run / 'can_after.json').write_text(after.stdout)
    allowed = {bytes([i, 0, 0xCC, 0, 0, 0, 0, 0]).hex() for i in range(1, 9)}
    local = [f for f in frames if f['local_origin']]
    unexpected = [f for f in local if f['can_id'] != 0x7FF or f['data_hex'] not in allowed]
    counts = {i: 0 for i in range(1, 9)}
    statuses = {i: set() for i in range(1, 9)}
    for frame in frames:
        motor_id = frame['can_id'] - 0x10
        data = bytes.fromhex(frame['data_hex'])
        if not frame['local_origin'] and motor_id in counts and len(data) == 8:
            if data[0] & 0x0F == motor_id:
                counts[motor_id] += 1
                statuses[motor_id].add(data[0] >> 4)
    report['checks']['eight_raw_response_ids_received'] = all(counts.values())
    report['checks']['all_local_frames_are_state_queries'] = bool(local) and not unexpected
    report['checks']['all_motors_report_disabled'] = all(s == {0} for s in statuses.values())
    report['checks']['passive_monitor_healthy'] = not monitor_errors and not worker.is_alive()
    report['checks']['bridge_ended_normally'] = bridge is not None and bridge.returncode == 0
    before_state, after_state = json.loads(before.stdout)[0], json.loads(after.stdout)[0]
    report['checks']['can_still_error_active'] = after_state['linkinfo']['info_data']['state'] == 'ERROR-ACTIVE'
    report['checks']['no_new_can_packet_errors'] = all(
        after_state['stats64'][direction]['errors'] == before_state['stats64'][direction]['errors']
        for direction in ('rx', 'tx'))
    report.update(native_samples=len(native), ros2_samples={k: len(v) for k, v in messages.items()},
                  state_query_count=len(local), unexpected_local_frames=unexpected,
                  raw_reply_counts=counts, raw_status_codes={k: sorted(v) for k, v in statuses.items()},
                  monitor_errors=monitor_errors,
                  latest_raw_feedback=native[-1] if native else None)
    if messages['full']:
        report['max_ros2_source_age_ms'] = max(s['subscriber_age_ms'] for s in messages['full'])
    report['passed'] = report['error'] is None and all(report['checks'].values())
    (run / 'summary.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2))
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
