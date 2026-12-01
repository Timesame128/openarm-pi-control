"""Bounded real-camera -> local test HTTP service -> unified real ROS2 execution."""
import argparse
import base64
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request
import uuid

import cv2
import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration, Time
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents
from rclpy.action import ActionClient, get_action_names_and_types
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, JointState
from std_msgs.msg import Empty, String
from trajectory_msgs.msg import JointTrajectoryPoint

from can_audit import CANAudit
from contract import GROUPS, JOINTS, NS, PERIOD, SCHEMA, VIEWS, validate_chunk, validate_observation

ROOT = Path(__file__).resolve().parent
REPRO = ROOT.parent
sys.path.insert(0, str(REPRO / 'ros2_multicam_20261019'))
from camera_io import RGBStream, load_profiles


class Supervisor:
    def __init__(self, run, execute):
        self.run, self.execute = run, execute
        self.node = rclpy.create_node('real_flow_supervisor', namespace=NS)
        self.lock = threading.Lock()
        self.q, self.q_stamp, self.anchor = None, 0, None
        self.latest_obs = None
        self.records, self.observations, self.goals, self.graph_checks = [], [], [], []
        self.callbacks_error = None
        self.sequence, self.last_observation = 0, 0
        self.previous = {v: 0 for v in VIEWS}
        self.heartbeat_on = True
        self.cameras, self.handles = {}, []
        self.feedback_log = (run / 'feedback.jsonl').open('x', buffering=1)
        self.events = (run / 'events.jsonl').open('x', buffering=1)
        self.heartbeat = self.node.create_publisher(Empty, f'{NS}/control/heartbeat', 1)
        self.node.create_timer(0.1, lambda: self.heartbeat.publish(Empty()) if self.heartbeat_on else None)
        self.node.create_subscription(JointState, f'{NS}/joint_states', self.on_state, qos_profile_sensor_data)
        self.observation_pub = self.node.create_publisher(String, f'{NS}/observations', 1)
        self.node.create_subscription(String, f'{NS}/observations', self.on_observation, 1)
        self.image_pubs = {v: self.node.create_publisher(CompressedImage, f'{NS}/cameras/{v}/image/compressed', 1) for v in VIEWS}
        self.clients = ({c: ActionClient(self.node, FollowJointTrajectory, f'{NS}/{c}/follow_joint_trajectory')
                         for c in GROUPS} if execute else {})
        self.hardware_client = self.node.create_client(ListHardwareComponents, f'{NS}/controller_manager/list_hardware_components')
        self.controllers_client = self.node.create_client(ListControllers, f'{NS}/controller_manager/list_controllers')
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.worker = threading.Thread(target=self.executor.spin, daemon=True)
        self.worker.start()

    def event(self, name, **details):
        self.events.write(json.dumps({'event': name, 'timestamp_ns': time.time_ns(), **details}) + '\n')

    def on_state(self, msg):
        try:
            if len(msg.name) != 8 or set(msg.name) != set(JOINTS) or len(msg.position) != 8:
                raise ValueError('Wrong real feedback joint names/dimensions')
            mapping = dict(zip(msg.name, msg.position))
            q = np.array([mapping[j] for j in JOINTS])
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            if not np.isfinite(q).all() or not 0 <= time.time_ns() - stamp < 250_000_000:
                raise ValueError('Invalid or stale real feedback')
            record = {'timestamp_ns': stamp, 'state': q.tolist()}
            with self.lock:
                self.q, self.q_stamp = q, stamp
                self.records.append(record)
            self.feedback_log.write(json.dumps(record) + '\n')
        except Exception as error: self.callbacks_error = repr(error)

    def on_observation(self, msg):
        try:
            obs = json.loads(msg.data)
            validate_observation(obs)
            if obs['session'] != self.run.name or not np.array_equal(obs['anchor'], self.anchor):
                raise ValueError('Foreign session/anchor on real observation topic')
            with self.lock: self.latest_obs = obs
        except Exception as error: self.callbacks_error = repr(error)

    def state(self):
        with self.lock: return (None if self.q is None else self.q.copy()), self.q_stamp

    def tick(self):
        if self.callbacks_error: raise RuntimeError(self.callbacks_error)
        q, stamp = self.state()
        if q is not None and time.time_ns() - stamp > 250_000_000:
            raise RuntimeError('Real feedback stalled')
        if not self.cameras or self.anchor is None or time.monotonic() - self.last_observation < 0.2:
            return
        frames = {v: self.cameras[v].read() for v in VIEWS}
        now = time.time_ns()
        if q is None or any(f is None or f[0] <= self.previous[v] for v, f in frames.items()): return
        stamps = [stamp] + [f[0] for f in frames.values()]
        if any(not 0 <= now - s <= 150_000_000 for s in stamps) or max(stamps) - min(stamps) > 150_000_000: return
        self.sequence += 1
        obs = {'schema': SCHEMA, 'arm_side': 'left', 'hardware_control': True,
               'session': self.run.name, 'sequence': self.sequence, 'request_id': f'{self.run.name}:{self.sequence}',
               'state_source': 'real_can1_ros2', 'state_unit': 'raw_motor_rad', 'gripper_unit': 'raw_motor_rad',
               'joint_order': JOINTS, 'state': q.tolist(), 'anchor': self.anchor.tolist(),
               'state_timestamp_ns': stamp, 'view_order': list(VIEWS), 'images': {},
               'prompt': 'Validate a small left wrist and gripper excursion, return, and stop'}
        for v, (image_stamp, rgb, original_shape) in frames.items():
            okay, jpeg = cv2.imencode('.jpg', cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
            if not okay: raise RuntimeError('JPEG encoding failed')
            data = jpeg.tobytes()
            obs['images'][v] = {'view': v, 'source': 'real', 'device': self.cameras[v].config['device'],
                                'timestamp_ns': image_stamp, 'encoding': 'jpeg_224x224',
                                'jpeg_base64': base64.b64encode(data).decode(), 'original_shape': original_shape}
            msg = CompressedImage()
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(image_stamp, 10**9)
            msg.header.frame_id, msg.format, msg.data = f'{v}_camera', 'jpeg', data
            self.image_pubs[v].publish(msg)
            if self.sequence == 1: (self.run / f'{v}_input.jpg').write_bytes(data)
        self.observation_pub.publish(String(data=json.dumps(obs)))
        self.observations.append({'sequence': self.sequence, 'state': obs['state'],
                                  'host_time_spread_ms': (max(stamps) - min(stamps)) / 1e6})
        self.previous = {v: frames[v][0] for v in VIEWS}
        self.last_observation = time.monotonic()

    def wait(self, predicate, timeout, driver=None):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.tick()
            if driver is not None and driver.poll() is not None: raise RuntimeError('Unified driver exited early')
            if predicate(): return
            time.sleep(0.01)
        raise RuntimeError('Timed out waiting for ROS2 feedback, service or action')

    def future(self, future, timeout=4, driver=None):
        self.wait(future.done, timeout, driver)
        return future.result()

    def guard(self, driver):
        self.wait(lambda: self.hardware_client.service_is_ready() and self.controllers_client.service_is_ready(), 10, driver)
        hardware = self.future(self.hardware_client.call_async(ListHardwareComponents.Request()), driver=driver).component
        controllers = self.future(self.controllers_client.call_async(ListControllers.Request()), driver=driver).controller
        if (len(hardware) != 1 or hardware[0].name != 'openarm_left_real_hardware' or
                hardware[0].class_type != 'openarm_left_real/UnifiedLeft' or hardware[0].state.id != 3):
            raise RuntimeError('Wrong hardware plugin or hardware state')
        expected = {'joint_state_broadcaster', *GROUPS} if self.execute else {'joint_state_broadcaster'}
        self.wait(lambda: all(self.clients[c].server_is_ready() for c in GROUPS) if self.execute else True, 10, driver)
        # Spawners may still be activating. Keep querying without ever enabling a motor here.
        deadline = time.monotonic() + 5
        while ({c.name for c in controllers if c.state == 'active'} != expected and time.monotonic() < deadline):
            time.sleep(0.05)
            controllers = self.future(self.controllers_client.call_async(ListControllers.Request()), driver=driver).controller
        if {c.name for c in controllers} != expected or any(c.state != 'active' for c in controllers):
            raise RuntimeError('Unexpected real controllers')
        for controller in controllers:
            if controller.name in GROUPS and set(controller.claimed_interfaces) != {j + '/position' for j in GROUPS[controller.name]}:
                raise RuntimeError('Wrong claimed command interfaces')
        actions = {n for n, _ in get_action_names_and_types(self.node) if n.startswith(NS + '/')}
        expected_actions = {f'{NS}/{c}/follow_joint_trajectory' for c in GROUPS} if self.execute else set()
        if actions != expected_actions: raise RuntimeError(f'Unexpected real action servers: {actions}')
        self.graph_checks.append({'hardware': hardware[0].class_type, 'controllers': sorted(expected), 'actions': sorted(actions)})

    def observation(self, driver):
        self.wait(lambda: self.latest_obs is not None and time.time_ns() - self.latest_obs['state_timestamp_ns'] < 300_000_000, 5, driver)
        with self.lock: obs = self.latest_obs
        validate_observation(obs)
        return obs

    def send(self, rows, driver, kind):
        initial, _ = self.state()
        start_ns = self.node.get_clock().now().nanoseconds + 200_000_000
        self.handles = []
        try:
            for controller, names in GROUPS.items():
                indexes = [JOINTS.index(j) for j in names]
                goal = FollowJointTrajectory.Goal()
                goal.trajectory.joint_names = names
                goal.trajectory.header.stamp = Time(sec=start_ns // 10**9, nanosec=start_ns % 10**9)
                for index, row in enumerate(np.vstack([initial, rows])):
                    ns = 100_000_000 + index * int(PERIOD * 1e9)
                    point = JointTrajectoryPoint()
                    point.positions, point.velocities = [float(row[i]) for i in indexes], [0.] * len(names)
                    point.time_from_start = Duration(sec=ns // 10**9, nanosec=ns % 10**9)
                    goal.trajectory.points.append(point)
                handle = self.future(self.clients[controller].send_goal_async(goal), driver=driver)
                if not handle.accepted: raise RuntimeError(f'{controller} rejected goal')
                self.handles.append(handle)
                self.goals.append({'controller': controller, 'joint_names': names, 'start_ns': start_ns, 'kind': kind})
            futures = [h.get_result_async() for h in self.handles]
            for future in futures:
                result = self.future(future, len(rows) * PERIOD + 3, driver)
                if result.status != GoalStatus.STATUS_SUCCEEDED or result.result.error_code != 0:
                    raise RuntimeError(f'Action failed: {result.status}; {result.result.error_string}')
            self.handles = []
            self.event('action_pair_completed', kind=kind, start_ns=start_ns, end_feedback=self.state()[0].tolist())
        except Exception:
            for handle in self.handles: handle.cancel_goal_async()
            raise

    def close(self):
        for camera in self.cameras.values(): camera.close()
        self.executor.shutdown(timeout_sec=2)
        self.worker.join(timeout=2)
        self.node.destroy_node()
        self.feedback_log.close(); self.events.close()


def native_snapshot():
    env = os.environ.copy()
    for key in ('PYTHONPATH', 'PYTHONHOME', 'VIRTUAL_ENV'): env.pop(key, None)
    output = subprocess.check_output([str(REPRO / '.venv/bin/python'), str(REPRO / 'read_feedback.py'),
                                      '--interface', 'can1', '--count', '1'], env=env, text=True, timeout=3)
    return json.loads(output.splitlines()[-1])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute', action='store_true', help='Explicitly enable the supervised narrow real-motion test')
    args = parser.parse_args()
    run = ROOT / 'runs' / (time.strftime('%Y%m%dT%H%M%SZ', time.gmtime()) + '_' + uuid.uuid4().hex[:8])
    run.mkdir(parents=True, exist_ok=False)
    result = {'passed': False, 'arm_side': 'left', 'hardware_control': args.execute,
              'learned_policy': False, 'remote_autodl': False, 'run_dir': str(run), 'checks': {}}
    logs, processes = [], {}
    audit = CANAudit(run)
    supervisor = None
    before_can = subprocess.check_output(['ip', '-j', '-d', '-s', 'link', 'show', 'can1'], text=True)
    (run / 'can_before.json').write_text(before_can)
    rclpy.init()
    def start(name, command):
        log = (run / f'{name}.log').open('x'); logs.append(log)
        processes[name] = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                           env=dict(os.environ, ROS_LOG_DIR=str(run / 'ros_logs')), start_new_session=True)
        return processes[name]
    def rpc(url, obs):
        request = urllib.request.Request(url, data=json.dumps(obs).encode(), headers={'Content-Type': 'application/json'}, method='POST')
        with urllib.request.urlopen(request, timeout=0.5) as reply: return json.loads(reply.read(2_000_000))
    try:
        profiles = load_profiles()
        if subprocess.run(['fuser', *[p['device'] for p in profiles.values()]], capture_output=True).returncode == 0:
            raise RuntimeError('Close direct camera previews before running the real flow')
        result['before'] = native_snapshot()
        if not audit.all_status(0): raise RuntimeError('All eight raw motor states must be disabled before takeover')
        supervisor = Supervisor(run, args.execute)
        driver = start('driver', ['ros2', 'launch', 'openarm_left_real', 'unified.launch.py',
                                  'allow_motor_enable:=' + ('true' if args.execute else 'false')])
        start('service', [sys.executable, str(ROOT / 'test_service.py'), '--run-dir', str(run)])
        supervisor.wait(lambda: supervisor.state()[0] is not None, 15, driver)
        supervisor.guard(driver)
        supervisor.anchor = supervisor.state()[0]
        for view, config in profiles.items(): supervisor.cameras[view] = RGBStream(view, config, run)
        supervisor.wait(lambda: (run / 'service_address.json').exists() and supervisor.latest_obs is not None, 8, driver)
        url = json.loads((run / 'service_address.json').read_text())['url']
        # Finish the same two-second gain ramp used by the earlier commissioning entry.
        warm_until = time.monotonic() + 2
        supervisor.wait(lambda: time.monotonic() >= warm_until, 3, driver)
        responses, phase_feedback = [], []
        for phase in range(2):
            supervisor.guard(driver)
            obs = supervisor.observation(driver)
            chunk = rpc(url, obs)
            actions = validate_chunk(chunk, obs)
            if chunk['phase'] != phase: raise RuntimeError('Unexpected outward/return phase')
            (run / f'chunk_{phase}.json').write_text(json.dumps(chunk, indent=2))
            responses.append({'request_id': chunk['request_id'], 'validated_views': chunk['validated_views'], 'shape': list(actions.shape)})
            if args.execute: supervisor.send(actions, driver, f'chunk_{phase}')
            phase_feedback.append(supervisor.state()[0])
            print(f'CHUNK_{phase}_' + ('EXECUTED' if args.execute else 'VALIDATED_READONLY'), flush=True)
        if args.execute:
            returning_error = np.abs(phase_feedback[1] - supervisor.anchor)
            reversal = phase_feedback[0] - phase_feedback[1]
            result['phase_feedback_rad'] = [q.tolist() for q in phase_feedback]
            result['return_error_rad'] = returning_error.tolist()
            result['checks']['measured_return_toward_start'] = (returning_error[6] <= np.deg2rad(0.5) and
                returning_error[7] <= 0.04 and reversal[6] >= 0.003 and reversal[7] >= 0.015)
        last_complete = time.monotonic()
        outage_errors = 0
        while time.monotonic() - last_complete < 1.9:
            obs = supervisor.observation(driver)
            try: rpc(url, obs); raise RuntimeError('Expected the deliberate service outage')
            except urllib.error.HTTPError as error:
                if error.code != 503: raise
                outage_errors += 1
            until = time.monotonic() + 0.4
            supervisor.wait(lambda: time.monotonic() >= until, 0.8, driver)
        if args.execute:
            hold = supervisor.state()[0]
            supervisor.event('policy_timeout_hold', outage_errors=outage_errors)
            supervisor.send(np.asarray([hold]), driver, 'policy_timeout_hold')
        settle = time.monotonic() + 1
        supervisor.wait(lambda: time.monotonic() >= settle, 2, driver)
        first = len(supervisor.records)
        measure_until = time.monotonic() + 2
        supervisor.wait(lambda: time.monotonic() >= measure_until, 3, driver)
        hold_states = np.asarray([r['state'] for r in supervisor.records[first:]])
        result.update(responses=responses, outage_errors=outage_errors,
                      hold_samples=len(hold_states), hold_span_rad=np.ptp(hold_states, axis=0).tolist())
        result['checks']['policy_outage_hold'] = (outage_errors >= 2 and len(hold_states) >= 30 and
                                                  np.ptp(hold_states[:, 6]) <= 0.003 and np.ptp(hold_states[:, 7]) <= 0.015)
        print('POLICY_OUTAGE_HOLD_PASS', flush=True)
        if args.execute:
            supervisor.tick()
            if not audit.all_status(1, time.time_ns() - 200_000_000):
                raise RuntimeError('Motors must still be enabled immediately before heartbeat-loss test')
            marker = time.time_ns()
            supervisor.heartbeat_on = False
            deadline = time.monotonic() + 2.5
            # Deactivation may intentionally stop ROS2 state publication. The
            # independent raw CAN listener is authoritative for this final stop.
            while not audit.all_status(0, marker) and time.monotonic() < deadline:
                if driver.poll() is not None: raise RuntimeError('Driver exited during heartbeat-loss test')
                time.sleep(0.01)
            if not audit.all_status(0, marker): raise RuntimeError('Heartbeat loss did not disable all eight motors')
            result['heartbeat_stop_delay_ms'] = (time.time_ns() - marker) / 1e6
            result['checks']['independent_hardware_heartbeat_stopped_motors'] = 600 <= result['heartbeat_stop_delay_ms'] <= 1500
            print('HARDWARE_HEARTBEAT_STOP_PASS', flush=True)
        else:
            result['checks']['readonly_motors_remained_disabled'] = all(set(c) == {0} for c in audit.status_counts.values())
    except Exception as error:
        result['error'] = repr(error)
    finally:
        for name in ('driver', 'service'):
            process = processes.get(name)
            if process is not None and process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try: process.wait(timeout=7)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGTERM)
                    try: process.wait(timeout=3)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid, signal.SIGKILL); process.wait(timeout=2)
                        result['error'] = result.get('error', 'Process required forced termination')
        if supervisor is not None:
            try: supervisor.close()
            except Exception as error: result['error'] = result.get('error', repr(error))
        rclpy.shutdown()
        for log in logs: log.close()
        try:
            result['after'] = native_snapshot()
            result['checks']['all_eight_disabled_after'] = audit.all_status(0) and result['after']['motor_status_codes'] == [0] * 8
        except Exception as error: result['error'] = result.get('error', repr(error))
    result['exit_codes'] = {name: p.returncode for name, p in processes.items()}
    result['audit'] = audit.close(args.execute, None if supervisor is None else supervisor.anchor)
    result['checks'].update(
        all_processes_ended_normally=bool(processes) and all(code == 0 for code in result['exit_codes'].values()),
        no_unexpected_CAN_writes=not result['audit']['unexpected_frames'],
        CAN_auditor_healthy=not result['audit']['errors'] and result['audit']['worker_closed'],
        no_motor_faults=result['audit']['no_motor_faults'],
        CAN_targets_within_test_envelope=result['audit']['targets_within_test_envelope'])
    try:
        after_can = subprocess.check_output(['ip', '-j', '-d', '-s', 'link', 'show', 'can1'], text=True)
        (run / 'can_after.json').write_text(after_can)
        pre, post = json.loads(before_can)[0], json.loads(after_can)[0]
        result['checks']['CAN_link_and_packet_errors_healthy'] = (post['linkinfo']['info_data']['state'] == 'ERROR-ACTIVE' and
            all(post['stats64'][direction]['errors'] == pre['stats64'][direction]['errors'] for direction in ('rx', 'tx')))
        service = json.loads((run / 'service.stats.json').read_text())
        result['service'] = service
        result['checks']['two_images_and_eight_states_reached_service'] = (service['successes'] == 2 and
            service['validated_view_counts'] == {v: 2 for v in VIEWS} and service['state_dimensions'] == [8, 8] and
            service['action_dimensions'] == [8, 8] and service['invalid_requests'] == 0)
        if supervisor is not None:
            states = np.asarray([r['state'] for r in supervisor.records])
            span = np.ptp(states, axis=0)
            cameras = {v: camera.summary() for v, camera in supervisor.cameras.items()}
            result.update(observations=len(supervisor.observations), observed_span_rad=span.tolist(),
                          cameras=cameras, graph_checks=supervisor.graph_checks, goals=supervisor.goals,
                          max_observation_host_time_spread_ms=max(o['host_time_spread_ms'] for o in supervisor.observations))
            result['checks']['two_real_cameras_and_fresh_ROS2_observations'] = (
                set(cameras) == set(VIEWS) and all(c['error'] is None and c['frames'] >= 30 for c in cameras.values()) and
                result['observations'] >= 20 and result['max_observation_host_time_spread_ms'] <= 150)
            result['checks']['one_unified_real_hardware'] = len(supervisor.graph_checks) >= 3
            result['checks']['only_expected_left_goals'] = all(
                g['controller'] in GROUPS and g['joint_names'] == GROUPS[g['controller']] for g in supervisor.goals)
            result['checks']['paired_actions_share_start_time'] = all(
                pair[0]['start_ns'] == pair[1]['start_ns'] for pair in
                [supervisor.goals[i:i+2] for i in range(0, len(supervisor.goals), 2)] if len(pair) == 2)
            if args.execute:
                result['checks']['six_expected_action_goals'] = len(supervisor.goals) == 6
                result['checks']['wrist_and_gripper_moved_in_real_feedback'] = span[6] >= 0.006 and span[7] >= 0.025
                result['checks']['all_eight_enabled_together'] = result['audit']['all_eight_enabled_observed']
            else:
                result['checks']['no_goals_sent_in_readonly_mode'] = len(supervisor.goals) == 0
    except Exception as error: result['validation_error'] = repr(error)
    result['checks'] = {k: bool(v) for k, v in result['checks'].items()}
    result['passed'] = 'error' not in result and 'validation_error' not in result and all(result['checks'].values())
    (run / 'summary.json').write_text(json.dumps(result, indent=2))
    print(json.dumps({'passed': result['passed'], 'summary': str(run / 'summary.json'),
                      'error': result.get('error', result.get('validation_error')), 'checks': result['checks']}), flush=True)
    return 0 if result['passed'] else 1


if __name__ == '__main__': raise SystemExit(main())
