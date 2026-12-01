"""Isolated ROS2 direction check. Default mode never enables a motor."""
import argparse
import hashlib
import json
import os
import re
from pathlib import Path
import signal
import subprocess
import threading
import time
import uuid

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents
from rclpy.action import ActionClient, get_action_names_and_types
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Float64MultiArray
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint

from audit import DirectionAudit
from plan import JOINTS, LeftArmModel, make_plan, roundtrip_ok

TASK = Path(__file__).resolve().parent
ROOT = TASK.parent
NS = '/openarm_left_peer_recovery'
NAMES = JOINTS + ['openarm_left_gripper_motor_joint']


def native_snapshot():
    env = os.environ.copy()
    for key in ('PYTHONPATH', 'PYTHONHOME', 'VIRTUAL_ENV'):
        env.pop(key, None)
    output = subprocess.check_output([str(ROOT / '.venv/bin/python'), str(ROOT / 'read_feedback.py'),
                                      '--interface', 'can1', '--count', '1'], env=env, text=True, timeout=4)
    return json.loads(output.splitlines()[-1])


class Supervisor:
    def __init__(self, run, execute, audit):
        self.node = rclpy.create_node('direction_supervisor', namespace=NS)
        self.q, self.stamp, self.anchor, self.error = None, 0, None, None
        self.gravity_preview = None
        self.execute, self.heartbeat_on = execute, execute
        self.audit, self.require_enabled = audit, False
        self.records, self.goals = [], []
        self.log = (run / 'feedback.jsonl').open('x', buffering=1)
        self.heartbeat = self.node.create_publisher(Empty, NS + '/control/heartbeat', 1)
        self.node.create_timer(.1, lambda: self.heartbeat.publish(Empty()) if self.heartbeat_on else None)
        self.node.create_subscription(JointState, NS + '/joint_states', self.on_state, qos_profile_sensor_data)
        self.node.create_subscription(Float64MultiArray, NS + '/control/anchor', self.on_anchor,
                                      QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.node.create_subscription(Float64MultiArray,NS+'/control/gravity_preview',self.on_gravity,
                                      QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.action = ActionClient(self.node, FollowJointTrajectory,
                                   NS + '/left_joint_trajectory_controller/follow_joint_trajectory') if execute else None
        self.stop = self.node.create_client(Trigger, NS + '/control/stop')
        self.hardware = self.node.create_client(ListHardwareComponents, NS + '/controller_manager/list_hardware_components')
        self.controllers = self.node.create_client(ListControllers, NS + '/controller_manager/list_controllers')
        self.executor = SingleThreadedExecutor(); self.executor.add_node(self.node)
        self.worker = threading.Thread(target=self.executor.spin, daemon=True); self.worker.start()

    def on_anchor(self, msg):
        values = np.array(msg.data, float)
        if values.shape != (8,) or not np.isfinite(values).all():
            self.error = 'Invalid latched hardware anchor'; return
        if self.anchor is not None and not np.array_equal(values, self.anchor):
            self.error = 'Hardware anchor changed'; return
        self.anchor = values

    def on_gravity(self,msg):
        values=np.array(msg.data,float)
        if values.shape!=(7,) or not np.isfinite(values).all() or np.max(abs(values))>3:
            self.error='Invalid peer gravity preview';return
        self.gravity_preview=values

    def on_state(self, msg):
        try:
            if len(msg.name) != 8 or set(msg.name) != set(NAMES) or len(msg.position) != 8:
                raise ValueError('Wrong joint feedback identity')
            mapping = dict(zip(msg.name, msg.position))
            q = np.array([mapping[name] for name in NAMES])
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            if not np.isfinite(q).all() or not 0 <= time.time_ns() - stamp < 250_000_000:
                raise ValueError('Stale or invalid feedback')
            self.q, self.stamp = q, stamp
            row = {'timestamp_ns': stamp, 'q_rad': q.tolist(),
                   'velocity_rad_s': [msg.velocity[msg.name.index(name)] for name in NAMES],
                   'effort_nm': [msg.effort[msg.name.index(name)] for name in NAMES]}
            self.records.append(row); self.log.write(json.dumps(row) + '\n')
        except Exception as error:
            self.error = repr(error)

    def wait(self, predicate, timeout, driver):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.error: raise RuntimeError(self.error)
            if self.require_enabled and not self.audit.all_status(1, time.time_ns()-250_000_000):
                raise RuntimeError('Hardware disabled early or raw enabled feedback stale; see driver.log')
            if driver.poll() is not None: raise RuntimeError('Direction driver exited early')
            if self.q is not None and time.time_ns() - self.stamp > 250_000_000:
                raise RuntimeError('Direction feedback stalled')
            if predicate(): return
            time.sleep(.01)
        raise RuntimeError('Timed out waiting for direction test')

    def future(self, future, driver, timeout=4):
        self.wait(future.done, timeout, driver)
        return future.result()

    def guard(self, driver):
        self.wait(lambda: self.hardware.service_is_ready() and self.controllers.service_is_ready(), 12, driver)
        components = self.future(self.hardware.call_async(ListHardwareComponents.Request()), driver).component
        if (len(components) != 1 or components[0].class_type != 'openarm_left_peer_recovery/DirectionLeft'
                or components[0].state.id != 3):
            raise RuntimeError('Unexpected hardware identity or activation state')
        expected = {'joint_state_broadcaster'} | ({'left_joint_trajectory_controller'} if self.execute else set())
        deadline = time.monotonic() + 6
        while True:
            controllers = self.future(self.controllers.call_async(ListControllers.Request()), driver).controller
            if {c.name for c in controllers} == expected and all(c.state == 'active' for c in controllers): break
            if time.monotonic() > deadline: raise RuntimeError('Unexpected controller graph')
            time.sleep(.05)
        if self.execute:
            controller = next(c for c in controllers if c.name == 'left_joint_trajectory_controller')
            if set(controller.claimed_interfaces) != {j + '/position' for j in JOINTS}:
                raise RuntimeError('Wrong claimed arm command interfaces')
            self.wait(self.action.server_is_ready, 4, driver)
        actions = {n for n, _ in get_action_names_and_types(self.node) if n.startswith(NS + '/')}
        expected_actions = {NS + '/left_joint_trajectory_controller/follow_joint_trajectory'} if self.execute else set()
        if actions != expected_actions: raise RuntimeError('Unexpected action graph')

    def send(self, plan, driver):
        goal = FollowJointTrajectory.Goal(); goal.trajectory.joint_names = JOINTS
        start = self.node.get_clock().now().nanoseconds + 200_000_000
        goal.trajectory.header.stamp.sec, goal.trajectory.header.stamp.nanosec = divmod(start, 10**9)
        for seconds, row in zip(plan['times_s'], plan['positions_rad']):
            point = JointTrajectoryPoint(); point.positions = row; point.velocities = [0.] * 7
            ns = round(seconds * 1e9); point.time_from_start = Duration(sec=ns // 10**9, nanosec=ns % 10**9)
            goal.trajectory.points.append(point)
        handle = self.future(self.action.send_goal_async(goal), driver)
        if not handle.accepted: raise RuntimeError('Direction trajectory rejected')
        self.goals.append({'joint': plan['joint'], 'start_ns': start, 'trajectory_points': len(plan['times_s'])})
        result = self.future(handle.get_result_async(), driver, plan['times_s'][-1] + 4)
        if result.status != GoalStatus.STATUS_SUCCEEDED or result.result.error_code != 0:
            raise RuntimeError(f'Direction trajectory failed: {result.result.error_string}')
        return start

    def request_stop(self):
        self.require_enabled = False
        if self.execute and self.stop.service_is_ready():
            self.stop.call_async(Trigger.Request())
        self.heartbeat_on = False

    def close(self):
        self.executor.shutdown(timeout_sec=2); self.worker.join(timeout=2)
        self.node.destroy_node(); self.log.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--joint', type=int, choices=[4], default=4)
    parser.add_argument('--excursion-deg', type=float, choices=[.5, 1., 3.], default=.5)
    parser.add_argument('--previous', type=Path)
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--reference', type=Path, required=True,
                        help='Stable disabled-motor measurement for startup pose comparison')
    args = parser.parse_args()
    if args.execute and args.excursion_deg > .5:
        if args.previous is None: raise ValueError('A successful smaller stage is required')
        prior = json.loads(args.previous.read_text())
        expected = .5 if args.excursion_deg == 1. else 1.
        if (prior.get('passed') is not True or prior.get('excursion_deg') != expected
                or prior.get('gain_profile') != 'PEER_J4_BRIDGE_TRIM_REVIEW_200' or prior.get('joint') != 4
                or prior.get('after', {}).get('motor_status_codes') != [0] * 8
                or not 0 <= time.time_ns() - prior.get('after', {}).get('timestamp_ns', 0) < 600_000_000_000):
            raise ValueError('Previous stage is missing, failed, incompatible or stale')
    reference = json.loads(args.reference.read_text())
    if (reference.get('arm_side') != 'left' or reference.get('source_audit_passed') is not True
            or reference.get('feedback_stable') is not True or reference.get('hardware_control') is not False):
        raise ValueError('Need a stable audited left-arm reference')
    model = LeftArmModel.load()
    if model.urdf_sha256 != reference['urdf_sha256']: raise ValueError('Reference geometry changed')
    run = TASK / 'runs' / (time.strftime('%Y%m%dT%H%M%SZ', time.gmtime()) + '_' + uuid.uuid4().hex[:8])
    run.mkdir(parents=True, exist_ok=False)
    result = {'scope': 'single_joint_supervised_feedback_check' if args.execute else 'readonly_direction_entry_check',
              'joint': args.joint, 'excursion_deg': args.excursion_deg, 'gain_profile': 'PEER_J4_BRIDGE_TRIM_REVIEW_200', 'hardware_control': args.execute, 'learned_policy': False,
              'checkpoint_actions_executed': 0,
              'peer_control': {'kp': [230,230,190,190,30,30,30], 'kd': [2.7,2.7,2.2,2.2,1.5,1.5,1.5],
                                   'gripper_kp': 5, 'gripper_kd': .1,
                                   'desired_velocity': 0, 'gravity_scale': .65, 'gravity_component_cap_nm': 3,
                                   'handover': '2s FF handover, temporary cancellation released by age 8s',
                                   'gripper_mode': 'existing_MIT_hold_not_peer_POS_FORCE',
                                   'integral_enabled': False, 'dynamic_kp_reduction': False,
                                   'encoded_nominal_request_bound_nm': 2.0,
                                   'output_limit': 'fixed_gains_position_projection_using_sdk_encoder',
                                   'bounded_no_progress_stop_s': 2, 'high_effort_no_progress_also_stops': True,
                                   'peer_J4_motion_bridge': True, 'peer_dynamic_overlay': True, 'peer_local_trim': True,
                                   'session_sampled_feedback_stop_nm': 2.1,
                                   'gain_ramp_s': 2, 'activation': 'hold_current_pose_no_homing',
                                   'J4_command_overlay_allowance_deg': .30,
                                   'physical_target_and_tracking_limits_unchanged': True,
                                   'upstream_plugin_unmodified': False},
              'physical_direction_confirmed': None,
              'zero_verified': False, 'frame_alignment_verified': False, 'checks': {}, 'run_dir': str(run)}
    sources=sorted([*TASK.glob('*.py'), *TASK.joinpath('src').rglob('*.cpp'),
                    *TASK.joinpath('src').rglob('*.hpp'), *TASK.joinpath('src').rglob('*.yaml')])
    result['source_sha256']=hashlib.sha256(b''.join(str(p.relative_to(TASK)).encode()+p.read_bytes() for p in sources)).hexdigest()
    result['hardware_library_sha256']=hashlib.sha256((TASK/'install/openarm_left_peer_recovery/lib/libopenarm_left_peer_recovery.so').read_bytes()).hexdigest()
    from ament_index_python.packages import get_package_share_directory
    package=Path(get_package_share_directory('openarm_left_peer_recovery'))
    gain_path=package/'config/peer.yaml'
    if gain_path.read_bytes()!=(TASK/'provenance/peer.yaml').read_bytes():
        raise ValueError('Installed peer YAML differs from the recorded source')
    result['peer_control']['source_yaml_sha256']=hashlib.sha256(gain_path.read_bytes()).hexdigest()
    result['peer_control']['source_model_sha256']=hashlib.sha256((package/'model/peer_inertial.xml').read_bytes()).hexdigest()
    result['peer_control']['provenance']=json.loads((TASK/'provenance/manifest.json').read_text())
    audit = DirectionAudit(run); supervisor = driver = log = None
    before_can = json.loads(subprocess.check_output(['ip', '-j', '-d', '-s', 'link', 'show', 'can1']))[0]
    rclpy.init()
    try:
        before = native_snapshot(); result['before'] = before
        if not audit.all_status(0): raise RuntimeError('All raw motor states must be disabled before takeover')
        if np.max(abs(np.array(before['qpos_rad']) - reference['motor_median_rad'])) > .003:
            raise RuntimeError('Pose changed from the reference; obtain a new snapshot and onsite review')
        plan = make_plan(model, before['qpos_rad'], args.joint, args.excursion_deg)
        supervisor = Supervisor(run, args.execute, audit)
        log = (run / 'driver.log').open('x')
        driver = subprocess.Popen(['ros2', 'launch', 'openarm_left_peer_recovery', 'unified.launch.py',
                                    'allow_motor_enable:=' + ('true' if args.execute else 'false'),
                                    f'direction_joint:={args.joint}', f'excursion_deg:={args.excursion_deg}',
                                    'reviewed_anchor:=' + ','.join(format(q, '.17g') for q in before['qpos_rad'])],
                                   stdout=log, stderr=subprocess.STDOUT,
                                   env=dict(os.environ, ROS_LOG_DIR=str(run / 'ros_logs')), start_new_session=True)
        supervisor.wait(lambda: supervisor.q is not None and supervisor.anchor is not None and supervisor.gravity_preview is not None, 15, driver)
        supervisor.guard(driver)
        if np.max(abs(supervisor.anchor - before['qpos_rad'])) > .003:
            raise RuntimeError('Hardware activation anchor differs from the reviewed pose')
        plan = make_plan(model, supervisor.anchor, args.joint, args.excursion_deg)
        (run / 'plan.json').write_text(json.dumps(plan, indent=2))
        preview_env=os.environ.copy()
        for key in ('PYTHONPATH','PYTHONHOME','VIRTUAL_ENV'):preview_env.pop(key,None)
        preview=json.loads(subprocess.check_output([str(ROOT/'.venv/bin/python'),str(TASK/'preview_gravity.py'),
                           '--q',json.dumps(supervisor.anchor.tolist())],env=preview_env,text=True,timeout=5))
        result['gravity_preview']=preview
        if np.max(abs(np.array(preview['feedforward_nm'])-supervisor.gravity_preview))>1e-8:
            raise RuntimeError('C++ and independent Python gravity calculations disagree')
        audit.gravity_anchor=supervisor.gravity_preview.copy()
        result['checks']['gravity_model_cpp_python_agree']=True
        result['checks']['expected_ros2_graph_and_anchor'] = True
        if args.execute:
            until = time.monotonic() + 8.5
            supervisor.wait(lambda: time.monotonic() >= until, 9.5, driver)
            if not audit.all_status(1, time.time_ns() - 250_000_000):
                raise RuntimeError('All eight enabled states must be fresh')
            supervisor.require_enabled = True
            start = supervisor.send(plan, driver)
            until = time.monotonic() + .4
            supervisor.wait(lambda: time.monotonic() >= until, 1, driver)
            hold_lo, hold_hi = [round(t * 1e9) for t in plan['hold_window_s']]
            outward = np.array([r['q_rad'] for r in supervisor.records
                                if start + hold_lo <= r['timestamp_ns'] <= start + hold_hi])
            if len(outward) < 20: raise RuntimeError('Missing outward hold feedback')
            excursion = float(np.median(outward[:, args.joint - 1]) - supervisor.anchor[args.joint - 1])
            end_delta = float(np.median(np.array([r['q_rad'] for r in supervisor.records[-10:]])[:, 3]) - supervisor.anchor[3])
            return_error = abs(end_delta)
            reversal = excursion - end_delta
            result.update(measured_outward_excursion_deg=float(np.rad2deg(excursion)),
                          return_error_deg=float(np.rad2deg(return_error)), return_reversal_deg=float(np.rad2deg(reversal)))
            result['checks']['selected_joint_outward_and_return_observed'] = roundtrip_ok(excursion, end_delta, args.excursion_deg)
            span=float(np.ptp(outward[:,3]))
            result['outward_hold_span_deg']=float(np.rad2deg(span))
            result['checks']['outward_hold_stable']=span <= np.deg2rad(.1)
            marker = time.time_ns(); supervisor.request_stop()
            deadline = time.monotonic() + 2
            while not audit.all_status(0, marker) and time.monotonic() < deadline: time.sleep(.01)
            result['checks']['stop_disabled_all_eight_raw_states'] = audit.all_status(0, marker)
        else:
            supervisor.wait(lambda: len(supervisor.records) >= 60, 3, driver)
            result['checks']['readonly_all_motors_stayed_disabled'] = all(set(c) == {0} for c in audit.status_counts.values())
            result['checks']['readonly_no_action_goals'] = not supervisor.goals
    except Exception as error:
        result['error'] = repr(error)
    finally:
        if supervisor is not None:
            supervisor.request_stop()
            if args.execute: time.sleep(.9)
        if driver is not None and driver.poll() is None:
            os.killpg(driver.pid, signal.SIGINT)
            try: driver.wait(timeout=7)
            except subprocess.TimeoutExpired:
                os.killpg(driver.pid, signal.SIGTERM)
                try: driver.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    os.killpg(driver.pid, signal.SIGKILL); driver.wait(timeout=2)
                    result['error'] = result.get('error') or 'Driver required forced termination'
        if supervisor is not None:
            result['goals'] = supervisor.goals
            result['feedback_samples'] = len(supervisor.records)
            result['hardware_anchor_rad'] = None if supervisor.anchor is None else supervisor.anchor.tolist()
            supervisor.close()
        rclpy.shutdown()
        if log is not None: log.close()
        try:
            result['after'] = native_snapshot()
            result['checks']['all_raw_states_disabled_after_shutdown'] = audit.all_status(0)
        except Exception as error:
            result['error'] = result.get('error') or repr(error)
    result['audit'] = audit.close(args.execute, None if supervisor is None else supervisor.anchor, args.joint, args.excursion_deg)
    if args.execute:
        events=re.findall(r'J4 encoded request peak=([0-9.]+) Nm; bounded frames=(\d+); guard=([^\r\n]+)',
                          (run/'driver.log').read_text())
        result['target_governor_records']=[{'peak_encoded_nominal_nm':float(peak),
                                          'bounded_frames':int(count),'guard':reason}
                                         for peak,count,reason in events]
        result['checks']['controller_encoded_budget_recorded']=bool(events)
        result['checks']['controller_encoded_nominal_within_2_0']=bool(events) and all(float(e[0])<=2.0+1e-8 for e in events)
    result['checks'].update(
        process_ended_normally=driver is not None and driver.returncode == 0,
        passive_audit_healthy=not result['audit']['errors'] and result['audit']['worker_closed'],
        no_unexpected_can_writes=not result['audit']['unexpected_frames'],
        no_motor_faults=result['audit']['no_motor_faults'],
        target_envelope_audited=result['audit']['targets_within_single_joint_envelope'],
        encoded_command_speed_audited=result['audit']['encoded_targets_obey_speed_cap_with_quantization'],
        peer_gains_and_gravity_envelope_audited=result['audit']['peer_gains_and_gravity_envelope_valid'],
        feedback_tracking_and_torque_audited=result['audit']['feedback_limits_valid'])
    after_can = json.loads(subprocess.check_output(['ip', '-j', '-d', '-s', 'link', 'show', 'can1']))[0]
    result['checks']['can_no_new_errors_or_drops'] = (after_can['linkinfo']['info_data']['state'] == 'ERROR-ACTIVE'
        and all(after_can['stats64'][d][k] == before_can['stats64'][d][k]
                for d in ('rx', 'tx') for k in ('errors', 'dropped')))
    result['checks'] = {k: bool(v) for k, v in result['checks'].items()}
    result['passed'] = not result.get('error') and all(result['checks'].values())
    (run / 'summary.json').write_text(json.dumps(result, indent=2))
    print(json.dumps({'passed': result['passed'], 'summary': str(run / 'summary.json'),
                      'hardware_control': args.execute, 'checkpoint_actions_executed': 0,
                      'error': result.get('error'), 'checks': result['checks']}))
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
