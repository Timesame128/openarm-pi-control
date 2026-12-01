"""CPU-only LIBERO-to-OpenArm planning. Deliberately has no motor/ROS publisher API.

Finite task increments -> bounded IK -> stop-at-waypoint quintic time scaling ->
independent FK, joint, velocity, acceleration and sampled collision validation.
All products are offline artifacts, including when every numerical check passes.
"""
from dataclasses import asdict, dataclass
import hashlib
import json
import math
from pathlib import Path
import sys
from xml.etree import ElementTree as ET

import mujoco
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


@dataclass(frozen=True)
class Limits:
    period_s: float = .05
    arm_speed_rad_s: float = math.pi/180
    arm_acceleration_rad_s2: float = math.pi/180
    gripper_speed_rad_s: float = .025
    gripper_acceleration_rad_s2: float = .05
    arm_envelope_rad: float = 2*math.pi/180
    position_tolerance_m: float = 5e-5
    rotation_tolerance_rad: float = 2e-4
    self_clearance_m: float = .002
    table_clearance_m: float = .010
    collision_joint_step_rad: float = .25*math.pi/180
    max_duration_s: float = 120.

    def validate(self):
        if any(not math.isfinite(v) or v <= 0 for v in asdict(self).values()):
            raise ValueError('Limits must all be positive and finite')
        if self.period_s > .1 or self.position_tolerance_m > 5e-5 or self.rotation_tolerance_rad > 2e-4:
            raise ValueError('Keep original pose tolerances and bounded sample period')


def finite(value, shape):
    x = np.asarray(value, dtype=float)
    if x.shape != shape or not np.isfinite(x).all():
        raise ValueError('Unexpected shape or nonfinite data: '+str(shape))
    return x


def no_execution():
    return dict(hardware_control=False, execution_eligible=False, actions_executed=0)


def check_freshness(observation_ns, received_ns, now_ns, max_age_s=.2):
    """Pure validation; offline files never obtain fresh timestamps by replay."""
    values = [observation_ns, received_ns, now_ns]
    if any(not isinstance(v, (int, np.integer)) or v <= 0 for v in values):
        raise ValueError('Need original positive integer nanosecond timestamps')
    if not math.isfinite(max_age_s) or not 0 < max_age_s <= .2:
        raise ValueError('Keep existing maximum 200ms observation age')
    if not observation_ns <= received_ns <= now_ns:
        return dict(passed=False, reason='timestamps_out_of_order')
    age = (now_ns-observation_ns)/1e9
    return dict(passed=age <= max_age_s, observation_age_s=age,
                reason=None if age <= max_age_s else 'observation_expired')


def build_mjcf(urdf, exclusions, table_z_base):
    """Use all official collision meshes; MuJoCo computes conservative convex hulls."""
    r = ET.fromstring(urdf)
    mj = ET.Element('mujoco', model='offline_official_left_geometry')
    ET.SubElement(mj, 'compiler', angle='radian', fusestatic='false', inertiafromgeom='true')
    default = ET.SubElement(mj, 'default')
    ET.SubElement(default, 'geom', contype='0', conaffinity='0', density='1000')
    asset = ET.SubElement(mj, 'asset')
    world = ET.SubElement(mj, 'worldbody')
    ET.SubElement(world, 'geom', name='workspace_table_plane', type='plane',
                  size='2 2 .01', pos=f'0 0 {table_z_base}')
    links = {l.get('name'): l for l in r.findall('link')}
    children = {}
    for j in r.findall('joint'):
        children.setdefault(j.find('parent').get('link'), []).append(j)

    def quat_from_origin(origin):
        rpy = [float(x) for x in origin.get('rpy', '0 0 0').split()] if origin is not None else [0]*3
        q = Rotation.from_euler('xyz', rpy).as_quat()
        return ' '.join(map(str, q[[3, 0, 1, 2]]))

    geoms = []
    def add_link(name, parent, incoming=None):
        origin = incoming.find('origin') if incoming is not None else None
        body = ET.SubElement(parent, 'body', name=name,
                             pos=origin.get('xyz', '0 0 0') if origin is not None else '0 0 0',
                             quat=quat_from_origin(origin))
        if incoming is not None and incoming.get('type') == 'revolute':
            lim = incoming.find('limit')
            ET.SubElement(body, 'joint', name=incoming.get('name'), type='hinge',
                          axis=incoming.find('axis').get('xyz'), limited='true',
                          range=lim.get('lower')+' '+lim.get('upper'))
        elif incoming is not None and incoming.get('type') != 'fixed':
            raise ValueError('Unsupported joint type')
        for index, collision in enumerate(links[name].findall('collision')):
            mesh = collision.find('geometry/mesh')
            if mesh is None:
                raise ValueError('Unsupported collision geometry')
            mn = name+'_mesh_'+str(index)
            ET.SubElement(asset, 'mesh', name=mn, file=mesh.get('filename'), scale=mesh.get('scale', '1 1 1'))
            co = collision.find('origin')
            gn = name+'_collision_'+str(index)
            ET.SubElement(body, 'geom', name=gn, type='mesh', mesh=mn,
                          pos=co.get('xyz', '0 0 0') if co is not None else '0 0 0', quat=quat_from_origin(co))
            geoms.append((gn, name))
        if name == 'openarm_left_grasp_frame':
            ET.SubElement(body, 'site', name='reviewed_tcp', size='.001')
        for j in children.get(name, []):
            add_link(j.find('child').get('link'), body, j)
    # The exported official mount is identity; reject a future changed mount.
    mount = [j for j in r.findall('joint') if j.find('child').get('link') == 'openarm_left_base_link'][0]
    mo = mount.find('origin')
    if mo is not None and (not np.allclose([float(x) for x in mo.get('xyz', '0 0 0').split()], 0)
                           or not np.allclose([float(x) for x in mo.get('rpy', '0 0 0').split()], 0)):
        raise ValueError('Expected identity official base mount')
    add_link('openarm_left_base_link', world)
    return ET.tostring(mj, encoding='unicode'), geoms


class Geometry:
    def __init__(self, root, exported):
        self.root, self.exported = Path(root), Path(exported)
        sys.path.insert(0, str(self.root/'pi_left_libero_contract_20261020'))
        from registered_calibration import RegisteredCalibration
        from adapter import LeftArmModel, JOINTS
        self.joint_names = JOINTS+['openarm_left_gripper_motor_joint']
        self.xml = (self.exported/'geometry.urdf').read_text(encoding='utf-8')
        self.provenance = json.loads((self.exported/'geometry_provenance.json').read_text(encoding='utf-8'))
        for path, expected in self.provenance['python_dependency_sha256'].items():
            if hashlib.sha256(Path(path).read_bytes()).hexdigest() != expected:
                raise ValueError('Adapter dependency changed since geometry export')
        self.model = LeftArmModel(self.xml)
        if hashlib.sha256(self.xml.encode()).hexdigest() != self.provenance['expanded_urdf_sha256']:
            raise ValueError('Exported URDF hash mismatch')
        self.calibration = RegisteredCalibration()
        self.gripper = self.calibration.mapping
        self.profile = json.loads((self.root/'pi_left_libero_contract_20261020/task_tool_gripper_calibration.json').read_text(encoding='utf-8'))
        self.task_from_base = np.asarray(self.profile['frame_registration']['task_from_arm_base_matrix'], float)
        if not np.allclose(self.task_from_base[:3, :3], np.eye(3)):
            raise ValueError('Current table model requires registered parallel axes')
        self.excluded = {frozenset((p['link1'], p['link2'])) for p in self.provenance['disabled_self_collision_pairs']}
        for f, expected in self.provenance['collision_mesh_sha256'].items():
            if hashlib.sha256(Path(f).read_bytes()).hexdigest() != expected:
                raise ValueError('Collision mesh changed: '+f)
        mjcf, names = build_mjcf(self.xml, self.excluded, -self.task_from_base[2, 3])
        self.mjcf = mjcf
        self.m = mujoco.MjModel.from_xml_string(mjcf)
        self.d = mujoco.MjData(self.m)
        self.geoms = [(mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_GEOM, gn), ln) for gn, ln in names]
        self.qadr = [self.m.jnt_qposadr[mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_JOINT, n)]
                     for n in self.joint_names[:7]+['openarm_left_finger_joint1', 'openarm_left_finger_joint2']]
        self.site = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_SITE, 'reviewed_tcp')
        self.pairs = [(a, b, an, bn) for i, (a, an) in enumerate(self.geoms)
                      for b, bn in self.geoms[i+1:] if an != bn and frozenset((an, bn)) not in self.excluded]
        # For this URDF, J2's origin is fixed on J1's rotation axis. This gives
        # a rigorous position-only outer reach bound, independent of IK convergence.
        movable_seen, anchor, radius, t = 0, None, 0., np.eye(4)
        for fixed, axis in self.model.specs:
            t = t@fixed
            if movable_seen >= 2:
                radius += np.linalg.norm(fixed[:3, 3])
            if axis is not None:
                movable_seen += 1
                if movable_seen == 2:
                    anchor = t[:3, 3].copy()
        self.reach_anchor, self.outer_radius = anchor, float(radius)
        self.wrist_from_tcp = np.linalg.inv(self.model.specs[-1][0])
        self.wrist_outer_radius = self.outer_radius-float(np.linalg.norm(self.model.specs[-1][0][:3, 3]))
        if not np.allclose(anchor, [0, .1225, 0], atol=1e-9):
            raise ValueError('Outer-reach certificate requires rederivation for changed geometry')
        # Verify that the preceding joint axis leaves this anchor invariant.
        first = [(f, a) for f, a in self.model.specs if a is not None][:2]
        if not np.allclose(first[0][1], [0, 1, 0]) or not np.allclose(first[1][0][:3, 3], [0, .06, 0]):
            raise ValueError('Unrecognized shoulder geometry')

    def set_q(self, q, gripper):
        q = self.model.check_q(q)
        self.gripper.check_position(float(gripper))
        self.d.qpos[self.qadr] = np.r_[q, gripper, gripper]
        self.d.qvel[:] = 0
        mujoco.mj_forward(self.m, self.d)

    def independent_fk_error(self, q, gripper):
        self.set_q(q, gripper)
        expected = self.model.fk(q)
        return dict(position_m=float(np.linalg.norm(self.d.site_xpos[self.site]-expected[:3, 3])),
                    rotation_rad=float(np.linalg.norm(Rotation.from_matrix(
                        self.d.site_xmat[self.site].reshape(3, 3)@expected[:3, :3].T).as_rotvec())))

    def collision(self, q, gripper, limits):
        self.set_q(q, gripper)
        near = []
        minimum, nearest = .2, None
        for a, b, an, bn in self.pairs:
            gap = float(mujoco.mj_geomDistance(self.m, self.d, a, b, .2, None))
            if gap < minimum:
                minimum, nearest = gap, [an, bn]
            if gap < limits.self_clearance_m:
                near.append(dict(links=[an, bn], distance_m=gap))
        # A plane's minimum separation is exactly the minimum transformed mesh
        # vertex height; convexification does not change a linear minimum.
        min_height, lowest_link = float('inf'), None
        for geom, link in self.geoms:
            mesh = self.m.geom_dataid[geom]
            start, count = self.m.mesh_vertadr[mesh], self.m.mesh_vertnum[mesh]
            vertices = self.m.mesh_vert[start:start+count]
            world = vertices@self.d.geom_xmat[geom].reshape(3, 3).T+self.d.geom_xpos[geom]
            task = world@self.task_from_base[:3, :3].T+self.task_from_base[:3, 3]
            h = float(np.min(task[:, 2]))
            if h < min_height:
                min_height, lowest_link = h, link
        return dict(passed=not near and min_height >= limits.table_clearance_m,
                    self_minimum_distance_m=minimum, nearest_self_pair=nearest,
                    self_margin_violations=near, table_minimum_height_m=min_height,
                    table_lowest_link=lowest_link,
                    table_margin_passed=min_height >= limits.table_clearance_m)

    def reach_certificate(self, target):
        distance = float(np.linalg.norm(target[:3, 3]-self.reach_anchor))
        excess = distance-self.outer_radius
        wrist = target@self.wrist_from_tcp
        wrist_distance = float(np.linalg.norm(wrist[:3, 3]-self.reach_anchor))
        return dict(anchor_base_m=self.reach_anchor.tolist(), outer_radius_m=self.outer_radius,
                    target_distance_m=distance, outside_distance_m=max(0., excess),
                    position_impossible=excess > 1e-10,
                    orientation_conditioned_wrist_distance_m=wrist_distance,
                    wrist_outer_radius_m=self.wrist_outer_radius,
                    exact_pose_wrist_bound_excess_m=max(0., wrist_distance-self.wrist_outer_radius),
                    basis='triangle inequality from fixed J2 origin through all downstream URDF offsets')


def pose_error(actual, target):
    return (float(np.linalg.norm(actual[:3, 3]-target[:3, 3])),
            float(np.linalg.norm(Rotation.from_matrix(target[:3, :3]@actual[:3, :3].T).as_rotvec())))


def solve_ik(g, target, seed, lower, upper, limits):
    seed = np.clip(finite(seed, (7,)), lower+1e-10, upper-1e-10)
    def residual(q):
        actual = g.model.fk(q)
        return np.r_[actual[:3, 3]-target[:3, 3],
                     .15*Rotation.from_matrix(target[:3, :3]@actual[:3, :3].T).as_rotvec(),
                     1e-7*(q-seed)]
    candidates = [seed]
    # Deterministic restarts reduce, but do not eliminate, local-solver failures.
    for j in (3, 1, 5):
        for sign in (-1, 1):
            trial = seed.copy()
            trial[j] += sign*min(.1, .2*(upper[j]-lower[j]))
            candidates.append(np.clip(trial, lower+1e-10, upper-1e-10))
    best, evaluations = None, 0
    for initial in candidates:
        result = least_squares(residual, initial, bounds=(lower, upper), max_nfev=400,
                               ftol=1e-11, xtol=1e-11, gtol=1e-12)
        pe, re = pose_error(g.model.fk(result.x), target)
        evaluations += int(result.nfev)
        score = max(pe/limits.position_tolerance_m, re/limits.rotation_tolerance_rad)
        item = dict(q=result.x.tolist(), position_error_m=pe, rotation_error_rad=re,
                    reached=pe <= limits.position_tolerance_m and re <= limits.rotation_tolerance_rad,
                    normalized_worst_error=score, optimizer_success=bool(result.success))
        if best is None or score < best['normalized_worst_error']:
            best = item
        if item['reached']:
            break
    best['total_function_evaluations'] = evaluations
    return best


def target_poses(g, raw, actions, scale):
    from adapter import libero_delta_target
    finite(actions, (10, 7))
    if not math.isfinite(scale) or not 0 < scale <= 1:
        raise ValueError('Explicit action scale must be in (0,1]')
    current = g.calibration.policy_from_base@g.model.fk(g.calibration.arm_q(raw))@g.calibration.tcp_to_eef
    targets = []
    for action in actions:
        current = libero_delta_target(current, action, scale)
        targets.append(np.linalg.inv(g.calibration.policy_from_base)@current@np.linalg.inv(g.calibration.tcp_to_eef))
    return targets


def quintic_path(waypoints, speed, acceleration, limits):
    """Stop at each knot. Analytic extrema enforce bounds between samples too."""
    waypoints = np.asarray(waypoints, float)
    if waypoints.ndim != 2 or waypoints.shape[1] != 8 or len(waypoints) < 2 or not np.isfinite(waypoints).all():
        raise ValueError('Expected at least two finite eight-motor waypoints')
    speed, acceleration = finite(speed, (8,)), finite(acceleration, (8,))
    if np.any(speed <= 0) or np.any(acceleration <= 0):
        raise ValueError('Invalid time scaling limits')
    times, positions, velocities, accelerations = [0.], [waypoints[0]], [np.zeros(8)], [np.zeros(8)]
    segments = []
    peak_v, peak_a, elapsed = np.zeros(8), np.zeros(8), 0.
    for i, delta in enumerate(np.diff(waypoints, axis=0)):
        duration = max(limits.period_s, float(np.max(1.875*np.abs(delta)/speed)),
                       float(np.max(np.sqrt((10/math.sqrt(3))*np.abs(delta)/acceleration))))
        duration = math.ceil((duration-1e-12)/limits.period_s)*limits.period_s
        if elapsed+duration > limits.max_duration_s:
            raise ValueError('Retimed offline path exceeds duration cap')
        # Also subdivide if configuration-space sampling would otherwise be coarse.
        n = max(1, int(math.ceil(duration/limits.period_s)),
                int(math.ceil(1.875*np.max(np.abs(delta))/limits.collision_joint_step_rad)))
        u = np.arange(1, n+1)/n
        blend = 10*u**3-15*u**4+6*u**5
        first = (30*u**2-60*u**3+30*u**4)/duration
        second = (60*u-180*u**2+120*u**3)/duration**2
        for j in range(n):
            times.append(elapsed+duration*u[j])
            positions.append(waypoints[i]+blend[j]*delta)
            velocities.append(first[j]*delta)
            accelerations.append(second[j]*delta)
        pv, pa = 1.875*np.abs(delta)/duration, (10/math.sqrt(3))*np.abs(delta)/duration**2
        peak_v, peak_a = np.maximum(peak_v, pv), np.maximum(peak_a, pa)
        segments.append(dict(index=i, duration_s=duration,
                             analytic_peak_velocity_rad_s=pv.tolist(), analytic_peak_acceleration_rad_s2=pa.tolist(),
                             sample_count=n, interpolation='quintic_zero_velocity_zero_acceleration_at_knots'))
        elapsed += duration
    return dict(times_s=np.asarray(times), positions=np.asarray(positions), velocities=np.asarray(velocities),
                accelerations=np.asarray(accelerations), segments=segments, duration_s=elapsed,
                analytic_peak_velocity_rad_s=peak_v, analytic_peak_acceleration_rad_s2=peak_a)


def validate_path(g, path, raw_anchor, limits):
    qraw = path['positions']
    model_q = np.array([g.calibration.arm_q(x) for x in qraw])
    anchor = g.calibration.arm_q(raw_anchor)
    speed = np.r_[np.repeat(limits.arm_speed_rad_s, 7), limits.gripper_speed_rad_s]
    acc = np.r_[np.repeat(limits.arm_acceleration_rad_s2, 7), limits.gripper_acceleration_rad_s2]
    checks = dict(finite=bool(all(np.isfinite(path[k]).all() for k in ('times_s', 'positions', 'velocities', 'accelerations'))),
                  timestamps_strictly_increasing=bool(np.all(np.diff(path['times_s']) > 0)),
                  urdf_joint_limits=bool(np.all(model_q >= g.model.lower-1e-10) and np.all(model_q <= g.model.upper+1e-10)),
                  anchor_envelope=bool(np.max(np.abs(model_q-anchor)) <= limits.arm_envelope_rad+1e-10),
                  gripper_measured_range=bool(np.all(qraw[:, 7] >= g.gripper.closed-1e-10) and np.all(qraw[:, 7] <= g.gripper.open+1e-10)),
                  analytic_velocity=bool(np.all(path['analytic_peak_velocity_rad_s'] <= speed+1e-10)),
                  analytic_acceleration=bool(np.all(path['analytic_peak_acceleration_rad_s2'] <= acc+1e-10)),
                  stopped_at_start_and_end=bool(np.max(np.abs(path['velocities'][[0, -1]])) < 1e-9 and
                                                np.max(np.abs(path['accelerations'][[0, -1]])) < 1e-9),
                  sampled_joint_step=bool(np.max(np.abs(np.diff(qraw, axis=0))) <= limits.collision_joint_step_rad+1e-10))
    minimum_self, minimum_table, first_failure = .2, float('inf'), None
    max_fk_p, max_fk_r = 0., 0.
    for i, (q, raw) in enumerate(zip(model_q, qraw)):
        collision = g.collision(q, raw[7], limits)
        minimum_self = min(minimum_self, collision['self_minimum_distance_m'])
        minimum_table = min(minimum_table, collision['table_minimum_height_m'])
        if not collision['passed'] and first_failure is None:
            first_failure = dict(sample=i, time_s=float(path['times_s'][i]), **collision)
        error = g.independent_fk_error(q, raw[7])
        max_fk_p, max_fk_r = max(max_fk_p, error['position_m']), max(max_fk_r, error['rotation_rad'])
    checks['independent_mujoco_fk'] = max_fk_p <= 1e-8 and max_fk_r <= 1e-8
    checks['sampled_official_self_and_table_collision'] = first_failure is None
    quantum = 25./65535.
    encoded_preview = np.floor((qraw+12.5)/quantum+1e-8)*quantum-12.5
    quantized_step_speed = np.max(np.abs(np.diff(encoded_preview, axis=0))/np.diff(path['times_s'])[:, None], axis=0)
    quantization = dict(position_quantum_rad=quantum,
        position_quantum_deg=float(np.rad2deg(quantum)),
        maximum_round_down_position_error_rad=float(np.max(np.abs(encoded_preview-qraw))),
        peak_decoded_position_step_rad_s=quantized_step_speed.tolist(),
        nominal_speed_cap_exceeded_by_position_steps=bool(np.any(quantized_step_speed > speed+1e-10)),
        motor_command_frame_generated=False,
        scope='position-grid diagnostic using existing 16-bit +/-12.5 rad parser; excludes PD/gravity command bias',
        analytic_acceleration_applies_to='continuous unquantized reference, not discrete position grid')
    return dict(passed=all(checks.values()), checks=checks, samples=len(qraw),
                max_independent_fk_position_error_m=max_fk_p, max_independent_fk_rotation_error_rad=max_fk_r,
                minimum_self_distance_m=minimum_self, minimum_table_height_m=minimum_table,
                first_collision_failure=first_failure,
                position_encoding_diagnostic=quantization,
                collision_scope='official convex hull meshes, official SRDF exclusions, registered infinite table plane',
                collision_continuous_certified=False,
                unmodeled_environment=['support fixtures', 'stationary right arm', 'cables', 'task objects'], **no_execution())


def plan_chunk(g, raw, actions, limits=Limits(), action_scale=1.):
    limits.validate()
    raw, actions = finite(raw, (8,)), finite(actions, (10, 7))
    q0 = g.calibration.arm_q(raw)
    g.model.check_q(q0)
    g.gripper.check_position(float(raw[7]))
    targets = target_poses(g, raw, actions, action_scale)
    lower, upper = np.maximum(g.model.lower, q0-limits.arm_envelope_rad), np.minimum(g.model.upper, q0+limits.arm_envelope_rad)
    q, grip, knots, steps = q0.copy(), float(raw[7]), [raw.copy()], []
    accepted = True
    for i, (target, action) in enumerate(zip(targets, actions)):
        certificate = g.reach_certificate(target)
        if not accepted:
            steps.append(dict(index=i, accepted=False, reason='previous_step_rejected_chunk_invalid', reach=certificate))
            continue
        if certificate['outside_distance_m'] > limits.position_tolerance_m:
            accepted = False
            steps.append(dict(index=i, accepted=False, reason='outside_certified_outer_reach', reach=certificate))
            continue
        solved = solve_ik(g, target, q, lower, upper, limits)
        if not solved['reached']:
            accepted = False
            steps.append(dict(index=i, accepted=False, reason='no_ik_solution_within_anchor_envelope',
                              reach=certificate, solution=solved))
            continue
        q = np.array(solved['q'])
        # Gripper intent is accumulated for the original 50ms policy interval.
        # Time scaling slows execution; it does not repeat or amplify the intent.
        grip = g.gripper.next_target(grip, float(action[6]), dt_s=limits.period_s,
                                     observation_age_s=0)['motor_rad']
        try:
            g.calibration.state(g.model, np.r_[g.calibration.raw_q(q), grip])
        except ValueError:
            accepted = False
            steps.append(dict(index=i, accepted=False, reason='observation_rotation_chart_invalid', solution=solved))
            continue
        knots.append(np.r_[g.calibration.raw_q(q), grip])
        steps.append(dict(index=i, accepted=True, reason=None, reach=certificate, solution=solved))
    out = dict(schema='openarm_left_offline_chunk_v1', **no_execution(),
               action_scale=action_scale, action_semantics='LIBERO OSC deltas; positive gripper closes; no second unnormalization',
               clipped_arm_components=int(np.count_nonzero(np.abs(actions[:, :6]) > 1)),
               replay_assumption='perfect pose tracking at each policy step, no intervening scene change',
               original_policy_period_s=limits.period_s, limits=asdict(limits), steps=steps,
               all_targets_reached=accepted, offline_checks_passed=False,
               trajectory=None, rejection_reason=None,
               pending_runtime=['fresh observation and feedback', 'live tracking and gravity compensation',
                                'complete scene collision model', 'supervised multi-joint hardware validation'])
    if not accepted:
        out['rejection_reason'] = next(s['reason'] for s in steps if not s['accepted'])
        return out
    speed = np.r_[np.repeat(limits.arm_speed_rad_s, 7), limits.gripper_speed_rad_s]
    acc = np.r_[np.repeat(limits.arm_acceleration_rad_s2, 7), limits.gripper_acceleration_rad_s2]
    try:
        path = quintic_path(knots, speed, acc, limits)
    except ValueError as error:
        out['rejection_reason'] = str(error)
        return out
    out['validation'] = validate_path(g, path, raw, limits)
    out['offline_checks_passed'] = out['validation']['passed']
    if not out['offline_checks_passed']:
        out['rejection_reason'] = 'retimed_path_validation_failed'
        return out
    out['trajectory'] = dict(schema='offline_joint_trajectory_preview_v1', **no_execution(),
                             joint_names=g.joint_names, units='rad', interpolation='piecewise_quintic',
                             original_policy_duration_s=len(actions)*limits.period_s,
                             retimed_duration_s=path['duration_s'], policy_timing_preserved=False,
                             segments=path['segments'], points=[dict(time_from_start_s=float(t), positions=p.tolist(),
                                 velocities=v.tolist(), accelerations=a.tolist()) for t, p, v, a in
                                 zip(path['times_s'], path['positions'], path['velocities'], path['accelerations'])])
    return out
