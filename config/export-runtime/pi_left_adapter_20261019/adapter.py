"""Geometry / LIBERO action conversion only. No CAN or ROS command API.

Pose convention: T_A_B maps coordinates from frame B into A. Units m, rad.
An explicit diagnostic mode can use provisional frames and a held finger state;
it cannot mark a result calibrated or produce a hardware execution contract.
"""
from dataclasses import dataclass
from pathlib import Path
import hashlib
import json
from xml.etree import ElementTree as ET

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

JOINTS = [f'openarm_left_joint{i}' for i in range(1, 8)]
BASE = 'openarm_left_base_link'
TCP = 'openarm_left_grasp_frame'


def vector(value, size):
    result = np.asarray(value, dtype=float)
    if result.shape != (size,) or not np.isfinite(result).all():
        raise ValueError(f'Expected {size} finite values')
    return result


def transform(value):
    matrix = np.asarray(value, dtype=float)
    if matrix.shape != (4, 4) or not np.isfinite(matrix).all():
        raise ValueError('Expected finite 4x4 rigid transform')
    if (not np.allclose(matrix[3], [0, 0, 0, 1], atol=1e-9)
            or not np.allclose(matrix[:3, :3].T @ matrix[:3, :3], np.eye(3), atol=1e-7)
            or not np.isclose(np.linalg.det(matrix[:3, :3]), 1, atol=1e-7)):
        raise ValueError('Transform is not a proper rigid transform')
    return matrix.copy()


def origin(element):
    result = np.eye(4)
    if element is not None:
        result[:3, 3] = vector([float(x) for x in element.get('xyz', '0 0 0').split()], 3)
        rpy = vector([float(x) for x in element.get('rpy', '0 0 0').split()], 3)
        result[:3, :3] = Rotation.from_euler('xyz', rpy).as_matrix()
    return result


class LeftArmModel:
    def __init__(self, xml):
        root = ET.fromstring(xml)
        if root.findall('ros2_control') or any('right' in j.get('name', '') for j in root.findall('joint')):
            raise ValueError('Expected left-only geometry without a hardware component')
        parents = {j.find('child').get('link'): j for j in root.findall('joint')}
        chain, link = [], TCP
        while link != BASE:
            if link not in parents or len(chain) > 32:
                raise ValueError(f'Cannot find unique chain from {BASE} to {TCP}')
            joint = parents[link]
            chain.append(joint)
            link = joint.find('parent').get('link')
        self.chain = list(reversed(chain))
        movable = [j for j in self.chain if j.get('type') != 'fixed']
        if [j.get('name') for j in movable] != JOINTS or any(j.get('type') != 'revolute' for j in movable):
            raise ValueError('Expected exactly the seven official revolute left arm joints')
        self.lower = np.array([float(j.find('limit').get('lower')) for j in movable])
        self.upper = np.array([float(j.find('limit').get('upper')) for j in movable])
        self.specs = []
        for j in self.chain:
            axis = None
            if j.get('type') == 'revolute':
                axis = vector([float(x) for x in j.find('axis').get('xyz').split()], 3)
                if not np.isclose(np.linalg.norm(axis), 1): raise ValueError('Non-unit joint axis')
            self.specs.append((origin(j.find('origin')), axis))
        self.urdf_sha256 = hashlib.sha256(xml.encode()).hexdigest()

    @classmethod
    def load(cls, source=None):
        import xacro
        source = source or Path(__file__).with_name('left_arm_tcp.urdf.xacro')
        return cls(xacro.process_file(str(source)).toxml())

    def check_q(self, q):
        q = vector(q, 7)
        if np.any(q < self.lower - 1e-8) or np.any(q > self.upper + 1e-8):
            raise ValueError('Joint position outside official URDF limits')
        return q

    def fk_jacobian(self, q):
        q = self.check_q(q)
        pose, origins, axes, index = np.eye(4), [], [], 0
        for fixed, axis in self.specs:
            pose = pose @ fixed
            if axis is not None:
                origins.append(pose[:3, 3].copy())
                axes.append(pose[:3, :3] @ axis)
                move = np.eye(4)
                move[:3, :3] = Rotation.from_rotvec(axis * q[index]).as_matrix()
                pose = pose @ move
                index += 1
        jacobian = np.column_stack([np.r_[np.cross(a, pose[:3, 3] - p), a]
                                    for p, a in zip(origins, axes)])
        return pose, jacobian

    def fk(self, q):
        return self.fk_jacobian(q)[0]

    def ik(self, target, seed, step_bound_rad=None):
        target, seed = transform(target), self.check_q(seed)
        lo, hi = self.lower.copy(), self.upper.copy()
        if step_bound_rad is not None:
            if not np.isfinite(step_bound_rad) or step_bound_rad <= 0:
                raise ValueError('step_bound_rad must be positive')
            lo, hi = np.maximum(lo, seed - step_bound_rad), np.minimum(hi, seed + step_bound_rad)

        def residual(q):
            pose = self.fk(q)
            position = pose[:3, 3] - target[:3, 3]
            rotation = Rotation.from_matrix(target[:3, :3] @ pose[:3, :3].T).as_rotvec()
            return np.r_[position, .15 * rotation, 1e-5 * (q - seed)]

        solution = least_squares(residual, seed, bounds=(lo, hi), max_nfev=150,
                                 ftol=1e-11, xtol=1e-11, gtol=1e-12)
        actual = self.fk(solution.x)
        position_error = float(np.linalg.norm(actual[:3, 3] - target[:3, 3]))
        rotation_error = float(np.linalg.norm(Rotation.from_matrix(target[:3, :3] @ actual[:3, :3].T).as_rotvec()))
        return {'reachable_within_bounds': bool(position_error <= 5e-5 and rotation_error <= 2e-4),
                'q_rad': solution.x.tolist(), 'position_error_m': position_error,
                'rotation_error_rad': rotation_error, 'solver_success': bool(solution.success)}


class Calibration:
    def __init__(self, data, diagnostic=False):
        if data.get('schema') != 'openarm_left_pi_calibration_v1' or data.get('arm_side') != 'left':
            raise ValueError('Invalid calibration identity')
        if data.get('joint_names') != JOINTS: raise ValueError('Invalid calibration joint order')
        self.sign = vector(data['motor_sign'], 7)
        if not np.isin(self.sign, [-1, 1]).all(): raise ValueError('Motor signs must be +/-1')
        self.offset = vector(data['motor_offset_rad'], 7)
        self.pending = []
        if data.get('arm_zero_and_direction_verified') is not True:
            self.pending.append('arm_zero_and_direction')
        frame_a, frame_b = data.get('policy_from_arm_base_matrix'), data.get('openarm_tcp_to_policy_eef_matrix')
        if frame_a is None or frame_b is None or data.get('frame_alignment_verified') is not True:
            self.pending.append('policy_world_and_tool_frame_alignment')
        self.policy_from_base = np.eye(4) if frame_a is None else transform(frame_a)
        self.tcp_to_eef = np.eye(4) if frame_b is None else transform(frame_b)
        samples = data.get('gripper_samples', [])
        self.gripper = None
        if samples:
            self.gripper = np.array([[s['motor_rad'], s['aperture_m']] for s in samples], dtype=float)
            if (self.gripper.shape[0] < 3 or not np.isfinite(self.gripper).all()
                    or np.any(np.diff(self.gripper[:, 0]) <= 0)
                    or np.any(self.gripper[:, 1] < 0)
                    or not (np.all(np.diff(self.gripper[:, 1]) > 0) or np.all(np.diff(self.gripper[:, 1]) < 0))):
                raise ValueError('Need >=3 strictly monotonic measured gripper samples')
        if self.gripper is None or data.get('gripper_aperture_verified') is not True:
            self.pending.append('measured_gripper_aperture')
        self.diagnostic = diagnostic
        if self.pending and not diagnostic:
            raise ValueError('Unverified calibration: ' + ', '.join(self.pending))

    def arm_q(self, raw):
        return self.sign * vector(raw, 8)[:7] + self.offset

    def raw_q(self, model_q):
        return (vector(model_q, 7) - self.offset) / self.sign

    def state(self, model, raw):
        raw = vector(raw, 8)
        pose = self.policy_from_base @ model.fk(self.arm_q(raw)) @ self.tcp_to_eef
        fingers = np.array([0., 0.])
        finger_source = 'EXPLICIT_DIAGNOSTIC_HELD_ZERO_NOT_MEASURED_APERTURE'
        if self.gripper is not None and 'measured_gripper_aperture' not in self.pending:
            if not self.gripper[0, 0] <= raw[7] <= self.gripper[-1, 0]:
                raise ValueError('Gripper feedback outside measured mapping; no extrapolation')
            width = np.interp(raw[7], self.gripper[:, 0], self.gripper[:, 1])
            low, high = self.gripper[:, 1].min(), self.gripper[:, 1].max()
            fraction = (width - low) / (high - low)
            # An explicit cross-embodiment aperture proxy, not actual Panda encoders.
            fingers = np.array([.04 * fraction, -.04 * fraction])
            finger_source = 'MEASURED_OPENARM_APERTURE_FRACTION_TO_VIRTUAL_PANDA_FINGERS'
        state = np.r_[pose[:3, 3], Rotation.from_matrix(pose[:3, :3]).as_rotvec(), fingers]
        return state, {'base_to_tcp_matrix': model.fk(self.arm_q(raw)).tolist(),
                       'policy_eef_matrix': pose.tolist(), 'finger_source': finger_source,
                       'pending_calibrations': self.pending, 'fully_calibrated': not self.pending}


def libero_delta_target(current, action, attenuation=1.):
    """robosuite 1.4.1 OSC_POSE: clip [-1,1], scale .05m/.5rad, left rotation.

    This is an ideal target calculation, not a simulation of OSC dynamics.
    Each new real execution step would have to use measured current pose again.
    """
    current, action = transform(current), vector(action, 7)
    if not np.isfinite(attenuation) or not 0 < attenuation <= 1:
        raise ValueError('attenuation must be in (0, 1]')
    target = current.copy()
    delta = np.clip(action[:6], -1., 1.) * np.array([.05] * 3 + [.5] * 3) * attenuation
    target[:3, 3] += delta[:3]
    target[:3, :3] = Rotation.from_rotvec(delta[3:]).as_matrix() @ current[:3, :3]
    return target


@dataclass(frozen=True)
class ShadowLimits:
    period_s: float = .05
    joint_speed_rad_s: float = np.deg2rad(1.)
    joint_envelope_rad: float = np.deg2rad(2.)
    attenuation: float = .01


def analyze_chunk(model, calibration, raw, actions, limits=ShadowLimits()):
    actions = np.asarray(actions, dtype=float)
    if actions.shape != (10, 7) or not np.isfinite(actions).all():
        raise ValueError('Expected finite 10x7 LIBERO actions')
    if (not all(np.isfinite(x) and x > 0 for x in
                [limits.period_s, limits.joint_speed_rad_s, limits.joint_envelope_rad])
            or not 0 < limits.attenuation <= 1):
        raise ValueError('Invalid shadow limits')
    raw = vector(raw, 8)
    anchor = model.check_q(calibration.arm_q(raw))
    q, steps, candidate = anchor.copy(), [], []
    all_accepted = True
    for i, action in enumerate(actions):
        current = calibration.policy_from_base @ model.fk(q) @ calibration.tcp_to_eef
        native = libero_delta_target(current, action)
        reduced = libero_delta_target(current, action, limits.attenuation)
        target = np.linalg.inv(calibration.policy_from_base) @ reduced @ np.linalg.inv(calibration.tcp_to_eef)
        solved = model.ik(target, q, limits.period_s * limits.joint_speed_rad_s)
        proposed = np.array(solved['q_rad'])
        reasons = []
        if not solved['reachable_within_bounds']: reasons.append('ik_target_not_reached_within_rate_limits')
        if np.any(np.abs(proposed - anchor) > limits.joint_envelope_rad + 1e-9):
            reasons.append('anchor_envelope_exceeded')
        if not all_accepted: reasons.append('previous_step_rejected_chunk_invalid')
        accepted = not reasons
        if accepted:
            q = proposed
            # Gripper is held deliberately; no guessed learned gripper command.
            candidate.append(np.r_[calibration.raw_q(q), raw[7]].tolist())
        else:
            all_accepted = False
        steps.append({'index': i, 'accepted': accepted, 'reasons': reasons,
                      'input_action': action.tolist(), 'component_clipped': bool(np.any(np.abs(action[:6]) > 1)),
                      'native_position_delta_m': (native[:3, 3] - current[:3, 3]).tolist(),
                      'attenuated_position_delta_m': (reduced[:3, 3] - current[:3, 3]).tolist(),
                      'gripper_intent': 'close' if action[6] > 0 else ('open' if action[6] < 0 else 'hold'),
                      'gripper_output': 'held_at_recorded_motor_position', **solved})
    # A rejected chunk exposes solver diagnostics, but never an executable prefix.
    if not all_accepted: candidate = []
    _, jac = model.fk_jacobian(anchor)
    return {'schema': 'openarm_left_pi_shadow_analysis_v1', 'hardware_control': False,
            'execution_eligible': False, 'actions_executed': 0,
            'collision_checked': False, 'gripper_command_mapping_verified': False,
            'pending_calibrations': calibration.pending,
            'all_steps_kinematically_accepted': all_accepted,
            'attenuation': limits.attenuation, 'period_s': limits.period_s,
            'joint_speed_rad_s': limits.joint_speed_rad_s,
            'joint_envelope_rad': limits.joint_envelope_rad,
            'anchor_model_rad': anchor.tolist(), 'jacobian_singular_values': np.linalg.svd(jac, compute_uv=False).tolist(),
            'joint_order': JOINTS + ['openarm_left_gripper_motor_joint'],
            'candidate_motor_rad': candidate, 'steps': steps}
