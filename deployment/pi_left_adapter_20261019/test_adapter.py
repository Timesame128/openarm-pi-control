"""Numerical checks run in Ubuntu system Python; no robot / network access."""
import json
from pathlib import Path
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from adapter import (Calibration, LeftArmModel, ShadowLimits, analyze_chunk,
                     libero_delta_target, transform)


class AdapterTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = LeftArmModel.load()
        cls.template = json.loads(Path(__file__).with_name('calibration.template.json').read_text())

    def test_zero_pose_known_geometry(self):
        pose = self.model.fk(np.zeros(7))
        np.testing.assert_allclose(pose[:3, 3], [-.00143, .1225, -.574], atol=1e-10)
        np.testing.assert_allclose(pose[:3, :3], [[0, 0, 1], [0, 1, 0], [-1, 0, 0]], atol=1e-10)

    def test_fk_against_kdl_independent_engine(self):
        import PyKDL as kdl
        chain = kdl.Chain()
        for fixed, axis in self.model.specs:
            rotation = kdl.Rotation(*fixed[:3, :3].flatten().tolist())
            position = kdl.Vector(*fixed[:3, 3])
            joint = (kdl.Joint(position, kdl.Vector(*(fixed[:3, :3] @ axis)), kdl.Joint.RotAxis)
                     if axis is not None else kdl.Joint(kdl.Joint.Fixed))
            chain.addSegment(kdl.Segment(joint, kdl.Frame(rotation, position)))
        solver = kdl.ChainFkSolverPos_recursive(chain)
        rng = np.random.default_rng(42)
        for _ in range(30):
            q = rng.uniform(self.model.lower + .05, self.model.upper - .05)
            array, output = kdl.JntArray(7), kdl.Frame()
            for i, value in enumerate(q): array[i] = value
            self.assertEqual(solver.JntToCart(array, output), 0)
            result = np.eye(4)
            result[:3, 3] = [output.p[i] for i in range(3)]
            result[:3, :3] = [[output.M[i, j] for j in range(3)] for i in range(3)]
            np.testing.assert_allclose(self.model.fk(q), result, atol=1e-11)

    def test_jacobian_against_finite_difference(self):
        q = np.array([-.2, -.6, .15, .8, -.2, .1, .1])
        pose, jac = self.model.fk_jacobian(q)
        for i in range(7):
            next_q = q.copy()
            next_q[i] += 1e-7
            next_pose = self.model.fk(next_q)
            numeric = np.r_[(next_pose[:3, 3] - pose[:3, 3]) / 1e-7,
                             Rotation.from_matrix(next_pose[:3, :3] @ pose[:3, :3].T).as_rotvec() / 1e-7]
            np.testing.assert_allclose(numeric, jac[:, i], atol=1e-7)

    def test_local_ik_roundtrip(self):
        rng = np.random.default_rng(7)
        for _ in range(12):
            target_q = rng.uniform(self.model.lower + .3, self.model.upper - .3)
            seed = target_q + rng.uniform(-.02, .02, 7)
            solution = self.model.ik(self.model.fk(target_q), seed, .06)
            self.assertTrue(solution['reachable_within_bounds'], solution)
            self.assertLess(solution['position_error_m'], 5e-5)

    def test_unreachable_and_rate_limited_targets_rejected(self):
        q = np.array([-.2, -.6, .15, .8, -.2, .1, .1])
        target = self.model.fk(q)
        target[0, 3] += 5.
        result = self.model.ik(target, q, .0005)
        self.assertFalse(result['reachable_within_bounds'])
        self.assertLessEqual(np.max(np.abs(np.array(result['q_rad']) - q)), .000500001)

    def test_delta_scaling_rotation_side_and_input_clipping(self):
        pose = np.eye(4)
        pose[:3, :3] = Rotation.from_euler('x', .7).as_matrix()
        target = libero_delta_target(pose, [2, -2, .5, 0, 0, 1, -1])
        np.testing.assert_allclose(target[:3, 3], [.05, -.05, .025], atol=1e-12)
        np.testing.assert_allclose(target[:3, :3], Rotation.from_euler('z', .5).as_matrix() @ pose[:3, :3])

    def test_strict_mode_refuses_unverified_calibration(self):
        with self.assertRaises(ValueError): Calibration(self.template)
        with self.assertRaises(ValueError): transform(np.diag([-1, 1, 1, 1]))
        with self.assertRaises(ValueError): self.model.fk([float('nan')] * 7)

    def test_state_frames_and_signed_virtual_fingers(self):
        data = dict(self.template)
        first, second = np.eye(4), np.eye(4)
        first[:3, :3] = Rotation.from_euler('z', .8).as_matrix()
        first[:3, 3] = [.1, .2, .3]
        second[:3, :3] = Rotation.from_euler('x', -.3).as_matrix()
        data.update(arm_zero_and_direction_verified=True, frame_alignment_verified=True,
                    policy_from_arm_base_matrix=first.tolist(), openarm_tcp_to_policy_eef_matrix=second.tolist(),
                    gripper_aperture_verified=True,
                    gripper_samples=[{'motor_rad': -.5, 'aperture_m': 0.},
                                     {'motor_rad': 0., 'aperture_m': .03},
                                     {'motor_rad': .5, 'aperture_m': .06}])
        calibration = Calibration(data)
        raw = [-.2, -.6, .15, .8, -.2, .1, .1, 0.]
        state, info = calibration.state(self.model, raw)
        expected = first @ self.model.fk(raw[:7]) @ second
        np.testing.assert_allclose(state[:3], expected[:3, 3])
        np.testing.assert_allclose(Rotation.from_rotvec(state[3:6]).as_matrix(), expected[:3, :3])
        np.testing.assert_allclose(state[6:], [.02, -.02])
        self.assertTrue(info['fully_calibrated'])
        with self.assertRaises(ValueError): calibration.state(self.model, raw[:7] + [1.])

    def test_zero_chunk_holds_gripper_and_respects_contract(self):
        calibration = Calibration(self.template, diagnostic=True)
        raw = [-.2, -.6, .15, .8, -.2, .1, .1, .104]
        result = analyze_chunk(self.model, calibration, raw, np.zeros((10, 7)))
        self.assertTrue(result['all_steps_kinematically_accepted'])
        self.assertFalse(result['execution_eligible'])
        np.testing.assert_allclose(result['candidate_motor_rad'], np.tile(raw, (10, 1)), atol=1e-8)
        bad = analyze_chunk(self.model, calibration, raw, np.ones((10, 7)),
                            ShadowLimits(attenuation=1.))
        self.assertFalse(bad['all_steps_kinematically_accepted'])
        self.assertEqual(bad['candidate_motor_rad'], [])
        with self.assertRaises(ValueError): analyze_chunk(self.model, calibration, raw, np.zeros((9, 7)))


if __name__ == '__main__': unittest.main(verbosity=2)
