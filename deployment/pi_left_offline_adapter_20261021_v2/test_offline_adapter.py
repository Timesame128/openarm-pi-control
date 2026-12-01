"""Numerical/safety regressions on CPU; no devices and no network access."""
from dataclasses import replace
import json
import os
from pathlib import Path
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from offline_adapter import Geometry, Limits, check_freshness, finite, plan_chunk, quintic_path
from review import virtual_actions


class AdapterTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.g = Geometry(Path(os.environ['OPENARM_OFFLINE_ROOT']), Path(os.environ['OPENARM_OFFLINE_GEOMETRY']))
        cls.raw = np.array([0., -.35, 0., .7, 0., -.35, 0., cls.g.gripper.open])

    def test_fk_agrees_with_independent_mujoco_over_joint_range(self):
        rng = np.random.default_rng(781)
        for _ in range(40):
            q = rng.uniform(self.g.model.lower, self.g.model.upper)
            e = self.g.independent_fk_error(q, float(rng.uniform(self.g.gripper.closed, self.g.gripper.open)))
            self.assertLess(e['position_m'], 1e-9)
            self.assertLess(e['rotation_rad'], 1e-9)

    def test_reach_certificate_is_valid_for_random_fk_and_detects_outside(self):
        rng = np.random.default_rng(518)
        for _ in range(200):
            q = rng.uniform(self.g.model.lower, self.g.model.upper)
            c = self.g.reach_certificate(self.g.model.fk(q))
            self.assertLessEqual(c['target_distance_m'], c['outer_radius_m']+1e-10)
            self.assertLessEqual(c['orientation_conditioned_wrist_distance_m'], c['wrist_outer_radius_m']+1e-10)
        pose = np.eye(4)
        pose[:3, 3] = self.g.reach_anchor+[0, 0, -(self.g.outer_radius+.001)]
        self.assertAlmostEqual(self.g.reach_certificate(pose)['outside_distance_m'], .001)

    def test_action_world_rotation_is_left_multiplication(self):
        from adapter import libero_delta_target
        p = np.eye(4)
        p[:3, :3] = Rotation.from_euler('x', .6).as_matrix()
        a = np.zeros(7)
        a[4] = .4
        actual = libero_delta_target(p, a)
        expected = Rotation.from_euler('y', .2).as_matrix()@p[:3, :3]
        np.testing.assert_allclose(actual[:3, :3], expected, atol=1e-12)
        self.assertGreater(np.linalg.norm(expected-p[:3, :3]@Rotation.from_euler('y', .2).as_matrix()), .1)

    def test_gripper_sign_bounds_and_no_time_scaling_amplification(self):
        q = (self.g.gripper.closed+self.g.gripper.open)/2
        self.assertLess(self.g.gripper.next_target(q, 1)['motor_rad'], q)
        self.assertGreater(self.g.gripper.next_target(q, -1)['motor_rad'], q)
        self.assertEqual(self.g.gripper.next_target(q, 0)['motor_rad'], q)
        self.assertEqual(self.g.gripper.next_target(self.g.gripper.closed, 1)['motor_rad'], self.g.gripper.closed)
        self.assertEqual(self.g.gripper.next_target(self.g.gripper.open, -1)['motor_rad'], self.g.gripper.open)
        with self.assertRaises(ValueError):
            self.g.gripper.next_target(q, 1, observation_age_s=.201)

    def test_quintic_analytic_bounds_and_dense_independent_derivative_samples(self):
        limits = Limits()
        v, a = np.repeat(.01, 8), np.repeat(.02, 8)
        path = quintic_path([np.zeros(8), np.repeat(.04, 8), np.zeros(8)], v, a, limits)
        self.assertGreater(path['duration_s'], 10.)
        for segment in path['segments']:
            t = segment['duration_s']
            u = np.linspace(0, 1, 2001)
            self.assertLessEqual(np.max(np.abs((30*u**2-60*u**3+30*u**4)*.04/t)), .01+1e-12)
            self.assertLessEqual(np.max(np.abs((60*u-180*u**2+120*u**3)*.04/t**2)), .02+1e-12)
        np.testing.assert_allclose(path['positions'][-1], 0, atol=1e-12)
        np.testing.assert_allclose(path['velocities'][[0, -1]], 0, atol=1e-12)
        np.testing.assert_allclose(path['accelerations'][[0, -1]], 0, atol=1e-12)

    def test_old_observations_and_future_timestamps_are_rejected(self):
        self.assertTrue(check_freshness(1_000_000_000, 1_050_000_000, 1_100_000_000)['passed'])
        self.assertFalse(check_freshness(1_000_000_000, 1_050_000_000, 3_300_000_000)['passed'])
        self.assertFalse(check_freshness(2_000_000_000, 1_050_000_000, 3_300_000_000)['passed'])
        with self.assertRaises(ValueError):
            check_freshness(1_000_000_000, 1_050_000_000, 1_100_000_000, 1.)

    def test_bad_inputs_and_relaxed_pose_tolerances_rejected(self):
        for actions in (np.zeros((10, 8)), np.full((10, 7), np.nan), np.full((10, 7), np.inf)):
            with self.assertRaises(ValueError):
                plan_chunk(self.g, self.raw, actions)
        with self.assertRaises(ValueError):
            replace(Limits(), position_tolerance_m=.001).validate()

    def test_impossible_chunk_discards_entire_candidate(self):
        q = np.zeros(7)
        raw = np.r_[q, self.g.gripper.open]
        actions = np.zeros((10, 7))
        actions[0, 2] = -1.
        out = plan_chunk(self.g, raw, actions)
        self.assertFalse(out['all_targets_reached'])
        self.assertIsNone(out['trajectory'])
        self.assertEqual(out['rejection_reason'], 'outside_certified_outer_reach')
        self.assertEqual(len(out['steps']), 10)

    def test_reachable_round_trip_produces_only_offline_preview(self):
        out = plan_chunk(self.g, self.raw, virtual_actions(self.g, self.raw))
        self.assertTrue(out['offline_checks_passed'], out.get('validation', out['steps']))
        self.assertFalse(out['execution_eligible'])
        self.assertEqual(out['actions_executed'], 0)
        preview = out['trajectory']
        self.assertEqual(len(preview['joint_names']), 8)
        self.assertGreater(preview['retimed_duration_s'], preview['original_policy_duration_s'])
        self.assertFalse(preview['policy_timing_preserved'])

    def test_collision_failure_cannot_release_trajectory(self):
        out = plan_chunk(self.g, self.raw, np.zeros((10, 7)), replace(Limits(), table_clearance_m=.8))
        self.assertTrue(out['all_targets_reached'])
        self.assertFalse(out['offline_checks_passed'])
        self.assertIsNone(out['trajectory'])
        self.assertFalse(out['validation']['checks']['sampled_official_self_and_table_collision'])

    def test_late_failure_discards_previously_valid_prefix(self):
        raw = np.r_[np.zeros(7), self.g.gripper.open]
        actions = np.zeros((10, 7))
        actions[5, 2] = -1.
        out = plan_chunk(self.g, raw, actions)
        self.assertTrue(all(s['accepted'] for s in out['steps'][:5]))
        self.assertFalse(out['steps'][5]['accepted'])
        self.assertIsNone(out['trajectory'])

    def test_duration_cap_blocks_preview_instead_of_increasing_speed(self):
        out = plan_chunk(self.g, self.raw, virtual_actions(self.g, self.raw), replace(Limits(), max_duration_s=.1))
        self.assertTrue(out['all_targets_reached'])
        self.assertIsNone(out['trajectory'])
        self.assertIn('duration cap', out['rejection_reason'])

    def test_below_table_mesh_is_detected_with_default_clearance(self):
        original = self.g.task_from_base.copy()
        try:
            self.g.task_from_base[2, 3] -= .4
            collision = self.g.collision(self.raw[:7], self.raw[7], Limits())
            self.assertLess(collision['table_minimum_height_m'], 0)
            self.assertFalse(collision['passed'])
        finally:
            self.g.task_from_base[:] = original

    def test_position_grid_diagnostic_is_not_a_motor_frame(self):
        out = plan_chunk(self.g, self.raw, virtual_actions(self.g, self.raw))
        q = out['validation']['position_encoding_diagnostic']
        self.assertAlmostEqual(q['position_quantum_rad'], 25/65535)
        self.assertLessEqual(q['maximum_round_down_position_error_rad'], 25/65535+1e-10)
        self.assertFalse(q['motor_command_frame_generated'])


if __name__ == '__main__':
    unittest.main(verbosity=2)
