"""Offline checks for IK and joint references."""
from pathlib import Path
import sys
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "collection"))
from joint_reference import next_joint_reference
from left_ik import solve_waypoint


class ControlLayerTests(unittest.TestCase):
    def test_kinematics(self):
        from test_native_pipeline import fake_kinematics
        kin = fake_kinematics().Kinematics(None)
        measured = np.array([.1,-.1,0.,.5,0.,0.,0.,.2])
        waypoint = np.array([.301,.1,.2,1.,0.,0.,0.])
        left = solve_waypoint(kin, measured, waypoint, .25)
        np.testing.assert_array_equal(kin.target, waypoint)
        np.testing.assert_allclose(left, [.101,-.1,0.,.5,0.,0.,0.,.25])
        kin.solve = lambda: None
        self.assertIsNone(solve_waypoint(kin, measured, waypoint, .25))

    def test_joint_reference(self):
        held = np.zeros(8)
        requested = np.zeros(8)
        requested[0] = .1
        velocity = np.zeros(8)
        position, speed = next_joint_reference(held, requested, held, velocity,
                                                np.ones(8), np.ones(8), .02)
        self.assertAlmostEqual(speed[0], .02)
        self.assertAlmostEqual(position[0], .0004)
        np.testing.assert_array_equal(held, np.zeros(8))
        np.testing.assert_array_equal(velocity, np.zeros(8))

    def test_vertical_joint_coordination(self):
        target = np.array([.015, -.002, 0., .03, 0., -.006, .012, .25])
        for sign in (-1., 1.):
            goal = target.copy()
            goal[:7] *= sign
            position = np.zeros(8)
            speed = np.zeros(8)
            for _ in range(20):
                previous = position.copy()
                position, speed = next_joint_reference(previous, goal, previous, speed,
                                                        np.ones(8), np.ones(8), .02,
                                                        vertical_line=True)
                np.testing.assert_allclose(position[:7], goal[:7] * position[3] / goal[3],
                                           atol=1e-12)
            np.testing.assert_allclose(position[:7], goal[:7])
