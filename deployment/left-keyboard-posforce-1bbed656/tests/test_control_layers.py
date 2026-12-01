"""Offline checks for each control boundary and one W through to a fake CAN acknowledgement."""
from pathlib import Path
import sys
import time
import types
import unittest
from unittest.mock import patch

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "collection"), str(ROOT / "nodes/dora-openarm-keyboard/src")]
from cartesian_line import approach_direction, line_waypoint
from joint_reference import next_joint_reference
from keyboard_targets import CartesianTarget
from left_ik import solve_waypoint


class ControlLayerTests(unittest.TestCase):
    def test_goal(self):
        pose = [0., 0., 0., 1., 0., 0., 0., .3]
        goal = CartesianTarget(pose, approach_direction("3,4,0"))
        for key in ("w", "g", "w"):
            goal.apply(key, pose, .01, (0., .8))
        np.testing.assert_allclose(goal.pose, [.012, .016, 0., 1., 0., 0., 0., .25])
        np.testing.assert_array_equal(goal.line_start, pose[:3])
        self.assertEqual(pose[7], .3)

    def test_trajectory(self):
        for lateral, along in [(0., .004), (.0008, .0036), (.003, .003)]:
            with self.subTest(lateral=lateral):
                waypoint, deviation = line_waypoint([0.,0.,0.], [.01,0.,0.], [.003,lateral,0.])
                np.testing.assert_allclose(waypoint, [along, 0., 0.])
                self.assertAlmostEqual(deviation, lateral)

    def test_rotation_keys_use_reference_axes_and_keep_measured_xyz_and_jaw_goal(self):
        from scipy.spatial.transform import Rotation
        from keyboard_targets import ROTATION_KEYS

        orientation = Rotation.from_euler("zyx", [70., -20., 15.], degrees=True)
        q = orientation.as_quat()
        measured = [.1, .2, .3, q[3], *q[:3], .3]
        for key, (axis, degrees) in ROTATION_KEYS.items():
            with self.subTest(key=key):
                goal = CartesianTarget(measured, approach_direction("1,0,0"))
                goal.apply("w", measured, .01, (0., .8))
                goal.apply("g", measured, .01, (0., .8))
                goal.apply(key, measured, .01, (0., .8))
                expected = Rotation.from_rotvec(np.eye(3)[axis] * np.deg2rad(degrees)) * orientation
                wxyz = goal.pose[3:7]
                actual = Rotation.from_quat([*wxyz[1:], wxyz[0]])
                np.testing.assert_allclose(actual.as_matrix(), expected.as_matrix(), atol=1e-14)
                np.testing.assert_array_equal(goal.pose[:3], measured[:3])
                self.assertAlmostEqual(np.linalg.norm(wxyz), 1.)
                self.assertAlmostEqual(goal.pose[7], .25)
                self.assertIsNone(goal.line_start)
                self.assertIsNone(goal.line_key)

    def test_xy_keyboard_controls_reach_ik_and_joint_mode_still_routes_i_to_jaw(self):
        import test_native_pipeline as native

        q, pose = list(native.Q), list(native.POSE)
        q[7] = pose[7] = .3
        node = native.Node([native.session(captured_qpos=q), native.event("captured_pose", "pose", pose),
                            native.event("initial_pose", "pose", pose), native.event("current_position", "qpos", q)])
        for key in "uoik":
            node.script += [native.key(key), native.echo_ik(node), lambda k=key: native.release(k)]
        node.script += [native.key("0", 4), native.key("i")]
        with native.loaded("collection/keyboard.py", node) as keyboard:
            keyboard.main()
        targets = node.sent("target_right")
        self.assertEqual(len(targets), 4)
        self.assertEqual(len(node.sent("move_position_right")), 4)
        for (_, value, _), axis, sign in zip(targets, (0, 0, 1, 1), (1, -1, 1, -1)):
            expected = np.zeros(4)
            expected[0] = np.cos(np.deg2rad(2.5))
            expected[axis+1] = sign * np.sin(np.deg2rad(2.5))
            np.testing.assert_allclose(value[0]["pose"][3:7], expected, atol=1e-12)
        jaw = node.sent("jaw_target")
        self.assertEqual(len(jaw), 1)
        self.assertAlmostEqual(jaw[0][1][0], q[7] + np.deg2rad(.5))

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

    def test_pipeline(self):
        import pyarrow as pa
        import test_native_pipeline as native
        from test_left_collection import Bus, event, module, target_limits
        from test_collection_owner import advance_to_active, collection_owner, queued_command_clock

        kin_module = native.fake_kinematics()
        with patch.dict(sys.modules, {"openarm_control": kin_module, "dora": types.ModuleType("dora")}):
            ik = module("integration_ik", "collection/ik.py")
            sm = module("integration_smoother", "collection/smoother.py")
        with collection_owner() as owner:
            advance_to_active(owner)
            arm = owner.arm
            q = arm.physical_target.copy()
            pose = [*native.POSE[:7], q[7]]
            meta = dict(start_epoch=arm.epoch, sample_time_ns=time.time_ns())
            state = dict(phase="active", start_epoch=arm.epoch, captured_qpos=q.tolist())
            session = event("session", pa.array([state]))
            measured = sm.build_qpos_output(q)
            keyboard = native.Node([
                native.session(epoch=arm.epoch, captured_qpos=q), native.event("captured_pose", "pose", pose, meta),
                native.event("initial_pose", "pose", pose, meta), native.event("current_position", "qpos", q, meta),
                native.key("w"),
            ])
            kin = kin_module.Kinematics(None)
            # A simple linear model lets this test observe any change in the waypoint in the joint output.
            def solve():
                result = np.r_[np.zeros(8), q]
                result[8] += kin.target[0] - pose[0]
                result[15] = kin.gripper
                return result
            kin.solve = solve

            def reply_to_keyboard():
                _, payload, goal_meta = keyboard.sent("target_right")[-1]
                self.assertAlmostEqual(payload[0]["pose"][0], pose[0] + .01, places=6)
                bus = Bus([session, event("position_left", measured, **meta),
                           event("target_left", pa.array(payload), **goal_meta)])
                ik.run(bus, lambda capture, limits: kin, target_limits())
                port, solved, solved_meta = bus.outputs[-1]
                self.assertEqual(port, "position_left")
                self.assertAlmostEqual(kin.target[0], pose[0] + .001, places=6)
                return native.event("ik_position_right", "qpos", sm.extract_qpos(solved), solved_meta)

            keyboard.script.append(reply_to_keyboard)
            with patch.dict("os.environ", OPENARM_APPROACH_DIRECTION="1,0,0"), native.loaded("collection/keyboard.py", keyboard) as kb:
                kb.main()
            _, target, target_meta = keyboard.sent("move_position_right")[-1]
            bus = Bus([session, event("current_position", measured, **meta),
                       event("target_position", pa.array(target), **target_meta), event("tick", None)])
            sm.run(bus, target_limits())
            port, packet, packet_meta = bus.outputs[-1]
            self.assertEqual(port, "move_position_right")
            command = sm.extract_qpos(packet)
            self.assertGreater(command[0], q[0])
            self.assertLess(command[0], target[0]["qpos"][0])
            self.assertEqual(packet_meta["target_seq"], target_meta["command_seq"])
            count = len(owner.can.packets)
            with queued_command_clock(arm, .02), patch.object(owner.session, "emit") as emit:
                owner.session.handle("move_position", command, packet_meta)
                ack, payload, ack_meta = emit.call_args.args
            self.assertEqual((ack, ack_meta["accepted"]), ("dispatch_ack", True))
            self.assertEqual(len(owner.can.packets), count + 1)
            np.testing.assert_array_equal(payload["qpos"], command)
