import os
from pathlib import Path
import sys
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "collection"))
from pi05_kinematics import Pi05Kinematics, gripper_label


def transform(translation, euler):
    m = np.eye(4)
    m[:3, 3] = translation
    m[:3, :3] = Rotation.from_euler("xyz", euler).as_matrix()
    return m


class Model:
    def fk(self, q):
        return transform(q[:3], q[3:6])


class Calibration:
    policy_from_base = transform([.06, .15, .9], [.09, -.16, .2])
    tcp_to_eef = transform([.05, .01, .02], [3.0, .11, -.2])
    mapping = type("Mapping", (), {"closed": .024986648355840302, "open": .7814526588845663})()

    def arm_q(self, raw):
        return raw[:7] * [1, -1, 1, 1, -1, 1, -1] + [.01, 0., 0., .02, 0., 0., 0.]

    def state(self, model, raw):
        self.last_raw = raw.copy()
        pose = self.policy_from_base @ model.fk(self.arm_q(raw)) @ self.tcp_to_eef
        return np.r_[pose[:3, 3], [3.16, .1, -.15], [.04 * raw[7], -.04 * raw[7]]], {}


def decode(current, action):
    target = current.copy()
    target[:3, 3] += action[:3] * .05
    target[:3, :3] = Rotation.from_rotvec(action[3:6] * .5).as_matrix() @ current[:3, :3]
    return target


class PolicyKinematicsTests(unittest.TestCase):
    def setUp(self):
        self.q = np.array([.1, .04, .15, .4, .23, .3, .07, .35])
        self.offset = np.array([.01, -.02, 0., .03, .01, 0., .04, -.05])
        self.cal = Calibration()
        self.k = Pi05Kinematics(Model(), self.cal, decode, surface_height_m=.165, joint_offsets=self.offset)

    def test_state_reuses_chart_and_fingers_and_translates_height_once(self):
        state = self.k.state(self.q)
        self.assertEqual(state.dtype, np.float32)
        np.testing.assert_allclose(self.cal.last_raw, self.q + self.offset)
        np.testing.assert_allclose(state[:3], self.k.pose(self.q)[:3, 3])
        np.testing.assert_allclose(state[3:], [3.16, .1, -.15, .012, -.012])

    def test_registered_target_roundtrip_and_world_left_rotation(self):
        target = self.q + [.006, -.004, .003, .04, -.06, .02, -.05, .002]
        a = self.k.action(self.q, target, previous_jaw_target=self.q[7])
        self.assertEqual(a.shape, (7,))
        self.assertEqual(a.dtype, np.float32)
        np.testing.assert_allclose(self.k.reconstruct_pose(self.q, a), self.k.pose(target), atol=3e-8)
        self.assertEqual(a[6], -1)
        base = self.k.pose(self.q)
        np.testing.assert_allclose(self.k.action(self.q, self.q, jaw_intent="hold"), 0, atol=1e-14)
        # Changing the surface translates both poses; it cannot change an action.
        other = Pi05Kinematics(Model(), self.cal, decode, surface_height_m=0., joint_offsets=self.offset)
        np.testing.assert_array_equal(a, other.action(self.q, target, jaw_intent="open"))
        self.assertAlmostEqual(other.pose(self.q)[2, 3] - base[2, 3], .165)

    def test_jaw_uses_command_history_not_contact_error(self):
        next_q = self.q.copy()
        next_q[7] = .12  # Measured jaw .35 is being held against an object.
        self.assertEqual(self.k.action(self.q, next_q, previous_jaw_target=.12)[6], 0)
        self.assertEqual(self.k.action(self.q, next_q, previous_jaw_target=.12, jaw_intent="close")[6], 1)
        self.assertEqual(gripper_label(.115, previous_jaw_target=.12), 1)
        self.assertEqual(gripper_label(.125, previous_jaw_target=.12), -1)
        with self.assertRaisesRegex(ValueError, "previous"):
            self.k.action(self.q, next_q)

    def test_reject_out_of_range_and_restore_only_float32_stroke_endpoint(self):
        target = self.q.copy()
        target[0] += .2
        with self.assertRaisesRegex(ValueError, "action range"):
            self.k.action(self.q, target, jaw_intent="hold")
        self.q[7] = np.float32(self.cal.mapping.closed - self.offset[7])
        self.assertEqual(self.k.raw_motor(self.q)[7], self.cal.mapping.closed)
        self.q[7] -= .0001
        self.assertLess(self.k.raw_motor(self.q)[7], self.cal.mapping.closed)


@unittest.skipUnless(os.environ.get("OPENARM_PI05_RUNTIME"), "requires installed policy geometry and calibration")
class DeployedPolicyKinematicsTests(unittest.TestCase):
    def test_real_capture_state_calibration_and_native_osc_roundtrip(self):
        k = Pi05Kinematics.from_runtime(os.environ["OPENARM_PI05_RUNTIME"])
        q = np.array([.0551232, .0001907, -.0928893, .2885863, -1.1072328, .0806821, .0940337, .2462425])
        expected = [.06074106, .17792720, .84426182, 2.57307269, 1.79205714, .34539785,
                    .01212693, -.01212693]
        np.testing.assert_allclose(k.state(q), expected, atol=8e-8)
        ref = q + [.004, -.003, .006, .002, -.002, .002, -.002, -.001]
        a = k.action(q, ref, previous_jaw_target=q[7])
        np.testing.assert_allclose(k.reconstruct_pose(q, a), k.pose(ref), atol=1e-8)
        self.assertEqual(a[6], 1.)
        with self.assertRaisesRegex(ValueError, "downward"):
            k.state([0, 0, 0, 1.77, 0, 0, 0, .4])


if __name__ == "__main__":
    unittest.main()
