import unittest
import numpy as np
from scipy.spatial.transform import Rotation
from calibration import gripper_points, rigid_fit, check_measured_pose


class CalibrationTests(unittest.TestCase):
    def test_measurement_pose_is_not_silently_replaced_after_disconnect(self):
        check_measured_pose(.20962, .20962)
        check_measured_pose(.2093, .20962)
        with self.assertRaises(ValueError): check_measured_pose(.104, .20962)
        with self.assertRaises(ValueError): check_measured_pose(.20962, float('nan'))

    def test_known_rigid_transform_with_independent_holdouts(self):
        base = np.array([[0, 0, 0], [.2, 0, 0], [0, .2, 0], [.1, .1, .15]])
        validation = np.array([[.03, .04, .08], [.15, .03, .04]])
        r = Rotation.from_euler('xyz', [.2, -.1, .8]).as_matrix()
        t = np.array([.1, -.3, .9])
        result = rigid_fit(base, base @ r.T + t, validation, validation @ r.T + t)
        np.testing.assert_allclose(np.array(result['matrix'])[:3, :3], r, atol=1e-12)
        np.testing.assert_allclose(np.array(result['matrix'])[:3, 3], t, atol=1e-12)
        self.assertFalse(result['frame_alignment_verified'])

    def test_collinear_reused_and_inconsistent_measurements_rejected(self):
        a = np.array([[0, 0, 0], [.2, 0, 0], [0, .2, 0], [.1, .1, .15]])
        v = np.array([[.03, .04, .08]])
        with self.assertRaises(ValueError): rigid_fit(a, a, a[:1], a[:1])
        with self.assertRaises(ValueError): rigid_fit(a, a, v, v + .1)
        line = np.array([[0, 0, 0], [.1, 0, 0], [.2, 0, 0], [.3, 0, 0]])
        with self.assertRaises(ValueError): rigid_fit(line, line, v, v)

    @staticmethod
    def point(q, width, approximate=False):
        return {'schema': 'openarm_left_physical_measurement_v1', 'feedback_stable': True,
                'hardware_control': False, 'motor_median_rad': [0] * 7 + [q],
                'measurement': {'surface': 'minimum_inner_contact_surfaces', 'aperture_mm': width,
                                'approximate': approximate, 'uncertainty_mm': .5}}

    def test_gripper_monotonic_and_uncertainty_checks(self):
        records = [self.point(.1, 16), self.point(.2, 24), self.point(.3, 31)]
        table = gripper_points(records)
        self.assertAlmostEqual(table[0]['aperture_m'], .016)
        records[1]['measurement']['approximate'] = True
        with self.assertRaises(ValueError): gripper_points(records)
        records[1] = self.point(.2, 16.5)
        with self.assertRaises(ValueError): gripper_points(records)
        records[1] = self.point(.2, 35)
        with self.assertRaises(ValueError): gripper_points(records)

    def test_single_or_unknown_surface_is_not_calibration(self):
        with self.assertRaises(ValueError): gripper_points([self.point(.1, 16)])
        records = [self.point(.1, 16), self.point(.2, 24), self.point(.3, 31)]
        records[0]['measurement']['surface'] = 'unknown'
        with self.assertRaises(ValueError): gripper_points(records)


if __name__ == '__main__': unittest.main(verbosity=2)
