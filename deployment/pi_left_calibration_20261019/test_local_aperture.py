import unittest
import numpy as np
from local_aperture import LocalApertureCurve


def point(q, width):
    return {'schema': 'openarm_left_physical_measurement_v1', 'arm_side': 'left',
            'source_audit_passed': True, 'feedback_stable': True, 'hardware_control': False,
            'motor_median_rad': [0] * 7 + [q],
            'measurement': {'aperture_mm': width, 'approximate': True,
                            'surface': 'unknown', 'uncertainty_mm': None}}


class ApertureTests(unittest.TestCase):
    def test_local_minimum_is_not_fully_closed(self):
        curve = LocalApertureCurve([point(.1, 16), point(.2, 23), point(.3, 29)])
        np.testing.assert_allclose(curve.virtual_panda_fingers(.1), [.008, -.008])
        self.assertAlmostEqual(curve.width(.15), .0195)
        self.assertFalse(curve.report()['full_stroke_endpoints_verified'])
        self.assertFalse(curve.report()['measurement_quality_verified'])
        with self.assertRaises(ValueError): curve.width(.05)

    def test_action_sign_works_in_both_motor_directions(self):
        for widths in ([16, 23, 29], [29, 23, 16]):
            curve = LocalApertureCurve([point(q, w) for q, w in zip([.1, .2, .3], widths)])
            close = curve.shadow_next_motor(.2, 1)['motor_rad']
            opening = curve.shadow_next_motor(.2, -1)['motor_rad']
            self.assertLess(curve.width(close), curve.width(.2))
            self.assertGreater(curve.width(opening), curve.width(.2))
            self.assertLessEqual(abs(close - .2), .025 * .05 + 1e-12)

    def test_nonmonotonic_and_unsupported_widths_rejected(self):
        with self.assertRaises(ValueError): LocalApertureCurve([point(.1, 16), point(.2, 23), point(.3, 20)])
        with self.assertRaises(ValueError): LocalApertureCurve([point(.1, 16), point(.2, 23), point(.3, 90)])


if __name__ == '__main__': unittest.main(verbosity=2)
