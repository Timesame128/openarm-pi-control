import unittest
from gripper_step import classify_local, check_baseline


class AuditTests(unittest.TestCase):
    def test_readonly_allows_queries_only(self):
        for motor in range(1, 9):
            self.assertEqual(classify_local(0x7ff, bytes([motor, 0, 0xcc, 0, 0, 0, 0, 0]), False), 'state_query')
        self.assertEqual(classify_local(0x7ff, bytes([8, 0, 0x33, 10, 0, 0, 0, 0]), False), 'mode_read')
        with self.assertRaises(ValueError): classify_local(8, bytes([255] * 7 + [0xfc]), False)

    def test_other_axes_zeroing_and_register_writes_are_rejected(self):
        with self.assertRaises(ValueError): classify_local(7, bytes(8), True)
        with self.assertRaises(ValueError): classify_local(8, bytes([255] * 7 + [0xfe]), True)
        with self.assertRaises(ValueError): classify_local(0x7ff, bytes([8, 0, 0x55, 10, 1, 0, 0, 0]), True)
        self.assertEqual(classify_local(8, bytes([255] * 7 + [0xfd]), True), 'motor8_disable')

    def test_cumulative_measurement_range_cannot_be_extended_by_restarts(self):
        record = {'schema': 'openarm_left_physical_measurement_v1', 'arm_side': 'left',
                  'source_audit_passed': True, 'feedback_stable': True, 'hardware_control': False,
                  'motor_median_rad': [0] * 7 + [.104]}
        self.assertAlmostEqual(check_baseline(record, .104), .104)
        self.assertAlmostEqual(check_baseline(record, .18), .104)
        with self.assertRaises(ValueError): check_baseline(record, .27)
        with self.assertRaises(ValueError): check_baseline(record, -.1)
        self.assertAlmostEqual(check_baseline(record, .254, -.06), .104)
        with self.assertRaises(ValueError): check_baseline(record, .104, -.1)


if __name__ == '__main__': unittest.main(verbosity=2)
