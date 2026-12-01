"""Exercise the full desktop gravity algorithm with a real left model and no CAN owner."""
import contextlib
import importlib
import io
from pathlib import Path
import sys
import time
import types
import unittest
from unittest.mock import patch

import numpy as np

try:
    import mujoco
except ImportError:
    mujoco = None


ROOT = Path(__file__).resolve().parents[1]
MODEL = ROOT / "lib/openarm_mujoco/v2/openarm_bimanual.xml"
KPS = np.array([230., 230., 190., 190., 30., 30., 30., 10.])


@unittest.skipUnless(mujoco is not None, "requires MuJoCo and the shipped bimanual model")
class CollectionGravityTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # A second SDK owner would fail even when a native extension is installed.
        class ForbiddenOwner:
            def __init__(self, *args, **kwargs):
                raise AssertionError("A gravity calculator must never create a CAN owner")

        driver = types.ModuleType("openarm_driver")
        driver.SingleArmDriver = ForbiddenOwner
        driver.driver = types.ModuleType("openarm_driver.driver")
        paths = [str(ROOT / "collection"), str(ROOT / "nodes/dora-openarm/src")]
        with patch.object(sys, "path", paths + sys.path), patch.dict(sys.modules, {
            "openarm_can": types.ModuleType("openarm_can"), "openarm_driver": driver,
        }):
            gravity_module = importlib.import_module("desktop_gravity")
            cls.Gravity = gravity_module.DesktopLeftGravity
            # Keep the dispatch exception from this isolated module context.
            cls.Expired = gravity_module.UnsentCommandExpired

    def setUp(self):
        self.ns = 1_800_000_000_000_000_000
        self.monotonic = 123.
        stack = contextlib.ExitStack()
        self.addCleanup(stack.close)
        stack.enter_context(patch.object(time, "monotonic", lambda: self.monotonic))
        stack.enter_context(patch.object(time, "time_ns", lambda: self.ns))
        stack.enter_context(contextlib.redirect_stdout(io.StringIO()))
        self.sent = []
        self.reject = False
        self.q = np.array([.06, -.09, .10, .40, .03, -.04, .05, .24])
        self.gravity = self.Gravity(MODEL, scale=.65, dispatch=self.dispatch)
        self.gravity.start(self.q, KPS)

    def dispatch(self, q, ff):
        if self.reject:
            return False
        self.sent.append((q.copy(), ff.copy()))
        return True

    def observe(self, q=None, delay_ns=0, qvel=None):
        self.ns += 20_000_000
        self.monotonic += .02
        count = len(self.sent)
        receipt_ns = np.full(8, self.ns, dtype=np.int64) - delay_ns
        emitted = self.gravity.observe(self.q if q is None else q, receipt_ns,
                                       np.zeros(8) if qvel is None else qvel)
        self.assertIn(len(self.sent) - count, (0, 1))
        self.assertEqual(emitted, len(self.sent) > count)
        return emitted

    def handover(self):
        for _ in range(145):
            if self.gravity.ready:
                break
            self.observe()
        self.assertTrue(self.gravity.ready)

    def start_handover(self):
        for _ in range(48):
            self.observe()
            if self.gravity._handover_active:
                return
        self.fail("Stationary feedback did not start handover")

    def test_handover_speed_uses_the_moving_axis_receipts(self):
        self.start_handover()
        q = self.q.copy()
        q[2] += np.deg2rad(.05)
        # J1 arrives 10 ms after its previous receipt. J3 moves over 20 ms
        # (2.5 deg/s); using J1's batch timestamp would instead produce 5 deg/s.
        delays = np.zeros(8, dtype=np.int64)
        delays[0] = 10_000_000
        with contextlib.redirect_stdout(io.StringIO()) as log:
            self.assertTrue(self.observe(q, delays))
        self.assertIn("max_vel=2.500 deg/s | fastest_axis=J3", log.getvalue())
        self.assertTrue(self.gravity._handover_active)

    def test_left_handover_completes_after_a_3_315_degree_per_second_sample(self):
        self.start_handover()
        q = self.q.copy()
        q[6] += np.deg2rad(3.315 * .02)
        with contextlib.redirect_stdout(io.StringIO()) as log:
            self.assertTrue(self.observe(q))
        self.assertIn("max_vel=3.315 deg/s | fastest_axis=J7", log.getvalue())
        self.handover()

    def test_left_handover_still_rejects_excess_displacement_before_dispatch(self):
        self.start_handover()
        q = self.q.copy()
        q[1] += np.deg2rad(1.1)
        count = len(self.sent)
        with self.assertRaisesRegex(RuntimeError, "unexpected displacement"):
            self.observe(q)
        self.assertEqual(len(self.sent), count)

    def test_handover_rejects_a_repeated_axis_stamp_while_batch_time_advances(self):
        self.start_handover()
        delays = np.full(8, 10_000_000, dtype=np.int64)
        delays[4] = 0
        self.observe(delay_ns=delays)
        count = len(self.sent)
        delays[4] = 20_000_000  # J5 repeats its last receipt; the batch minimum increases.
        with self.assertRaises(RuntimeError):
            self.observe(delay_ns=delays)
        self.assertEqual(len(self.sent), count)

    def test_handover_rejects_unobserved_axis_gap_even_when_current_receipts_are_fresh(self):
        self.start_handover()
        self.ns += 82_000_000
        self.monotonic += .082
        delays = np.full(8, 3_000_000, dtype=np.int64)
        delays[6] = 0  # 102 ms between J7 samples; all other per-axis gaps are 99 ms.
        count = len(self.sent)
        with self.assertRaises(RuntimeError):
            self.observe(delay_ns=delays)
        self.assertEqual(len(self.sent), count)

    def observe_position_codes(self, offsets):
        # Produce feedback on the 16-bit MIT position grid, decoded in float32.
        base_codes = np.rint((self.q + 12.5) * 65535 / 25).astype(np.int32)
        codes = (base_codes + offsets).astype(np.float32)
        decoded = codes * np.float32(25) / np.float32(65535) - np.float32(12.5)
        self.observe(decoded)
        return self.gravity._handover_active or self.gravity._handover_complete

    def test_adjacent_encoder_codes_can_settle_after_the_required_hold(self):
        for i in range(65):
            offsets = (i + np.arange(8)) % 2
            started = self.observe_position_codes(offsets)
            if i * .02 < .75:
                self.assertFalse(started)
            if started:
                break
        self.assertTrue(started)

    def test_position_drift_below_threshold_can_settle(self):
        for i in range(70):
            codes = round(np.deg2rad(.45 * i * .02) * 65535 / 25)
            started = self.observe_position_codes(np.full(8, codes))
            if started:
                break
        self.assertTrue(started)

    def test_one_drifting_arm_joint_blocks_settle_even_with_single_code_steps(self):
        for axis in range(7):
            with self.subTest(axis=axis):
                self.gravity = self.Gravity(MODEL, scale=.65, dispatch=self.dispatch)
                self.gravity.start(self.q, KPS)
                for i in range(95):
                    offsets = np.zeros(8, dtype=np.int32)
                    offsets[axis] = round(np.deg2rad(.60 * i * .02) * 65535 / 25)
                    self.assertFalse(self.observe_position_codes(offsets))

    def test_back_and_forth_motion_is_not_hidden_by_its_zero_net_displacement(self):
        for i in range(95):
            offsets = np.zeros(8, dtype=np.int32)
            offsets[3] = abs(i % 24 - 12)
            self.assertFalse(self.observe_position_codes(offsets))

    def test_jaw_alone_does_not_prevent_arm_settle(self):
        for i in range(65):
            offsets = np.zeros(8, dtype=np.int32)
            offsets[7] = i
            started = self.observe_position_codes(offsets)
            if started:
                break
        self.assertTrue(started)

    def test_gap_between_fresh_samples_restarts_continuous_settle_period(self):
        offsets = np.zeros(8, dtype=np.int32)
        for _ in range(30):
            self.assertFalse(self.observe_position_codes(offsets))
        # The next receipt is fresh, but more than 100 ms elapsed since the previous one.
        self.ns += 82_000_000
        self.monotonic += .082
        for _ in range(36):
            self.assertFalse(self.observe_position_codes(offsets))
        for _ in range(12):
            if self.observe_position_codes(offsets):
                break
        self.assertTrue(self.gravity._handover_active or self.gravity._handover_complete)

    def test_handover_matches_direct_left_mujoco_and_is_bumpless(self):
        predicted = self.gravity.initial_pose_check(self.q, KPS, np.full(8, 3.))
        self.assertFalse(self.gravity.command(self.q))
        self.handover()
        self.assertGreater(len(self.sent), 90)
        model = mujoco.MjModel.from_xml_path(str(MODEL))
        data = mujoco.MjData(model)
        arm = [model.joint(f"openarm_left_joint{i}") for i in range(1, 8)]
        for i, joint in enumerate(arm):
            data.qpos[joint.qposadr] = self.q[i]
        for name in ("openarm_left_finger_joint1", "openarm_left_finger_joint2"):
            data.qpos[model.joint(name).qposadr] = self.q[7]
        mujoco.mj_forward(model, data)
        expected = .65 * np.array([data.qfrc_bias[j.dofadr].item() for j in arm])
        np.testing.assert_allclose(self.sent[-1][1][:7], expected, atol=1e-12)
        np.testing.assert_array_equal(self.sent[-1][1], predicted)
        np.testing.assert_array_equal(self.sent[0][1], np.zeros(8))
        for mapped, ff in self.sent:
            np.testing.assert_allclose(KPS[:7] * (mapped[:7] - self.q[:7]) + ff[:7], 0, atol=2e-14)
            self.assertEqual(mapped[7], self.q[7])
            self.assertEqual(ff[7], 0.)
        self.assertFalse(self.observe())

    def test_unsent_expired_packet_does_not_advance_gravity_correction_or_trim(self):
        self.handover()
        self.gravity.command(self.q)
        self.observe()
        before = self.gravity.__dict__.copy()
        target = self.q.copy()
        target[3] += .0005
        with patch.object(self.gravity, "_dispatch", side_effect=self.Expired("test")):
            with self.assertRaises(self.Expired):
                self.gravity.command(target)
        self.assertEqual(self.gravity.__dict__.keys(), before.keys())
        for key, value in before.items():
            self.assertIs(self.gravity.__dict__[key], value, key)
        self.assertTrue(self.gravity.command(target))
        np.testing.assert_array_equal(self.gravity.last_physical_target, target)

    def test_pre_enable_check_has_no_output_or_live_model_mutations_and_predicts_refusals(self):
        self.observe()
        model_q = self.gravity._gravity_data.qpos.copy()
        model_tau = self.gravity._gravity_data.qfrc_bias.copy()
        before = self.gravity.last_sample_ns
        with self.assertRaisesRegex(RuntimeError, "field feedforward limit"):
            self.gravity.initial_pose_check(self.q, KPS, np.zeros(8))
        with self.assertRaisesRegex(RuntimeError, "shift too large"):
            self.gravity.initial_pose_check(self.q, np.full(8, .1), np.full(8, 10.))
        heavier_pose = self.q.copy()
        heavier_pose[0] = 1.5
        heavier_pose[3] = 0.
        with self.assertRaisesRegex(RuntimeError, "FF exceeds validation limit"):
            self.gravity.initial_pose_check(heavier_pose, KPS, np.full(8, 10.))
        self.assertEqual(self.gravity.last_sample_ns, before)
        self.assertEqual(self.sent, [])
        np.testing.assert_array_equal(self.gravity._gravity_data.qpos, model_q)
        np.testing.assert_array_equal(self.gravity._gravity_data.qfrc_bias, model_tau)

    def test_active_motion_uses_physical_anchor_dynamic_left_bias_and_independent_jaw(self):
        self.handover()
        anchor = self.q.copy()
        anchor[0] += .0001
        self.observe(anchor)
        np.testing.assert_array_equal(self.gravity.physical_anchor, anchor)
        motor_origin, ff_origin = self.sent[-1]
        desired = anchor.copy()
        desired[2] += .003
        desired[7] += .01
        self.assertTrue(self.gravity.command(desired))
        mapped, ff = self.sent[-1]
        np.testing.assert_allclose(mapped[:7], motor_origin[:7] + desired[:7] - anchor[:7])
        np.testing.assert_allclose(ff, ff_origin)
        self.assertEqual(mapped[7], desired[7])
        self.observe(anchor)
        self.gravity.command(desired)  # The desktop bridge fixes its dynamic baseline here.
        moved = anchor.copy()
        moved[3] += .05
        self.assertFalse(self.observe(moved))
        self.assertTrue(self.gravity.command(desired))
        _, changed = self.sent[-1]
        change = np.abs(changed[:7] - ff_origin[:7])
        self.assertGreater(change.max(), 1e-5)
        self.assertLessEqual(change.max(), .50 * .02 + 1e-10)
        self.assertEqual(changed[7], 0.)
        np.testing.assert_array_equal(self.gravity.physical_anchor, anchor)

    def test_left_mirrored_hard_envelope_and_rejected_dispatch_do_not_commit(self):
        self.handover()
        previous = self.gravity.last_command.copy()
        target = self.q.copy()
        target[0] += np.deg2rad(20)
        self.assertFalse(self.gravity.command(target))
        target[0] = self.q[0] - np.deg2rad(20)
        self.reject = True
        self.assertFalse(self.gravity.command(target))
        np.testing.assert_array_equal(self.gravity.last_command, previous)
        np.testing.assert_array_equal(self.gravity.last_physical_target, self.q)
        self.reject = False
        self.assertTrue(self.gravity.command(target))

    def test_feedback_source_stamp_duplicates_order_and_age(self):
        self.observe(delay_ns=15_000_000)
        stamp = self.ns - 15_000_000
        self.assertEqual(self.gravity.last_sample_ns, stamp)
        self.assertAlmostEqual(self.gravity._dynamic_feedback_time_s, self.monotonic - .015)
        self.assertFalse(self.gravity.observe(self.q, [stamp] * 8, np.zeros(8)))
        with self.assertRaises(RuntimeError):
            self.gravity.observe(self.q + .001, [stamp] * 8, np.zeros(8))
        with self.assertRaises(RuntimeError):
            self.gravity.observe(self.q, [stamp - 1] * 8, np.zeros(8))
        for bad in [self.ns + 1, self.ns - 100_000_001]:
            with self.assertRaises(RuntimeError):
                self.gravity.observe(self.q, [bad] * 8, np.zeros(8))
        self.handover()
        self.ns += 101_000_000
        with self.assertRaisesRegex(RuntimeError, "current"):
            self.gravity.command(self.q)

    def test_owner_rejection_and_settle_timeout_reach_the_native_caller(self):
        self.reject = True
        with self.assertRaisesRegex(RuntimeError, "rejected"):
            self.handover()
        self.assertFalse(self.gravity.ready)
        self.assertEqual(self.sent, [])
        self.gravity = self.Gravity(MODEL, scale=.65, dispatch=self.dispatch)
        self.gravity.start(self.q, KPS)
        self.observe()
        self.monotonic += 8.
        self.ns += 8_000_000_000
        with self.assertRaisesRegex(RuntimeError, "timed out"):
            self.observe()

    def test_return_from_measured_pose_preserves_native_step_with_live_gravity(self):
        self.q = np.array([.0551232, .0001907, -.0928893, .2885863,
                           -1.1072328, .0806821, .0940337, .2462425])
        self.gravity = self.Gravity(MODEL, scale=.65, dispatch=self.dispatch)
        self.gravity.start(self.q, KPS)
        self.handover()
        desired = self.q.copy()

        def fresh_feedback():
            mapped, ff = self.sent[-1]
            self.observe(mapped + ff / KPS)

        for i in range(1, 121):
            fresh_feedback()
            desired[0] = self.q[0] + i * .0004
            desired[7] = self.q[7] - min(i * .0003, .004)
            self.assertTrue(self.gravity.command(desired))
        self.assertAlmostEqual(desired[0] - self.q[0], .048)
        jaw = desired[7]
        speed = self.gravity.nominal_return_speed(.001, .020)
        self.assertAlmostEqual(speed[0], .05 - np.deg2rad(.20))
        self.assertAlmostEqual(speed[3], speed[0] - np.deg2rad(.02) / .020)
        for tick in range(100):
            fresh_feedback()
            previous_motor = self.sent[-1][0]
            physical_step = self.gravity.return_step_budget(.001, .020)
            desired[:7] += np.clip(self.q[:7] - desired[:7], -physical_step, physical_step)
            self.assertTrue(self.gravity.command(desired))
            current_motor, ff = self.sent[-1]
            self.assertLessEqual(np.max(np.abs(current_motor - previous_motor)), .001)
            self.assertEqual(current_motor[7], jaw)
            self.assertEqual(ff[7], 0)
            if desired[0] == self.q[0]:
                break
        self.assertLessEqual((tick + 1) * .020, .048 / speed[0] + .020)
        np.testing.assert_array_equal(desired[:7], self.q[:7])

    def test_short_return_tick_reserves_j4_trim_and_dynamic_correction(self):
        self.handover()
        self.assertTrue(self.gravity.command(self.q))
        actual = self.q.copy()
        actual[3] -= np.deg2rad(.20)
        # Hold the physical target. The original quiet-time rule eventually
        # requests a 0.02-degree J4 trim, larger than a 4 ms native packet.
        trim_seen = False
        for _ in range(315):
            self.ns += 4_000_000
            self.monotonic += .004
            self.gravity.observe(actual, [self.ns] * 8, np.zeros(8))
            prev = self.sent[-1][0]
            budget = self.gravity.return_step_budget(.0002, .004)
            self.assertTrue(np.all(budget > 0))
            self.assertTrue(self.gravity.command(self.q))
            step = np.max(np.abs(self.sent[-1][0] - prev))
            self.assertLessEqual(step, .0002)
            trim_seen |= self.gravity._post_motion_j4_trim_rad > 0
        self.assertTrue(trim_seen)


if __name__ == "__main__":
    unittest.main()
