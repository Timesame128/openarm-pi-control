"""Exercise the collection's actual native owner and router with no devices."""

from contextlib import contextmanager
from dataclasses import replace
from itertools import count
import math
from pathlib import Path
import sys
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

import test_native_left_driver as native
import test_gripper_mit as jaw_protocol

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "collection"))
import follower
from teleop_limits import target_limits


class GravityDouble:
    """Model fixture with two handover observations and a distinct motor mapping."""

    correction_slope = np.array([.10, -.12, .18, -.24, .30, -.35, .40])

    def __init__(self, model_path, *, scale, dispatch):
        if scale != .65:
            raise ValueError("Unexpected desktop gravity scale")
        self.dispatch = dispatch
        self.observations = 0
        self.ready = False

    def start(self, captured, kps):
        np.testing.assert_array_equal(captured, self.checked_pose)
        self.captured = captured.copy()

    def initial_pose_check(self, qpos, kps, torque_limits):
        if self.observations or np.shape(qpos) != (8,) or np.shape(kps) != (8,) or np.shape(torque_limits) != (8,):
            raise ValueError("Unexpected pre-enable gravity check")
        self.checked_pose = qpos.copy()

    def observe(self, measured, receipt_ns, qvel):
        if len(receipt_ns) != 8 or np.shape(qvel) != (8,):
            raise AssertionError("Owner must forward eight native receipts and eight measured velocities")
        self.last_sample_ns = min(receipt_ns)
        self.observations += 1
        if self.observations == 2:
            self.physical_anchor = measured.copy()
            self.ready = True
            return self.command(self.physical_anchor)
        return False

    def command(self, physical):
        if not self.ready:
            return False
        mapped = physical.copy()
        mapped[:7] += self.correction_slope * (physical[:7] - self.physical_anchor[:7])
        feedforward = np.zeros(8)
        feedforward[1] = .04 + .1 * physical[0]
        return self.dispatch(mapped, feedforward)


class Motor(jaw_protocol.Motor):
    def __init__(self, kind, send_id, recv_id):
        super().__init__(kind, send_id)


def encoded(motor, p):
    return jaw_protocol.encode(motor, (p.kp, p.kd, p.q, p.dq, p.tau))


class Can(native.Can):
    def get_motors(self):
        return self.q

    def __init__(self, lease):
        super().__init__()
        self.lease = lease
        self.packets = []
        self.did_disable = False
        self.contact_position = self.q[7] - .005

    def mit_control_all(self, params):
        assert self.lease.held and len(params) == 8
        payload = encoded(Motor("DM4310", 8, 24), params[7]).data
        self.packets.append((self.phase(), tuple(params), payload))
        super().mit_control_all(params)
        self.q[7] = max(self.q[7], self.contact_position)

    def disable_all(self):
        assert self.lease.held and self.enabled
        self.events.append(("disable",))
        self.did_disable = True
        self.enabled = False


class Audit(native.Audit):
    def sdk_state(self, motors, previous):
        return self.collect("state", lambda: None)

    jaw_torque = 0.
    old_final_receipt = False

    def __init__(self, can):
        super().__init__(can)
        self.axis_feedback = {}

    def collect(self, kind, request):
        sample = super().collect(kind, request)
        if kind == "state":
            values = list(sample.values)
            values[7] = replace(values[7], torque=self.jaw_torque)
            for axis, fields in self.axis_feedback.items():
                values[axis] = replace(values[axis], **fields)
            stamps = list(sample.receipt_ns)
            if self.can.did_disable and self.old_final_receipt:
                # Still less than 100 ms old, but axis 8 predates the disable.
                stamps[7] -= 1_000_000
            sample = native.Sample(tuple(values), tuple(stamps))
            self.can.events.append(("readback", tuple(v.error_code for v in values), self.can.lease.held))
        self.observed = sample
        return sample


@contextmanager
def collection_owner(duration=30):
    lease = native.Lease()
    can = Can(lease)
    audit = Audit(can)
    config = native.Config()
    plan = replace(native.PLAN, seed_torques=(0.,) * 8, hold_torques=(0.,) * 8,
                   hold_kps=tuple(config.get_default_kps()), hold_kds=tuple(config.get_default_kds()),
                   torque_limits=(1.,) * 7 + (.15,))
    sdk_encoder = SimpleNamespace(create_mit_control_command=encoded)
    clock_ns = count(time.time_ns(), 1_000)
    with patch.object(native.sdk, "Motor", Motor), \
            patch.object(native.sdk, "CanPacketEncoder", sdk_encoder, create=True), \
            patch.dict(sys.modules, {"desktop_gravity": SimpleNamespace(DesktopLeftGravity=GravityDouble)}), \
            patch.object(time, "time_ns", clock_ns.__next__):
        arm = follower.TeleopDriver(config, duration=duration, limits=target_limits(),
                                   offline_test=True, support_plan=plan, lease=lease,
                                   openarm_factory=lambda *a, **kw: can, audit_factory=lambda *a: audit,
                                   sleep=lambda _: None)
        can.phase = lambda: arm.phase
        phases = []

        def emit(kind, value, meta):
            if kind == "session":
                phases.append(value["phase"])

        session = follower.CollectionSession(lambda: arm, emit)
        yield SimpleNamespace(arm=arm, can=can, audit=audit, lease=lease, phases=phases, session=session)


def advance_to_active(owner):
    session = owner.session
    session.handle("command", "start")
    session.handle("tick")
    session.handle("tick")


@contextmanager
def queued_command_clock(arm, elapsed_s):
    """Hold both clocks at command arrival; advance them only during an owner wait."""
    origin_s = arm.last_command_time_s
    origin_ns = time.time_ns()
    elapsed_ns = round(elapsed_s * 1e9)
    waits = []

    def sleep(seconds):
        nonlocal elapsed_ns
        if not 0 < seconds <= .1:
            raise AssertionError(f"Unexpected dispatch wait {seconds}")
        waits.append(seconds)
        elapsed_ns += math.ceil(seconds * 1e9)

    with patch.object(arm, "_sleep", sleep), \
            patch.object(time, "monotonic", lambda: origin_s + elapsed_ns / 1e9), \
            patch.object(time, "time_ns", lambda: origin_ns + elapsed_ns):
        yield waits


def run_return_frames(owner):
    arm = owner.arm
    first_tick = time.monotonic()
    for index in range(arm.return_frame_count):
        with patch.object(time, "monotonic", return_value=first_tick + index * .020001):
            owner.session.handle("tick")
        if arm.phase != "returning":
            break


class CollectionOwnerTests(unittest.TestCase):
    def test_cache_miss_uses_the_verified_refresh_batch(self):
        with collection_owner() as owner:
            advance_to_active(owner)
            arm = owner.arm
            queries = owner.can.events.count(("query_state",))
            with patch.object(owner.audit, "sdk_state", return_value=None) as cache:
                arm.set_latest_state()
            self.assertEqual(cache.call_count, 1)
            self.assertEqual(owner.can.events.count(("query_state",)), queries + 1)
            self.assertIs(arm.sample, owner.audit.observed)
            np.testing.assert_allclose(arm.latest_state["qpos"],
                                       [v.position for v in arm.sample.values] - arm.joint_offsets)

    def test_failed_eight_axis_refresh_cannot_fall_back_to_the_old_sample(self):
        with collection_owner() as owner:
            advance_to_active(owner)
            with patch.object(owner.audit, "collect", side_effect=follower.SafetyFault("missing J8")), \
                    patch.object(owner.audit, "sdk_state") as cache:
                with self.assertRaisesRegex(follower.SafetyFault, "missing J8"):
                    owner.arm.fetch_state(refresh=True)
            cache.assert_not_called()
            self.assertEqual(owner.arm.phase, "stop_unconfirmed")

    def test_active_tick_and_command_use_sdk_feedback_and_explicit_refresh_queries(self):
        with collection_owner() as owner:
            advance_to_active(owner)
            arm = owner.arm
            sample = arm.sample
            ts = sample.sample_time_ns
            query = ("query_state",)
            initial_queries = owner.can.events.count(query)
            with patch.object(owner.session, "emit") as emit, patch.object(time, "time_ns", return_value=ts+19_999_999):
                owner.session.handle("tick")
                owner.session.handle("request_position")
                self.assertEqual(emit.call_args.args[2]["sample_time_ns"], ts)
                self.assertIs(arm.sample, sample)
                self.assertEqual(owner.can.events.count(query), initial_queries)
                owner.session.handle("move_position", arm.physical_target.copy(), dict(
                    start_epoch=arm.epoch, command_seq=1, **native.fresh_metadata()))
                self.assertEqual(arm.phase, "active", arm.failure)
                self.assertEqual(owner.can.events.count(query), initial_queries)
            with patch.object(time, "time_ns", return_value=arm.sample.sample_time_ns + 20_000_000):
                owner.session.handle("request_position")
                owner.session.handle("tick")
                self.assertEqual(arm.phase, "active", arm.failure)
                self.assertEqual(owner.can.events.count(query), initial_queries)
                arm.fetch_state(refresh=True)
                self.assertEqual(owner.can.events.count(query), initial_queries + 1)

    def test_manual_session_keeps_accepting_commands_until_return(self):
        with collection_owner(duration=None) as owner:
            advance_to_active(owner)
            arm = owner.arm
            start = time.monotonic()
            hold = arm.physical_target.copy()
            for seq in range(1, 111):
                with patch.object(time, "monotonic", return_value=start + seq * .1):
                    owner.session.handle("move_position", hold, dict(
                        start_epoch=arm.epoch, command_seq=seq, **native.fresh_metadata()))
            later = start + 11.02
            with patch.object(time, "monotonic", return_value=later):
                target = arm.physical_target.copy()
                target[0] += .00025
                owner.session.handle("move_position", target, dict(
                    start_epoch=arm.epoch, command_seq=111, **native.fresh_metadata()))
                owner.session.handle("tick")
                self.assertEqual(arm.phase, "active", arm.failure)
                self.assertEqual(arm.command_seq, 111)
                owner.session.handle("finish_return", True, {"start_epoch": arm.epoch})
                self.assertEqual(arm.phase, "returning", arm.failure)

    def test_active_move_preserves_arm_velocity_feedback_and_emits_one_batch(self):
        # Last J6 reply in episode 6: CAN 016, data 16 80 CC 7F 87 EE 1F 1E.
        j6_velocity = 0x7F8 * 60.0 / 4095 - 30.0
        with collection_owner() as owner:
            advance_to_active(owner)
            arm = owner.arm
            for axis in range(7):
                with self.subTest(joint=axis + 1):
                    owner.audit.axis_feedback = {axis: {"velocity": j6_velocity}}
                    target = arm.physical_target.copy()
                    target[5] += .00025
                    before = len(owner.can.packets)
                    with queued_command_clock(arm, .02):
                        owner.session.handle("move_position", target, dict(
                            start_epoch=arm.epoch, command_seq=axis + 1, **native.fresh_metadata()))
                    self.assertEqual(arm.phase, "active", arm.failure)
                    self.assertEqual(arm.latest_state["qvel"][axis], j6_velocity)
                    self.assertEqual(arm.command_seq, axis + 1)
                    self.assertEqual(len(owner.can.packets), before + 1)
                    self.assertEqual(owner.can.packets[-1][1][5].q, arm.motor_target[5])
                    np.testing.assert_array_equal(arm.physical_target, target)

    def test_active_jaw_directed_speed_uses_measured_open_close_ranges(self):
        for direction, accepted, rejected in [(-1, -.373626, -.389), (1, .21245, .227)]:
            with self.subTest(direction=direction), collection_owner() as owner:
                advance_to_active(owner)
                arm = owner.arm
                target = arm.physical_target.copy()
                goal = float(target[7] + direction * .05)
                target[7] += direction * .0005
                with queued_command_clock(arm, .025):
                    owner.session.handle("move_position", target, dict(
                        start_epoch=arm.epoch, command_seq=1, jaw_goal=goal, **native.fresh_metadata()))
                self.assertEqual(arm.phase, "active", arm.failure)
                for velocity in (accepted, rejected, -direction * .153846):
                    owner.audit.axis_feedback[7] = {"position": target[7],
                                                    "velocity": velocity}
                    if velocity == accepted:
                        arm.set_latest_state()
                    else:
                        with self.assertRaisesRegex(Exception, "J8 measured velocity"):
                            arm.set_latest_state()

    def test_active_invalid_feedback_prevents_the_next_batch(self):
        cases = ((7, "velocity", -.11, "J8 measured velocity"),
                 (5, "velocity", np.nan, "J6 non-finite qvel"),
                 (1, "torque", np.inf, "J2 non-finite qtorque"),
                 (3, "position", np.nan, "J4 non-finite qpos"),
                 (5, "position", .80, "J6 measured position"))
        for axis, field, value, reason in cases:
            with self.subTest(reason=reason), collection_owner() as owner:
                advance_to_active(owner)
                arm = owner.arm
                before = len(owner.can.packets)
                owner.audit.axis_feedback[axis] = {field: value}
                owner.session.handle("move_position", arm.physical_target.copy(), dict(
                    start_epoch=arm.epoch, command_seq=1, **native.fresh_metadata()))
                self.assertEqual(arm.phase, "stop_unconfirmed", arm.failure)
                self.assertIn(reason, arm.failure)
                self.assertEqual(len(owner.can.packets), before)

    def test_arm_feedback_speed_limit_still_applies_during_start_and_handover(self):
        for phase in ("preflight", "ready"):
            with self.subTest(phase=phase), collection_owner() as owner:
                arm, session = owner.arm, owner.session
                if phase == "ready":
                    session.handle("command", "start")
                before = len(owner.can.packets)
                owner.audit.axis_feedback[5] = {"velocity": -.101}
                if phase == "preflight":
                    session.handle("command", "start")
                    self.assertNotIn(("enable",), owner.can.events)
                    self.assertEqual(arm.phase, "aborted", arm.failure)
                else:
                    session.handle("tick")
                    self.assertEqual(arm.phase, "stop_unconfirmed", arm.failure)
                self.assertIn("J6 measured velocity", arm.failure)
                self.assertIn(phase, arm.failure)
                self.assertEqual(len(owner.can.packets), before)

    def test_recorded_arm_velocity_allows_return_hold_and_supported_disable(self):
        # Episode 2 stopped at J7 = -0.109890 rad/s after entering return.
        for axis in range(7):
            with self.subTest(axis=axis + 1), collection_owner() as owner:
                advance_to_active(owner)
                arm, session = owner.arm, owner.session
                epoch = {"start_epoch": arm.epoch}
                target = arm.physical_target.copy()
                target[axis] += .005
                with queued_command_clock(arm, .020):
                    session.handle("move_position", target, dict(
                        epoch, command_seq=1, **native.fresh_metadata()))
                self.assertEqual(arm.phase, "active", arm.failure)
                owner.audit.axis_feedback[axis] = {"velocity": -.109890}
                session.handle("finish_return", True, epoch)
                run_return_frames(owner)
                self.assertEqual(arm.phase, "finished", arm.failure)
                self.assertEqual(arm.latest_state["qvel"][axis], -.109890)
                np.testing.assert_allclose(owner.can.q[:7], arm.return_qpos[:7])
                arm.last_command_time_s -= .02
                session.handle("tick")
                self.assertEqual(arm.phase, "finished", arm.failure)
                session.handle("command", "disable_supported", dict(epoch, externally_supported=True))
                self.assertEqual(arm.phase, "disabled", arm.failure)
                self.assertEqual(owner.can.events[-3:],
                                 [("disable",), ("query_state",), ("readback", (0,) * 8, True)])

    def test_return_rejects_nonfinite_arm_feedback_and_excess_jaw_speed(self):
        for axis, velocity, reason in ((6, np.nan, "non-finite qvel"),
                                      (7, -.109890, "J8 measured velocity")):
            with self.subTest(axis=axis), collection_owner() as owner:
                advance_to_active(owner)
                arm, session = owner.arm, owner.session
                session.handle("finish_return", True, {"start_epoch": arm.epoch})
                owner.audit.axis_feedback[axis] = {"velocity": velocity}
                before = len(owner.can.packets)
                session.handle("tick")
                self.assertEqual(arm.phase, "stop_unconfirmed", arm.failure)
                self.assertIn(reason, arm.failure)
                self.assertEqual(len(owner.can.packets), before)

    def test_queued_w_uses_desktop_arm_command_limits(self):
        with collection_owner() as owner:
            advance_to_active(owner)
            arm = owner.arm
            origin = arm.physical_target.copy()
            for seq, elapsed in enumerate((.002, .020), 1):
                # The largest adjacent step recorded from W in episode 5.
                target = origin.copy()
                target[6] += seq * .0006144
                previous_motor = arm.last_command.copy()
                previous_time = arm.last_command_time_s
                before = len(owner.can.packets)
                with queued_command_clock(arm, elapsed) as waits:
                    owner.session.handle("move_position", target,
                                         dict(start_epoch=arm.epoch, command_seq=seq, **native.fresh_metadata()))
                self.assertEqual(arm.phase, "active", arm.failure)
                self.assertEqual(arm.command_seq, seq)
                self.assertEqual(len(owner.can.packets), before + 1)
                np.testing.assert_array_equal(arm.physical_target, target)
                motor_step = np.abs(arm.last_command - previous_motor)
                dt = arm.last_command_time_s - previous_time
                self.assertGreater(motor_step[6], .0006144)  # Positive gravity correction on J7.
                np.testing.assert_array_less(motor_step[:7], arm._motor_speed[:7] * dt)
                self.assertFalse(waits)
            np.testing.assert_array_equal(arm._motor_speed[:7], [2, 2, 3.3, 3.3, 6.3, 6.3, 6.3])
            np.testing.assert_array_equal(arm._motor_step[:7], [1, 1, 1, 1.5, 1.5, 1.5, 1.5])

    def test_queued_w_step_does_not_send_after_timestamp_expiry_or_session_end(self):
        for limit in ("command", "observation", "session"):
            with self.subTest(limit=limit), collection_owner() as owner:
                advance_to_active(owner)
                arm = owner.arm
                target = arm.physical_target.copy()
                target[7] += .0005  # MIT jaw requires 20 ms of actual dispatch time.
                before = len(owner.can.packets)
                previous = arm.physical_target.copy()
                heartbeat = arm.command_watchdog_at
                with queued_command_clock(arm, .002):
                    meta = native.fresh_metadata()
                    if limit == "command":
                        meta = {key: stamp - 95_000_000 for key, stamp in meta.items()}
                    elif limit == "observation":
                        meta["sample_time_ns"] -= 195_000_000
                    else:
                        arm.active_deadline = time.monotonic() + .004
                    with patch.object(owner.session, "emit") as emit:
                        owner.session.handle("move_position", target, dict(
                            start_epoch=arm.epoch, command_seq=1, target_seq=4, **meta))
                self.assertEqual(len(owner.can.packets), before)
                if limit == "session":
                    self.assertEqual(arm.phase, "returning", arm.failure)
                elif limit == "command":
                    self.assertEqual(arm.phase, "active", arm.failure)
                    kind, payload, ack = emit.call_args.args
                    self.assertEqual((kind, ack["accepted"], ack["command_seq"], ack["target_seq"]),
                                     ("dispatch_ack", False, 1, 4))
                    np.testing.assert_array_equal(payload["qpos"], previous)
                    self.assertEqual(arm.command_watchdog_at, heartbeat)
                    with queued_command_clock(arm, .025), patch.object(owner.session, "emit") as emit:
                        owner.session.handle("move_position", target, dict(
                            start_epoch=arm.epoch, command_seq=2, target_seq=4, **native.fresh_metadata()))
                    self.assertEqual(arm.phase, "active", arm.failure)
                    self.assertTrue(emit.call_args.args[2]["accepted"])
                    np.testing.assert_array_equal(emit.call_args.args[1]["qpos"], target)
                    self.assertEqual(len(owner.can.packets), before + 1)
                else:
                    self.assertEqual(arm.phase, "stop_unconfirmed", arm.failure)
                    self.assertRegex(arm.failure.lower(), "expir|timing|age")

    def test_expired_commands_keep_original_heartbeat_and_reject_replay(self):
        for final in ("watchdog", "replay", "late_fresh"):
            with self.subTest(final=final), collection_owner() as owner:
                advance_to_active(owner)
                arm = owner.arm
                before = len(owner.can.packets)
                anchor = arm.physical_target.copy()
                heartbeat = arm.command_watchdog_at
                for seq in (1, 2):
                    meta = native.fresh_metadata()
                    meta = {k: v - 105_000_000 for k, v in meta.items()}
                    owner.session.handle("move_position", anchor, dict(
                        start_epoch=arm.epoch, command_seq=seq, **meta))
                    self.assertEqual(arm.phase, "active", arm.failure)
                    self.assertEqual(arm.command_watchdog_at, heartbeat)
                    self.assertEqual(arm.command_seq, seq)
                if final == "replay":
                    owner.session.handle("move_position", anchor, dict(
                        start_epoch=arm.epoch, command_seq=2, **native.fresh_metadata()))
                    self.assertIn("replayed", arm.failure)
                else:
                    with patch.object(time, "monotonic", return_value=heartbeat + .201):
                        if final == "watchdog":
                            owner.session.handle("tick")
                        else:
                            owner.session.handle("move_position", anchor, dict(
                                start_epoch=arm.epoch, command_seq=3, **native.fresh_metadata()))
                    self.assertIn("heartbeat", arm.failure)
                self.assertEqual(arm.phase, "stop_unconfirmed")
                self.assertEqual(len(owner.can.packets), before)

    def test_arm_motor_correction_can_exceed_debug_increment_but_jaw_cannot(self):
        with collection_owner() as owner:
            advance_to_active(owner)
            arm = owner.arm
            before = len(owner.can.packets)
            previous = arm.physical_target.copy()
            target = previous.copy()
            # A legal smoother step plus the fixture's gravity correction crosses
            # the old debug cap. The desktop velocity checker uses actual time.
            target[6] += .00065
            arm.gravity.correction_slope = arm.gravity.correction_slope.copy()
            arm.gravity.correction_slope[6] = .65
            with queued_command_clock(arm, .002) as waits:
                owner.session.handle("move_position", target,
                                     dict(start_epoch=arm.epoch, command_seq=1, **native.fresh_metadata()))
            self.assertEqual(arm.phase, "active", arm.failure)
            self.assertFalse(waits)
            self.assertEqual(len(owner.can.packets), before + 1)
            self.assertGreater(arm.motor_target[6] - previous[6], follower.MAX_STEP)
            jaw_target = target.copy()
            jaw_target[7] += 1.5 * follower.MAX_STEP
            owner.session.handle("move_position", jaw_target, dict(
                start_epoch=arm.epoch, command_seq=2, **native.fresh_metadata()))
            self.assertEqual(arm.phase, "stop_unconfirmed", arm.failure)
            self.assertIn("MIT jaw", arm.failure)
            self.assertEqual(len(owner.can.packets), before + 1)
            np.testing.assert_array_equal(arm.physical_target, target)

    def test_desktop_arm_velocity_rejects_invalid_target_before_transmission(self):
        with collection_owner() as owner:
            advance_to_active(owner)
            arm = owner.arm
            target = arm.physical_target.copy()
            target[0] += .02
            before = len(owner.can.packets)
            with queued_command_clock(arm, .002) as waits:
                owner.session.handle("move_position", target, dict(
                    start_epoch=arm.epoch, command_seq=1, **native.fresh_metadata()))
            self.assertFalse(waits)
            self.assertEqual(arm.phase, "stop_unconfirmed", arm.failure)
            self.assertEqual(len(owner.can.packets), before)

    def test_desktop_return_frames_and_episode3_residuals(self):
        with collection_owner() as owner:
            advance_to_active(owner)
            arm = owner.arm
            epoch = {"start_epoch": arm.epoch}
            target = arm.physical_target.copy()
            target[5:7] += [-.004, .008]
            arm.last_command_time_s -= .02
            owner.session.handle("move_position", target, dict(epoch, command_seq=1, **native.fresh_metadata()))
            previous = arm.last_command.copy()
            ff = arm._support_torques.copy()
            self.assertFalse(np.array_equal(previous, target))
            for axis, error in ((5, -.437138744), (6, .174855862)):
                owner.audit.axis_feedback[axis] = {"position": arm.return_qpos[axis] + np.deg2rad(error)}
            owner.session.handle("finish_return", True, epoch)
            run_return_frames(owner)
            self.assertEqual(arm.phase, "finished", arm.failure)
            packets = [params for phase, params, _ in owner.can.packets if phase == "returning"]
            self.assertEqual(len(packets), 100)
            np.testing.assert_allclose([[p.q for p in params[:7]] for params in packets],
                                       np.linspace(previous[:7], arm.return_qpos[:7], 100), atol=1e-14)
            np.testing.assert_allclose([[p.tau for p in params[:7]] for params in packets],
                                       np.linspace(ff[:7], np.zeros(7), 100), atol=1e-14)
            self.assertIn("J6 -0.437°", owner.session.finished_detail())
            self.assertIn("J7 +0.175°", owner.session.finished_detail())
            self.assertFalse(owner.can.did_disable)
            owner.session.handle("tick")
            np.testing.assert_array_equal(arm.last_command[:7], arm.return_qpos[:7])
            owner.session.handle("command", "disable_supported", dict(epoch, externally_supported=True))
            self.assertEqual(arm.phase, "disabled", arm.failure)
            self.assertEqual(owner.can.events[-1], ("readback", (0,) * 8, True))

    def test_settled_anchor_is_the_operator_start_and_initial_capture_is_the_return(self):
        with collection_owner() as owner:
            owner.session.handle("command", "start")
            initial = owner.arm.start_qpos.copy()
            owner.session.handle("tick")
            owner.can.q[0] += .00025
            settled = owner.can.q.copy()
            owner.arm.last_command_time_s -= .02
            owner.session.handle("tick")
            self.assertEqual(owner.arm.phase, "active", owner.arm.failure)
            np.testing.assert_array_equal(owner.arm.start_qpos, settled)
            np.testing.assert_array_equal(owner.arm.physical_target, settled)
            np.testing.assert_array_equal(owner.arm.return_qpos, initial)
            self.assertEqual(owner.arm.captured_sample_time_ns, owner.arm.gravity.last_sample_ns)

    def test_stale_single_axis_after_disable_keeps_writer(self):
        with collection_owner() as owner:
            advance_to_active(owner)
            self.assertEqual(owner.arm.phase, "active", owner.arm.failure)
            epoch = {"start_epoch": owner.arm.epoch}
            owner.session.handle("finish_return", True, epoch)
            run_return_frames(owner)
            self.assertEqual(owner.arm.phase, "finished", owner.arm.failure)
            owner.audit.old_final_receipt = True
            owner.session.handle("command", "disable_supported", dict(epoch, externally_supported=True))
            self.assertEqual(owner.arm.phase, "stop_unconfirmed", owner.arm.failure)
            self.assertIn("after the disable", owner.arm.failure)
            self.assertTrue(owner.lease.held)
            self.assertFalse(owner.audit.closed)
            self.assertEqual(owner.can.events.count(("disable",)), 1)

    def test_measured_gripper_overload_latches_before_the_next_mit_batch(self):
        with collection_owner() as owner:
            advance_to_active(owner)
            self.assertEqual(owner.arm.phase, "active", owner.arm.failure)
            before = len(owner.can.packets)
            owner.audit.jaw_torque = -.351
            owner.session.handle("move_position", owner.arm.physical_target.copy(),
                                 dict(start_epoch=owner.arm.epoch, command_seq=1, **native.fresh_metadata()))
            self.assertEqual(owner.arm.phase, "stop_unconfirmed")
            self.assertIn("J8", owner.arm.failure)
            self.assertEqual(len(owner.can.packets), before)
            self.assertTrue(owner.lease.held)
