"""Offline PICO gear selection and seven-axis reference speeds."""
import time
from unittest.mock import patch

import numpy as np
import pyarrow as pa
import pytest

from test_left_collection import AcknowledgingBus, Bus, T0, event
from test_vr import P, Q, hand
import arm_smoother as smoother
from joint_reference import JAW_FULL_RATE_LEAD, JAW_LEAD, vr_arm_reference, vr_empty_full_speed
from openarm_motor_manager.config.left import VR_ARM_FEEDBACK_S
from teleop_limits import (
    JAW_ACCEL, JAW_SPEED, VR_ARM_BUDGET_S, VR_ARM_FULL_SPEED_DEG_S, VR_ARM_MAX_LEAD_RAD,
    VR_ARM_RAMP_S, target_limits,
)
from vr_link import Link
from vr_node import Session, Teleop
from vr_pose import FRAME_NS


def _dq(meta):
    values = [meta[f"vr_dq{i}"] for i in range(1, 8)]
    assert all(type(v) is float and np.isfinite(v) for v in values)
    return np.array(values)


def test_arm_and_jaw_feedback_budgets():
    # Peak paired encoder/command differences in 6,448 historical samples.
    lag = np.deg2rad([.45837, .20643, .11603, .69221, .27408, .49512, .42955])
    assert VR_ARM_FULL_SPEED_DEG_S == (2.9, 4., 4.4, 1.9, 3.7, 2.7, 3.)
    assert np.all(lag + np.deg2rad(VR_ARM_FULL_SPEED_DEG_S) * VR_ARM_BUDGET_S <= VR_ARM_MAX_LEAD_RAD)
    assert JAW_SPEED == .017 and JAW_ACCEL == .05
    assert JAW_SPEED * .1 + JAW_SPEED**2 / (2*JAW_ACCEL) + smoother.ENCODER_BIN <= JAW_LEAD - JAW_FULL_RATE_LEAD


@pytest.mark.parametrize("reverse", [False, True])
@pytest.mark.parametrize("direction", [-1, 1])
def test_empty_advance_keeps_room_for_feedback_and_braking(reverse, direction):
    loaded = np.deg2rad(VR_ARM_FULL_SPEED_DEG_S)
    a = loaded / VR_ARM_RAMP_S
    dt = smoother.DT
    fast = vr_empty_full_speed(loaded, dt)
    np.testing.assert_allclose(fast * (dt + VR_ARM_FEEDBACK_S) + fast**2 / (2*a), VR_ARM_MAX_LEAD_RAD)
    assert np.all(fast > loaded)
    q = Q[:7].copy()
    lead = VR_ARM_MAX_LEAD_RAD * np.linspace(.1, 1, 7)
    measured = q - direction * lead
    target = q + (-direction if reverse else direction) * .1
    proposed, _ = vr_arm_reference(q, target, measured, direction*fast, fast, fast, dt,
                                   empty_brake_accel=a)
    outgoing = direction * (proposed - q) / dt
    assert np.all(outgoing >= 0) and outgoing[-1] == 0
    assert np.all(lead + outgoing * (dt + VR_ARM_FEEDBACK_S) + outgoing**2 / (2*a)
                  <= VR_ARM_MAX_LEAD_RAD + 1e-12)
    retreat, _ = vr_arm_reference(q, measured, measured, np.zeros(7), fast, fast, dt,
                                  empty_brake_accel=a)
    assert np.all(direction*(retreat-q) < 0)


@pytest.mark.parametrize("confirmed", [False, True])
def test_only_owner_confirmation_selects_both_empty_gear_limits(confirmed):
    from split_control import reference_velocity
    clock = [T0]
    target = smoother.build_qpos_output(Q - np.r_[np.full(7, .22), 0.])
    def inputs():
        yield event("session", pa.array([dict(start_epoch="e", phase="active",
                    captured_qpos=Q.tolist(), captured_sample_time_ns=T0)]), vr_empty_confirmed=confirmed)
        for i in range(120):
            clock[0] += 20_000_000
            cmd = bus.outputs[-1][1][0].as_py()["qpos"]
            yield event("current_position", smoother.build_qpos_output([*cmd, Q[7]]),
                        start_epoch="e", sample_time_ns=clock[0])
            yield event("target_position", target, start_epoch="e", command_seq=i+1,
                        sample_time_ns=clock[0], vr_until_ns=clock[0]+FRAME_NS,
                        vr_speed_percent=10 if i<60 else 100, vr_empty_confirmed=not confirmed)
            yield event("tick", None)
        clock[0] += 110_000_000
        yield event("tick", None)

    bus = AcknowledgingBus(inputs())
    with patch.object(smoother.time, "time_ns", side_effect=lambda:clock[0]), \
            patch.object(smoother.time, "monotonic_ns", side_effect=lambda:clock[0]):
        smoother.run(bus, target_limits(), vr=True)
    packets = [meta for k, _, meta in bus.outputs if k == "move_position_right"]
    loaded = np.deg2rad(VR_ARM_FULL_SPEED_DEG_S)
    ceiling = vr_empty_full_speed(loaded, smoother.DT) if confirmed else loaded
    for idx, fraction in [(60, .1), (120, 1.)]:
        np.testing.assert_allclose(-_dq(packets[idx]), ceiling*fraction, atol=4.e-6)
        meta = dict(packets[idx], vr_empty_confirmed=not confirmed)
        for j in range(1,8):
            meta[f"vr_dq{j}"] = 1.
        np.testing.assert_allclose(reference_velocity(meta, np.ones(7), empty=confirmed), ceiling*fraction)
    assert bool(packets[-1]["vr_until_ns"]) is not confirmed
    if confirmed:
        np.testing.assert_array_equal(_dq(packets[-1]), 0.)


def test_speed_uses_fresh_right_a_edges_only():
    link = Link("left")

    def frame(button):
        link.accept({"hands": {"left": hand()}, "right_a": button}, time.monotonic_ns())
        return link.speed_percent

    assert [frame(a) for a in (True, False, True, True, False, True)] == [10, 10, 100, 100, 100, 10]
    assert frame(False) == 10
    assert frame(True) == 100
    assert frame(None) == 10
    assert frame(True) == 10
    assert frame(False) == 10
    assert frame(1) == 10
    assert frame(True) == 10
    frame(False)
    assert frame(True) == 100
    link.lost()
    assert link.speed_percent == frame(True) == 10
    frame(False)
    frame(True)
    link.accept({"hands": {"left": hand()}, "right_a": False}, time.monotonic_ns()-FRAME_NS-1)
    assert link.speed_percent == 10 and link.read("left") is None


def test_session_sends_rate_to_arm_only(tmp_path):
    bus = Bus([])
    link = Link("left")
    session = Session(bus, link, tmp_path)
    session.phase, session.record_state = "active", "ready"
    limits = target_limits()
    control = session.teleop = Teleop(bus.send_output, limits, None, "e")
    control.pose, control.q, control.jaw = P, Q, .4
    with patch("vr_node.solve_waypoint", return_value=Q):
        for grip, button in [(False, False), (True, False), (True, True), (True, True), (True, False), (True, True)]:
            link.accept({"hands": {"left": hand(grip=grip)}, "right_a": button}, time.monotonic_ns())
            control.stamp = control.jaw_stamp = time.time_ns()
            session.tick()
    rates = [m["vr_speed_percent"] for k, _, m in bus.outputs if k == "target_position"]
    assert rates == [10, 100, 100, 100, 10]
    assert {k for k, _, _ in bus.outputs} == {"target_position", "jaw_target"}
    for k, v, m in bus.outputs:
        if k == "jaw_target":
            assert "vr_speed_percent" not in m and v[0].as_py() == pytest.approx(limits[7, 1])


def test_vr_speed_ramps_switches_and_holds_all_seven_axes():
    now = [T0]
    goal = smoother.build_qpos_output(Q - np.r_[np.full(7, .23), 0.])
    start = smoother.build_qpos_output(Q)

    def stream():
        yield event("session", pa.array([dict(start_epoch="e", phase="active",
                    captured_qpos=Q.tolist(), captured_sample_time_ns=T0)]))
        for i in range(80):
            now[0] += 20_000_000
            # The follower publishes eight measured axes, the smoother commands seven.
            dispatched = bus.outputs[-1][1][0].as_py()["qpos"]
            measured = smoother.build_qpos_output([*dispatched, Q[7]])
            yield event("current_position", measured, start_epoch="e", sample_time_ns=now[0])
            if i % 5 == 0:
                speed = [10, 100, 10, 100][i // 20]
                yield event("target_position", goal if i < 60 else start, start_epoch="e", command_seq=i+1,
                            sample_time_ns=now[0], vr_until_ns=now[0]+FRAME_NS, vr_speed_percent=speed)
            yield event("tick", None)
        yield event("target_position", pa.array([False]), start_epoch="e", command_seq=81, vr_hold=True)
        yield event("tick", None)

    bus = AcknowledgingBus(stream())
    with patch.object(smoother.time, "time_ns", side_effect=lambda: now[0]), \
            patch.object(smoother.time, "monotonic_ns", side_effect=lambda: now[0]):
        smoother.run(bus, target_limits(), vr=True)
    packets = [(v, m) for k, v, m in bus.outputs if k == "move_position_right"]
    q = np.array([v[0].as_py()["qpos"] for v, _ in packets])
    dq = np.array([_dq(m) for _, m in packets])
    assert [m["vr_speed_percent"] for _, m in packets] == [10] + [10]*20 + [100]*20 + [10]*20 + [100]*21
    np.testing.assert_array_equal(dq[[0, -1]], 0.)
    np.testing.assert_allclose(dq[1:], np.diff(q, axis=0) / smoother.DT, atol=4.e-6)
    speed = np.rad2deg(-np.diff(q, axis=0)) / smoother.DT
    assert speed.shape == (81, 7)
    fast = np.array(VR_ARM_FULL_SPEED_DEG_S)
    for tick, expected in [(19, fast/10), (39, fast), (59, fast/10), (79, -fast), (80, 0.)]:
        np.testing.assert_allclose(speed[tick], expected, atol=.0004)
    assert np.all(np.abs(speed) <= fast + .0004)
    assert np.all(np.abs(np.diff(speed[:-1], axis=0)) <= fast / VR_ARM_RAMP_S * smoother.DT + .001)
    assert np.all(speed[40] < speed[39]) and np.all(speed[40] > fast/10)


@pytest.mark.parametrize("direction", [-1., 1.])
def test_vr_feedback_limit_blocks_only_further_advance(direction):
    fast = np.deg2rad(VR_ARM_FULL_SPEED_DEG_S)
    command = Q[:7].copy()
    measured = command.copy()
    measured[3] -= direction * np.deg2rad(1.1304)
    proposed, velocity = vr_arm_reference(command, command+direction*.1, measured,
                                          direction*fast, fast, fast, smoother.DT)
    assert proposed[3] == command[3] and velocity[3] == 0.
    assert np.all(direction * (proposed-command)[[0, 1, 2, 4, 5, 6]] > 0.)
    retreat, _ = vr_arm_reference(proposed, measured, measured, velocity, fast, fast, smoother.DT)
    assert direction * (retreat[3]-proposed[3]) < 0.


def test_vr_velocity_is_cleared_on_missing_or_rejected_ack_and_expiry():
    now = [T0]
    goal = smoother.build_qpos_output(Q + np.r_[np.full(7, .05), 0.])
    hold = smoother.build_qpos_output(Q[:7])

    def stream():
        yield event("session", pa.array([dict(start_epoch="e", phase="active",
                    captured_qpos=Q.tolist(), captured_sample_time_ns=T0)]))
        yield event("target_position", goal, start_epoch="e", command_seq=1, sample_time_ns=T0,
                    vr_until_ns=T0+FRAME_NS, vr_speed_percent=100)
        yield event("dispatch_ack", hold, start_epoch="old", command_seq=1, accepted=True)
        yield event("tick", None)
        assert bus.outputs[-1][2]["command_seq"] == 1
        yield event("dispatch_ack", hold, start_epoch="e", command_seq=1, accepted=True)
        yield event("tick", None)
        yield event("dispatch_ack", hold, start_epoch="e", command_seq=2, accepted=False)
        now[0] += 20_000_000
        yield event("current_position", smoother.build_qpos_output(Q), start_epoch="e", sample_time_ns=now[0])
        yield event("tick", None)
        yield event("dispatch_ack", bus.outputs[-1][1], start_epoch="e", command_seq=3, accepted=True)
        yield event("tick", None)
        yield event("dispatch_ack", bus.outputs[-1][1], start_epoch="e", command_seq=4, accepted=True)
        now[0] = T0 + FRAME_NS
        yield event("tick", None)

    bus = Bus(stream())
    with patch.object(smoother.time, "time_ns", side_effect=lambda: now[0]), \
            patch.object(smoother.time, "monotonic_ns", side_effect=lambda: now[0]):
        smoother.run(bus, target_limits(), vr=True)
    packets = [m for k, _, m in bus.outputs if k == "move_position_right"]
    assert len(packets) == 5 and packets[-1]["vr_until_ns"] == 0
    dq = np.array([_dq(m) for m in packets])
    np.testing.assert_array_equal(dq[[0, 2, 4]], 0.)
    assert np.all(dq[[1, 3]] > 0.)
