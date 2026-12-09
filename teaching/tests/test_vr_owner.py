"""Exercise the real single CAN owner with the existing simulated SDK."""
from threading import Barrier, Event, Thread, current_thread
from types import SimpleNamespace
from unittest.mock import patch
import time

import numpy as np
import pytest

from test_split_control import fixtures, split, SplitCan, ModeAudit
from openarm_motor_manager import Arm, LeftArm, RightArm, Robot, errors


def test_vr_jaw_and_arm_cancel_inflight_goals():
    with patch.object(fixtures, "Can", SplitCan), patch.object(fixtures.native.Config, "gripper", True), \
         patch.object(fixtures, "Audit", ModeAudit), patch.object(fixtures.follower, "TeleopDriver",
         split.SplitTeleopDriver), fixtures.collection_owner() as owner:
        arm = owner.arm
        arm.vr_mode = True
        arm_session = split.SplitSession(lambda: arm, lambda *args: None)
        left = LeftArm(arm_session)
        robot = Robot(left=left)
        assert robot.enable_left().values == {"left": "ready"}
        arm_session.handle("tick")
        arm_session.handle("tick")
        assert arm.phase == "active", arm.failure
        observe = arm.gravity.observe
        arm.gravity.observe = lambda q,s,v,arm_only: observe(q,s,v)
        arm.audit.MAX_AGE_NS = 100_000_000
        arm.audit.clock_ns = time.time_ns
        arm.audit._receive = lambda: None
        stamp = time.time_ns()
        arm.group_feedback.stamps[:] = [stamp]*8
        with patch.object(arm, "fetch_state", side_effect=AssertionError("Unexpected CAN read")):
            assert len(left.get_all_status()) == 8
            assert left.get_status(8).error_code == 1
            assert left.get_motor_config(8)["send_id"] == 8
            with pytest.raises(errors.InvalidMotorIDError):
                left.get_status(0)
        meta = dict(start_epoch=arm.epoch, command_time_ns=stamp, sample_time_ns=stamp,
                    command_seq=1, target_seq=1, vr_until_ns=time.monotonic_ns()+100_000_000)
        opening = arm.jaw_reference
        assert left.set_gripper(opening-.04, **meta)
        assert not left.set_gripper(opening-.04, **meta)
        assert arm.jaw_goal < opening
        arm.vr_jaw_until = time.monotonic_ns()-1
        arm.jaw_sent_at -= .02
        arm_session.handle("jaw_tick")
        assert arm.jaw_reference == arm.jaw_goal == opening and arm.jaw_velocity == 0
        arm_session.handle("jaw_target", opening-.04, dict(meta,command_seq=2))
        arm_session.handle("jaw_target", opening, dict(meta,command_seq=3,vr_hold=True))
        assert arm.jaw_goal == opening
        held = arm.physical_target[:7].copy()
        result = robot.move_joints_mit(left=dict(positions=held+.0001, **meta))
        assert not result.ok and "left" in result.errors  # Released target became a hold.
        assert arm.phase == "active", arm.failure
        np.testing.assert_array_equal(held,arm.physical_target[:7])
        arm_session.handle("move_position", held+.0001, dict(meta,command_seq=2,target_seq=4,
                                                            vr_until_ns=time.monotonic_ns()-1))
        np.testing.assert_array_equal(held,arm.physical_target[:7])
        assert robot.finish_return(left=dict(start_epoch=arm.epoch)).ok
        fixtures.run_return_frames(SimpleNamespace(arm=arm,session=arm_session))
        assert not robot.disable_all(left=dict(start_epoch=arm.epoch, externally_supported=False)).ok
        assert arm.phase == "finished"
        assert robot.disable_all(left=dict(start_epoch=arm.epoch, externally_supported=True)).ok
        assert arm.phase=="disabled",arm.failure
        assert all(m.error_code == 0 for m in left.get_all_status().values())
        assert robot.shutdown().ok


def test_vr_does_not_inherit_keyboard_or_hand_guidance_signoff(monkeypatch):
    from follower import read_field_plan, FieldPreflightError
    monkeypatch.setenv("OPENARM_LEFT_HARDWARE_AUTHORIZED","1")
    with pytest.raises(FieldPreflightError,match="承载配置核验记录"):
        read_field_plan()


def test_uncommissioned_right_cannot_start_or_borrow_left(monkeypatch):
    monkeypatch.delenv("OPENARM_RIGHT_CONFIG", raising=False)
    session = split.SplitSession(lambda: pytest.fail("unexpected start"), lambda *args: None)
    left, right = LeftArm(session), RightArm()
    assert left.path != right.path and not right.calibrated and not right.hardware_enabled
    with pytest.raises(errors.ConfigFileError):
        Arm("right", config=left.path)
    with pytest.raises(errors.ConfigurationError):
        RightArm(session)
    robot = Robot(left=left, right=right)
    result = robot.enable_all()
    assert not result.ok and not result.values
    assert isinstance(result.errors["right"], errors.MotorCalibrationError)
    start = {"event": "command", "value": "start"}
    result = robot.handle(left=start, right=start)
    assert not result.values and isinstance(result.errors["right"], errors.MotorCalibrationError)
    assert not session.start_seen
    assert robot.shutdown().ok


def test_arm_sample_age_and_groups_are_independent(monkeypatch):
    now = 1_000_000_000
    monkeypatch.setattr(time, "time_ns", lambda: now)
    def sample(position, stamp):
        reading = split.AxisState(position, .2, .3, 30, 31, 1)
        return split.Sample((reading,)*8, (stamp,)*8)
    owner = SimpleNamespace(phase="active", failure=None, feedback_age_ns=100_000_000,
                            joint_offsets=[.1]*8, verified_arm=sample(.5, now-100_000_001),
                            verified_jaw=sample(.7, now-4))
    arm = Arm("left", SimpleNamespace(arm=owner, side="left", interface="can1"))
    status = arm.get_all_status()
    assert not status[1].fresh and status[1].position == pytest.approx(.4)
    assert status[8].fresh and status[8].age_ns == 4 and status[8].position == pytest.approx(.6)
    assert (status[8].torque, status[8].t_rotor) == (.3, 31)
    owner.failure = "lost feedback"
    assert not arm.get_status(8).fresh


def test_two_sessions_preserve_side_epoch_and_partial_failure(tmp_path):
    together = Barrier(2, timeout=3)

    class Session:
        def __init__(self, side, interface):
            self.side, self.interface = side, interface
            self.arm = SimpleNamespace(phase="idle")
            self.last_error = None
            self.calls = []
            self.threads = []

        def handle(self, event, value, metadata):
            self.threads.append(current_thread())
            together.wait()
            self.calls.append((event, value, metadata))
            if event == "command" and value == "start":
                self.arm.phase = "active"
            if event == "move_position" and self.side == "right":
                self.last_error = split.SafetyFault("missing", code="timeout", joints=(2, 8))
                self.arm.phase = "stop_unconfirmed"
            return True

        def cleanup(self):
            self.threads.append(current_thread())
            return self.arm.phase != "stop_unconfirmed"

    cfg = tmp_path / "right.yaml"
    cfg.write_text("can_interface: {right_arm: can0}\nright_safe: {calibration_verified: true, "
                   "hardware_enabled: true, calibration_reference: simulated-right.yaml}\n")
    a, b = Session("left", "can1"), Session("right", "can0")
    with pytest.raises(errors.MotorCalibrationError):
        Arm("right", b, config=cfg)
    (tmp_path / "simulated-right.yaml").write_text("side: right\n")
    left, right = LeftArm(a), RightArm(b, config=cfg)
    with pytest.raises(errors.ConfigurationError):
        Robot(left=right, right=left)
    robot = Robot(left=left, right=right)
    assert robot.enable_all().ok
    meta = {"start_epoch": "R", "command_time_ns": 123, "sample_time_ns": 112, "vr_until_ns": 456}
    assert robot.handle(left={"event": "tick"}, right={"event": "jaw_tick", "metadata": meta}).ok
    assert a.calls[-1] == ("tick", None, None)
    assert b.calls[-1] == ("jaw_tick", None, meta)
    def observe(session):
        session.threads.append(current_thread())
        together.wait()
        return session.side
    with patch.object(left, "get_all_status", lambda: observe(a)), \
         patch.object(right, "get_all_status", lambda: observe(b)):
        assert robot.get_all_status().values == {"left": "left", "right": "right"}
    result = robot.move_joints_mit(left=dict(positions=[.1]*7, start_epoch="L"),
                                   right=dict(positions=[.2]*7, start_epoch="R"))
    assert a.calls[-1][1:] == ([.1]*7, {"start_epoch": "L"})
    assert b.calls[-1][1:] == ([.2]*7, {"start_epoch": "R"})
    assert not result.ok and result.values == {"left": True}
    error = result.errors["right"]
    assert isinstance(error, errors.MotorTimeoutError) and error.side == "right"
    assert error.joint == 2 and error.joints == (2, 8)
    stopped = robot.shutdown()
    assert stopped.values == {"left": True} and isinstance(stopped.errors["right"], errors.MotorFaultError)
    assert robot.shutdown() is stopped
    assert a.threads[0] is not b.threads[0]
    for session in (a, b):
        thread = session.threads[0]
        assert session.threads == [thread]*5 and not thread.is_alive()
    assert isinstance(robot.get_right_status().errors["right"], errors.ConnectionLostError)


def test_busy_owner_rejects_reentry_without_blocking_peer_or_queuing():
    entered, release = Event(), Event()
    calls, results = [], []

    def handle_left(event):
        calls.append(event)
        results.append(robot.shutdown())
        entered.set()
        assert release.wait(3)

    def side(name, handler):
        return SimpleNamespace(side=name, interface=name, session=object(), last_error=None,
                               handle=handler, close=lambda: True)

    robot = Robot(left=side("left", handle_left), right=side("right", lambda event: event))
    caller = Thread(target=lambda: results.append(robot.handle(left={"event": "tick"})))
    caller.start()
    try:
        assert entered.wait(3)
        assert isinstance(results[0].errors["left"], errors.InvalidParameterError)
        result = robot.handle(left={"event": "tick"}, right={"event": "jaw_tick"})
        assert result.values == {"right": "jaw_tick"}
        assert isinstance(result.errors["left"], errors.InvalidParameterError)
        assert "busy" in str(result.errors["left"])
    finally:
        release.set()
        caller.join(3)
        assert robot.shutdown().ok
    assert results[1].ok and calls == ["tick"]
