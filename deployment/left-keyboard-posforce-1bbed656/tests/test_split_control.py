"""Exercise split group dispatch and group-local receipt expiry through the normal session."""
from types import SimpleNamespace
from unittest.mock import patch


import test_collection_owner as fixtures
import split_control as split


class Component:
    def __init__(self, can, indices):
        self.can, self.indices = can, indices
        self.sends = []

    def get_motors(self):
        def reading(i):
            return SimpleNamespace(get_send_can_id=lambda: i+1, get_position=lambda: self.can.q[i], get_velocity=lambda: 0.,
                get_torque=lambda: 0., get_state_tmos=lambda: 20, get_state_trotor=lambda: 20,
                get_error_code=lambda: int(self.can.enabled))
        return [reading(i) for i in self.indices]

    def mit_control_all(self, params):
        assert self.indices != [7]
        assert len(params) == len(self.indices)
        self.sends.append(list(params))
        if self.can.enabled:
            for i, p in zip(self.indices, params):
                self.can.q[i] = p.q


    def set_position(self, q, *, speed_rad_s, torque_pu):
        assert self.indices == [7] and speed_rad_s == 50.
        assert abs(torque_pu - .15/4.5) < 1e-9
        self.sends.append([SimpleNamespace(q=q)])
        if self.can.enabled:
            self.can.q[7] = q


class ModeAudit(fixtures.Audit):
    MAX_AGE_NS = 100_000_000

    def clock_ns(self):
        return split.time.time_ns()

    def _receive(self):
        return None

    def collect(self, kind, request):
        sample = super().collect(kind, request)
        if kind == "mode":
            assert self.can.jaw_mode == "POS_FORCE"
            return fixtures.replace(sample, values=(1,)*7+(4,))
        return sample


class SplitCan(fixtures.Can):
    def __init__(self, lease):
        super().__init__(lease)
        self.arm = Component(self, range(7))
        self.jaw = Component(self, [7])

    def init_arm_motors(self, types, tx, rx):
        assert len(tx) in (7, 8) and list(tx) == list(range(1, 1+len(tx)))
        assert list(rx) == list(range(17, 17+len(tx)))

    def init_gripper_motor(self, kind, tx, rx, mode):
        assert (kind, tx, rx, mode) == ("DM4310", 8, 24, "POS_FORCE")
        assert not self.enabled
        self.jaw_mode = mode

    def get_arm(self):
        return self.arm

    def get_gripper(self):
        return self.jaw


def test_separate_groups_and_shared_disable():
    with patch.object(fixtures, "Can", SplitCan), patch.object(fixtures.native.Config, "gripper", True), patch.object(fixtures, "Audit", ModeAudit), \
         patch.object(fixtures.follower, "TeleopDriver", split.SplitTeleopDriver), fixtures.collection_owner() as owner:
        arm, can = owner.arm, owner.can
        events = []
        session = split.SplitSession(lambda: arm, lambda *args: events.append(args))
        session.handle("command", "start")
        session.handle("tick")
        session.handle("tick")
        assert arm.phase == "active", arm.failure
        audit = owner.audit
        audit.MAX_AGE_NS = 100_000_000
        audit.clock_ns = split.time.time_ns
        audit._receive = lambda: None
        now = audit.clock_ns()
        inputs = dict(start_epoch=arm.epoch, command_time_ns=now, sample_time_ns=now, command_seq=1, target_seq=1)
        oracle = arm.gravity.observe
        arm.gravity.observe = lambda q,s,v,arm_only: oracle(q,s,v)
        # J8 is stale; the same time slice still accepts a seven-joint hold.
        arm.group_feedback.stamps[7] = now-110_000_000
        n, j = len(can.arm.sends), len(can.jaw.sends)
        session.handle("jaw_tick")
        session.handle("move_position", arm.physical_target[:7], inputs)
        assert arm.phase == "active", arm.failure
        assert (len(can.arm.sends), len(can.jaw.sends)) == (n+1, j)
        assert events[-1][0] == "action" and len(events[-1][1]["qpos"]) == 8
        # Now only J8 has a current reading.
        arm.group_feedback.stamps[:7] = [now-110_000_000]*7
        arm.group_feedback.stamps[7] = now
        session.handle("move_position", arm.physical_target[:7], dict(inputs, command_seq=2))
        session.handle("jaw_target", arm.jaw_reference-.05, inputs)
        arm.jaw_sent_at -= .02
        session.handle("jaw_tick")
        assert arm.phase == "active", arm.failure
        assert (len(can.arm.sends), len(can.jaw.sends)) == (n+1, j+1)
        assert can.jaw.sends[-1][0].q < arm.start_qpos[7]
        session.handle("finish_return", True, inputs)
        assert arm.phase == "returning", arm.failure
        fixtures.run_return_frames(SimpleNamespace(arm=arm, session=session))
        assert arm.phase == "finished", arm.failure
        session.handle("command", "disable_supported", dict(inputs, externally_supported=True))
        assert arm.phase == "disabled", arm.failure
        assert all(v.error_code == 0 for v in arm.sample.values)

def test_arm_smoother_consumes_seven_angle_ack_without_any_jaw_event():
    import sys
    import types
    import pyarrow as pa
    from test_left_collection import AcknowledgingBus, event, module, target_limits
    with patch.dict(sys.modules, {"dora": types.ModuleType("dora")}):
        smoother = module("split_smoother", "collection/arm_smoother.py")
    t = split.time.time_ns()
    q = [.1, -.1, .2, .8, .1, 0., -.1, .2]
    meta = dict(start_epoch="split", sample_time_ns=t)
    session = dict(start_epoch="split", phase="active", captured_qpos=q, captured_sample_time_ns=t)
    goal = q.copy()
    goal[0] += .01
    bus = AcknowledgingBus([event("session", pa.array([session])),
                             event("target_position", smoother.build_qpos_output(goal), command_seq=1, **meta),
                             event("tick", None)])
    with patch.object(smoother.time, 'time_ns', return_value=t):
        smoother.run(bus, target_limits())
    motion = [p[0].as_py()["qpos"] for name, p, _ in bus.outputs if name == "move_position_right"]
    assert len(motion) == 2 and all(len(p) == 7 for p in motion)
    assert motion[1][0] > motion[0][0]

def test_posforce_write_ack_is_never_a_mode_readback():
    import time
    import pytest
    from dora_openarm.left_reply_audit import NativeReplyAudit, SafetyFault
    for include_readback in (True, False):
        audit = NativeReplyAudit.__new__(NativeReplyAudit)
        audit.sdk = fixtures.native.sdk
        audit.sock = object()
        audit.expected_modes = (1,)*7+(4,)
        audit.monotonic = time.monotonic
        audit.clock_ns = time.time_ns
        frames = [(7, bytes.fromhex("0800550a04000000"))]
        frames += [(i, bytes([i+1,0,0x33,10,v,0,0,0])) for i,v in enumerate(audit.expected_modes)
                   if i != 7 or include_readback]
        def receive():
            if frames:
                return (*frames.pop(0), time.time_ns())
        audit._receive = receive
        with patch("dora_openarm.left_reply_audit.select.select", return_value=([audit.sock],[],[])):
            if include_readback:
                assert audit.collect("mode",lambda: None).values == audit.expected_modes
            else:
                with pytest.raises(SafetyFault, match="Missing fresh mode"):
                    audit.collect("mode",lambda: None)


def test_reviewed_posforce_request_uses_plan_and_device_limits():
    from dataclasses import replace

    def initialize(arm, **kwargs):
        arm.plan = kwargs["support_plan"]
        arm.gripper_posforce_limits = [50., kwargs["device_limit"]]

    previous = fixtures.native.PLAN
    previous = replace(previous, torque_limits=(*previous.torque_limits[:7], .50))
    reviewed = replace(previous, gripper_feedback_limit_nm=1.)
    with patch.object(split.TeleopDriver, "__init__", initialize):
        assert split.SplitTeleopDriver(support_plan=previous, device_limit=1.).gripper_posforce_limits[1] == .20
        assert split.SplitTeleopDriver(support_plan=reviewed, device_limit=1.).gripper_posforce_limits[1] == .50
        assert split.SplitTeleopDriver(support_plan=reviewed, device_limit=.40).gripper_posforce_limits[1] == .40


def test_active_jaw_speed_check_after_closing():
    import numpy as np
    import pytest

    # Closed target reached; positive encoder speed is opposite the close command.
    arm = object.__new__(split.SplitTeleopDriver)
    arm.config = fixtures.native.Config()
    arm.plan = fixtures.native.PLAN
    arm.jaw_goal, arm._jaw_direction = .0757, -1
    q = np.array([.1, -.1, .2, .8, .1, 0., -.1, arm.jaw_goal])
    state = dict(qpos=q, qvel=np.zeros(8), qtorque=np.zeros(8))
    sample = SimpleNamespace(values=())
    arm.group_feedback = SimpleNamespace(poll=lambda *_: sample)
    arm._state_from_motor_values = lambda _: state
    for speed in (.124542, -.20, .20):
        state["qvel"][7] = speed
        assert arm.group_state(split.JAW)[0] is sample
    for speed in (-.200001, .200001):
        state["qvel"][7] = speed
        with pytest.raises(split.SafetyFault, match="outside 0.200000"):
            arm.group_state(split.JAW)

def test_query_reply_reaches_smoother_on_next_tick_without_waiting_for_publish_timer():
    import numpy as np
    from dataclasses import replace

    with patch.object(fixtures, "Can", SplitCan), patch.object(fixtures.native.Config, "gripper", True), patch.object(fixtures, "Audit", ModeAudit), \
         patch.object(fixtures.follower, "TeleopDriver", split.SplitTeleopDriver), fixtures.collection_owner() as owner:
        events = []
        session = split.SplitSession(lambda: owner.arm, lambda *args: events.append(args))
        for name, value in (("command", "start"), ("tick", None), ("tick", None)):
            session.handle(name, value)
        arm = owner.arm
        now = [split.time.time_ns()]
        with patch.object(split.time, "time_ns", side_effect=lambda: now[0]):
            arm.group_feedback.stamps[:] = [now[0]-110_000_000]*8
            events.clear()
            session.handle("request_position")
            assert not [e for e in events if e[0] in ("smoother_position", "arm_position")]
            received_ns = now[0]+3_000_000
            frames = [(i, i, received_ns+i*1000) for i in range(7)]
            arm.audit._receive = lambda: frames.pop(0) if frames else None
            arm.audit._decode = lambda i, data, kind: replace(arm.group_feedback.values[i],
                                                             position=float(owner.can.q[i]))
            now[0] += 20_000_000
            session.handle("tick")
            feed = [e for e in events if e[0] == "smoother_position"]
            assert len(feed) == 1
            np.testing.assert_array_equal(feed[0][1]["qpos"][:7], owner.can.q[:7])
            assert feed[0][2]["sample_time_ns"] == received_ns
            assert arm.group_feedback.stamps[7] < now[0]-100_000_000
            session.handle("tick")  # The same sample is never retimestamped or republished.
            assert len([e for e in events if e[0] == "smoother_position"]) == 1
            now[0] += 100_000_000
            session.handle("tick")
            assert len([e for e in events if e[0] == "smoother_position"]) == 1
            assert arm.phase == "active"


def test_episode25_expired_source_drops_unsent_step_and_ack_supplies_fresh_encoder_data():
    import sys
    import types
    import pyarrow as pa
    from dataclasses import replace
    from test_left_collection import Bus, event, module, target_limits

    with patch.dict(sys.modules, {"dora": types.ModuleType("dora")}):
        smoother = module("source_feedback_smoother", "collection/arm_smoother.py")
    with patch.object(fixtures, "Can", SplitCan), patch.object(fixtures.native.Config, "gripper", True), patch.object(fixtures, "Audit", ModeAudit), \
         patch.object(fixtures.follower, "TeleopDriver", split.SplitTeleopDriver), fixtures.collection_owner() as owner:
        output = []
        session = split.SplitSession(lambda: owner.arm, lambda *args: output.append(args))
        for name, value in (("command", "start"), ("tick", None), ("tick", None)):
            session.handle(name, value)
        arm = owner.arm
        clock = [split.time.time_ns()]
        arm.group_feedback.poll = lambda *_: replace(arm.sample, receipt_ns=(clock[0]-2_000_000,)*8)
        observe = arm.gravity.observe
        arm.gravity.observe = lambda q,s,v,arm_only: observe(q,s,v)
        capture = dict(start_epoch=arm.epoch, phase="active", captured_qpos=arm.physical_target.tolist())
        original_source = clock[0]-186_574_647

        def events():
            yield event("session", pa.array([capture]))
            yield event("current_position", smoother.build_qpos_output(arm.physical_target),
                        start_epoch=arm.epoch, sample_time_ns=original_source)
            yield event("tick", None)
            _, packet, meta = bus.outputs[-1]
            clock[0] += 15_710_614
            before = len(owner.can.arm.sends)
            session.handle("move_position", packet[0].as_py()["qpos"], meta)
            assert arm.phase == "active", arm.failure
            assert len(owner.can.arm.sends) == before
            _, payload, ack = [e for e in output if e[0] == "dispatch_ack"][-1]
            assert ack["accepted"] is False
            assert ack["feedback_time_ns"] == clock[0]-2_000_000
            yield event("dispatch_ack", pa.array([payload]), **ack)
            clock[0] += 20_000_000
            yield event("tick", None)
            _, packet, meta = bus.outputs[-1]
            assert meta["command_seq"] == 2
            assert meta["sample_time_ns"] == ack["feedback_time_ns"]
            assert clock[0]-meta["sample_time_ns"] == 22_000_000
            session.handle("move_position", packet[0].as_py()["qpos"], meta)
            assert arm.phase == "active", arm.failure
            assert len(owner.can.arm.sends) == before+1
            assert [e for e in output if e[0] == "dispatch_ack"][-1][2]["accepted"] is True

        bus = Bus(events())
        with patch.object(split.time, "time_ns", side_effect=lambda: clock[0]):
            smoother.run(bus, target_limits())
