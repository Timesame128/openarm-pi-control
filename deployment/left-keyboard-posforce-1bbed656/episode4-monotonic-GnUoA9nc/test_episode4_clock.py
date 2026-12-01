"""Hand-guiding, storage and finite replay without opening a real CAN device."""
from contextlib import contextmanager
from dataclasses import replace
from pathlib import Path
import sys
from threading import Event
import time
import types
from unittest.mock import patch

import numpy as np
import pytest

import test_collection_owner as fixtures
from test_split_control import Component, ModeAudit, SplitCan

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"nodes/dora-openarm-smoother/src"))
with patch.dict(sys.modules, {"dora": types.ModuleType("dora")}):
    from drag_driver import DragDriver, bounded_torque_param
    from drag_follower import DragSession
from drag_trajectory import DragTrajectory, ReplayPlan
from dora_openarm.left_reply_audit import AxisState, Sample, SafetyFault
from dora_openarm.left_safe_driver import CONTROL_TO_QUERY_GAP_S


class HandComponent(Component):
    def get_motors(self):
        motors = super().get_motors()
        for motor, i in zip(motors, self.indices):
            motor.get_motor_type = lambda axis=i: fixtures.native.MOTOR_TYPES[axis]
        return motors

    def mit_control_all(self, params):
        assert len(params) == 7
        self.sends.append(params.copy())


class HandCan(SplitCan):
    def __init__(self, lease):
        super().__init__(lease)
        self.arm = HandComponent(self, range(7))


@contextmanager
def drag_owner():
    with patch.object(fixtures, "Can", HandCan), patch.object(fixtures.native.Config, "gripper", True), \
         patch.object(fixtures, "Audit", ModeAudit), patch.object(fixtures.follower, "TeleopDriver", DragDriver), \
         patch.object(DragDriver, "_gravity", return_value=np.full(7, .05)), fixtures.collection_owner() as owner:
        yield owner


class Clock:
    def __init__(self):
        self.wall, self.mono = time.time_ns(), time.monotonic()

    def advance(self, seconds=.02):
        self.wall += round(seconds*1e9)
        self.mono += seconds


def feedback(owner, clock):
    code = int(owner.can.enabled)
    velocity = getattr(owner.can, "velocity", np.zeros(8))
    values = tuple(AxisState(float(q), float(v), 0., 20, 20, code) for q, v in zip(owner.can.q, velocity))
    return Sample(values, (clock.wall-1_000_000,)*8)


def test_trajectory_storage_and_reverse_forward_retime(tmp_path):
    trajectory = DragTrajectory(np.zeros(8))
    for i in range(6):
        trajectory.append(1_000_000_000+i*20_000_000, np.full(8, .1*i), .2+.01*i)
    path = tmp_path/"drag.npz"
    trajectory.save(path)
    restored = DragTrajectory.load(path, np.zeros(8))
    np.testing.assert_array_equal(restored.positions, trajectory.positions)
    with pytest.raises(FileExistsError):
        trajectory.save(path)
    with pytest.raises(ValueError, match="offsets"):
        DragTrajectory.load(path, np.ones(8))
    limits = np.tile([-1.,1.], (8,1))
    vmax, accel = np.full(8,.04), np.full(8,.14)
    current = np.r_[np.full(7,.5), .25]
    replay = ReplayPlan(restored, current, vmax, accel, limits)
    np.testing.assert_allclose(replay.sample(0.), current)
    np.testing.assert_allclose(replay.sample(replay.return_duration), np.r_[np.zeros(7), .2])
    np.testing.assert_allclose(replay.sample(replay.duration+100), np.r_[np.full(7,.5), .25])
    dt = np.diff(replay.times)
    velocity = np.diff(replay.positions, axis=0)/dt[:,None]
    assert np.max(abs(velocity)/vmax) <= 1.+1e-12
    changes = np.diff(np.vstack((np.zeros(8),velocity,np.zeros(8))),axis=0)
    acceleration_dt = np.r_[dt[0],(dt[:-1]+dt[1:])/2.,dt[-1]]
    assert np.max(abs(changes)/acceleration_dt[:,None]/accel) <= 1.+1e-12
    partial = tmp_path/"partial.npz"
    trajectory.save(partial, complete=False)
    with pytest.raises(ValueError, match="completed"):
        DragTrajectory.load(partial, np.zeros(8))


def test_isolated_fast_interval_does_not_stretch_all_recorded_dwells():
    trajectory=DragTrajectory(np.zeros(8))
    for i in range(201):
        q=np.zeros(8)
        q[0]=.04 if i>=100 else 0.
        trajectory.append(1_000_000_000+i*20_000_000,q,0.)
    speed,acc=np.full(8,.04),np.full(8,.14)
    plan=ReplayPlan(trajectory,trajectory.positions[-1],speed,acc,np.tile([-1.,1.],(8,1)))
    raw_times=np.r_[0.,2.+4.-np.arange(201)[::-1]*.02,2.+4.+np.arange(1,201)*.02]
    original_dt=np.diff(raw_times)
    dt=np.diff(plan.times)
    assert np.all(dt>=original_dt-1e-12)
    assert np.quantile(dt/original_dt,.5)<1.01
    assert plan.duration<20.  # Whole-run worst-case scaling would take >500 s.
    expected=np.vstack((trajectory.positions[-1],trajectory.positions[::-1],trajectory.positions[1:]))
    np.testing.assert_array_equal(plan.positions,expected)
    velocity=np.diff(plan.positions,axis=0)/dt[:,None]
    change=np.diff(np.vstack((np.zeros(8),velocity,np.zeros(8))),axis=0)
    window=np.r_[dt[0],(dt[:-1]+dt[1:])/2.,dt[-1]]
    assert np.max(abs(velocity)/speed)<=1.+1e-12
    assert np.max(abs(change)/window[:,None]/acc)<=1.+1e-12


@pytest.mark.parametrize(("pause_at_start", "start_at_beginning"), [(False, False), (True, False), (True, True)])
def test_drag_record_and_replay_once_then_supported_disable(tmp_path, pause_at_start, start_at_beginning):
    with drag_owner() as owner:
        emitted = []
        session = DragSession(lambda: owner.arm, lambda *x: emitted.append(x), tmp_path)
        session.handle("command", "start")
        session.handle("tick")
        session.handle("tick")
        arm = owner.arm
        arm.pause_at_start = pause_at_start
        arm.start_at_beginning = start_at_beginning
        assert arm.phase == "softening", arm.failure
        clock = Clock()
        arm.group_feedback.poll = lambda *_: feedback(owner, clock)
        arm._sleep = clock.advance
        with patch.object(time, "time_ns", side_effect=lambda:clock.wall), \
             patch.object(time, "monotonic", side_effect=lambda:clock.mono):
            for _ in range(105):
                clock.advance()
                session.handle("tick")
            assert arm.phase == "drag", arm.failure
            assert all(p.kp == p.kd == 0 for p in owner.can.arm.sends[-1])
            session.handle("command", "record", {"episode_number":0})
            directory=tmp_path/"episodes/0"
            directory.mkdir(parents=True)
            session.handle("record_result", "Recording", {"recorder_state":"recording"})
            initial=owner.can.q.copy()
            session.handle("command", "jaw_close")
            for i in range(60):
                owner.can.q[:7]=initial[:7]+.0002*i
                clock.advance()
                session.handle("tick")
            assert arm.recording and len(arm.trajectory.times)>50
            session.handle("command","finish_record")
            assert not arm.recording and arm.trajectory_path.is_file()
            t=DragTrajectory.load(arm.trajectory_path,arm.joint_offsets)
            np.testing.assert_allclose(t.positions[-1][:7], owner.can.q[:7])
            assert t.jaw_targets[-1]<t.jaw_targets[0]
            actions=[x for x in emitted if x[0]=="action"]
            assert len(actions)==len(t.times)
            np.testing.assert_allclose(actions[-1][1]["qpos"][:7],t.positions[-1][:7])
            assert actions[-1][2]["command_time_ns"]==t.times[-1]
            # Reuse the actual OpenArm writer on the emitted human trajectory.
            import pyarrow as pa
            import pyarrow.parquet as pq
            from test_left_collection import command, event, native_events, record
            streams = [command("start", episode_number=0, task_index=0)]
            for kind, value, meta in emitted:
                if kind in ("position", "action"):
                    stamp = meta["sample_time_ns"] if kind == "position" else meta["command_time_ns"]
                    if t.times[0] <= stamp <= t.times[-1]:
                        port = "arm_left_observation" if kind == "position" else "arm_left_action"
                        streams.append(event(port, pa.array([value]), **meta))
            for view in ("camera_main", "camera_wrist_left"):
                streams.append(next(e for e in native_events() if e.get("id") == view))
            streams.append(command("success"))
            dataset = record(tmp_path/"writer", streams)
            action_table = pq.read_table(dataset/"episodes/0/action/arms/left/state.parquet")
            obs_table = pq.read_table(dataset/"episodes/0/obs/arms/left/state.parquet")
            np.testing.assert_array_equal(np.asarray(action_table["qpos"].to_pylist())[:,:7],
                                          np.asarray(obs_table["qpos"].to_pylist())[:,:7])
            for _ in range(150):
                owner.can.q[7] = arm.jaw_reference
                clock.advance()
                session.handle("tick")
            assert arm.jaw_velocity == 0
            release_plan = Event()
            prepare = arm._prepare_replay

            def wait_for_release(*args):
                assert release_plan.wait(timeout=5)
                return prepare(*args)

            with patch.object(arm, "_prepare_replay", side_effect=wait_for_release):
                session.handle("command","replay")
                before = len(owner.can.arm.sends)
                try:
                    for _ in range(11):
                        clock.advance()
                        session.handle("tick")
                    assert arm.phase == "drag", arm.failure
                    assert len(owner.can.arm.sends) == before + 11
                finally:
                    release_plan.set()
                arm.pending_replay.result(timeout=5)
            clock.advance()
            session.handle("tick")
            assert arm.phase=="stiffening"
            for _ in range(20000):
                owner.can.q[:7]=arm.reference[:7]
                clock.advance()
                session.handle("tick")
                if arm.phase == "at_start":
                    assert pause_at_start
                    at_start = arm.reference.copy()
                    np.testing.assert_allclose(at_start[:7], t.positions[0][:7], atol=1e-10)
                    for _ in range(30):
                        owner.can.q[:7] = at_start[:7]
                        clock.advance()
                        session.handle("tick")
                        assert arm.phase == "at_start"
                        np.testing.assert_array_equal(arm.reference, at_start)
                    session.handle("command", "replay")
                    assert arm.phase == "replay"
                if arm.phase not in ("stiffening", "replay", "return_hold"):
                    break
            assert arm.phase=="hold",arm.failure
            np.testing.assert_allclose(arm.physical_target[:7],t.positions[-1][:7],atol=1e-10)
            replays=list(directory.glob("replay-*.npz"))
            assert len(replays)==1
            with np.load(replays[0]) as replay:
                assert bool(replay["complete"]) and len(replay["target"])>5
            for _ in range(10):
                owner.can.q[:7]=arm.reference[:7]
                clock.advance()
                session.handle("tick")
            assert len(list(directory.glob("replay-*.npz")))==1
            owner.can.q[:7]=arm.reference[:7]
            session.handle("command","disable_supported",{"start_epoch":arm.epoch,"externally_supported":True})
            assert arm.phase=="disabled",arm.failure
            assert all(v.error_code==0 for v in arm.sample.values)


def test_no_blind_send_after_control_heartbeat_gap(tmp_path):
    with drag_owner() as owner:
        session=DragSession(lambda:owner.arm, lambda *x:None, tmp_path)
        session.handle("command","start");session.handle("tick");session.handle("tick")
        arm=owner.arm
        before=len(owner.can.arm.sends)
        clock=Clock()
        arm.group_feedback.poll=lambda *_:feedback(owner,clock)
        with patch.object(time,"time_ns",side_effect=lambda:clock.wall), \
             patch.object(time,"monotonic",side_effect=lambda:clock.mono):
            clock.advance(.21)
            session.handle("tick")
            assert arm.phase=="stop_unconfirmed"
            assert len(owner.can.arm.sends)==before


def test_invalid_model_gravity_precedes_enable(tmp_path):
    with drag_owner() as owner:
        with patch.object(DragDriver,"_gravity",side_effect=SafetyFault("invalid model gravity")):
            session=DragSession(lambda:owner.arm,lambda *x:None,tmp_path)
            session.handle("command","start")
            assert owner.arm.phase=="aborted"
            assert ("enable",) not in owner.can.events


def test_over_budget_gravity_is_bounded_at_the_wire_instead_of_aborting():
    gravity_method = DragDriver._gravity
    with drag_owner() as owner:
        arm=owner.arm
        arm.start()
        arm.tick()
        arm.tick()
        cap=np.asarray(arm.plan.torque_limits[:7])
        demand=2*cap*np.array([-1.,1.,-1.,1.,-1.,1.,-1.])
        model=types.SimpleNamespace(_gravity_at_pose=lambda *args:demand,_gravity_data=None)
        with patch.object(arm,"gravity",model):
            raw=gravity_method(arm,arm.latest_state["qpos"])
        np.testing.assert_array_equal(raw,demand)
        arm._send_reference(arm.latest_state["qpos"],np.zeros(7),np.zeros(7),raw)
        assert arm.phase=="softening"
        import openarm_can as sdk
        for motor,param,budget in zip(arm.openarm.get_arm().get_motors(),owner.can.arm.sends[-1],cap):
            packet=sdk.CanPacketEncoder.create_mit_control_command(motor,param)
            data=bytes(packet.data)
            maximum=float(sdk.Motor.get_limit_param(motor.get_motor_type()).tMax)
            torque=(((data[6]&15)<<8)|data[7])*2*maximum/4095-maximum
            assert abs(torque)<=budget and param.kp==param.kd==0


def test_reviewed_drag_plan_is_required_before_constructing_driver(tmp_path):
    import yaml

    config = Path(__file__).resolve().parents[1] / "configs/left-safe-native.yaml"
    config_text = config.read_text(encoding="utf-8")
    config_text = config_text.replace("loaded_support_reference: null",
                                      "loaded_support_reference: keyboard load review", 1)
    config_text = config_text.replace("fault_handoff_reference: null",
                                      "fault_handoff_reference: keyboard stop review", 1)
    field = yaml.safe_load(config_text)
    field["left_safe"].update(hardware_enabled=True, calibration_verified=True)
    path = tmp_path / "field.yaml"
    driver = lambda *args, **kwargs: kwargs["support_plan"]
    factory = fixtures.follower.open_field_driver
    with patch.dict("os.environ", OPENARM_LEFT_CONFIG=str(path), OPENARM_LEFT_HARDWARE_AUTHORIZED="1"):
        path.write_text(yaml.safe_dump(field), encoding="utf-8")
        with pytest.raises(SafetyFault, match="承载配置核验记录.*停用交接核验记录"):
            factory(driver, drag=True)

        field["drag_support_plan"].update(loaded_support_reference="drag load review",
                                         fault_handoff_reference="drag stop review")
        path.write_text(yaml.safe_dump(field), encoding="utf-8")
        drag = factory(driver, drag=True)
        keyboard = factory(driver)
        assert drag.torque_limits[0] == 10.
        assert keyboard.torque_limits[0] == 2.95
        assert drag.torque_limits[1:7] == keyboard.torque_limits[1:7]
        assert drag.torque_limits[7] == field["gripper_posforce_limits"][1] == 2.
        assert keyboard.torque_limits[7] == .20
        assert drag.loaded_support_reference == "drag load review"
        assert drag.gripper_feedback_limit_nm == 2.50
        assert drag.gripper_contact_torque_nm == 1.00
        assert keyboard.gripper_feedback_limit_nm is None
        assert keyboard.gripper_contact_torque_nm is None


def test_drag_latches_contact_at_last_sent_jaw_target_and_opens_on_request(tmp_path):
    with drag_owner() as owner:
        arm = owner.arm
        arm.plan = replace(arm.plan, gripper_contact_torque_nm=1., gripper_feedback_limit_nm=2.50)
        arm.plan.validate(arm.config)
        with pytest.raises(SafetyFault, match="contact threshold"):
            replace(arm.plan, gripper_contact_torque_nm=2.50).validate(arm.config)
        events = []
        session = DragSession(lambda: arm, lambda *event: events.append(event), tmp_path)
        session.handle("command", "start")
        session.handle("tick")
        session.handle("tick")
        clock = Clock()
        torque = 0.

        def poll(*_):
            current = feedback(owner, clock)
            jaw = replace(current.values[7], torque=torque)
            return Sample(current.values[:7]+(jaw,), current.receipt_ns)

        def tick():
            clock.advance()
            session.handle("tick")

        arm.group_feedback.poll = poll
        with patch.object(time, "time_ns", side_effect=lambda: clock.wall), \
             patch.object(time, "monotonic", side_effect=lambda: clock.mono):
            for _ in range(105):
                tick()
            assert arm.phase == "drag", arm.failure
            torque = -1.05
            tick()
            assert arm.jaw_contact_torque is None
            session.handle("command", "jaw_close")
            session.handle("tick")  # The same J8 receipt predates the close request.
            assert arm.jaw_contact_torque is None
            torque = 1.05
            tick()
            assert arm.jaw_contact_torque is None
            torque = -.95
            before_closing = arm.jaw_reference
            tick()
            last_sent = arm.jaw_reference
            assert last_sent < before_closing
            torque = -1.05
            tick()
            assert arm.phase == "drag", arm.failure
            assert arm.jaw_contact_torque == torque
            assert arm.jaw_reference == arm.jaw_goal == last_sent
            assert arm.jaw_velocity == 0.
            assert any(event[0] == "session" and "已停止合拢" in event[1]["detail"] for event in events)
            session.handle("command", "jaw_close")
            tick()
            assert arm.jaw_reference == last_sent
            torque = 0.
            session.handle("command", "jaw_open")
            tick()
            assert arm.jaw_contact_torque is None
            assert arm.jaw_goal > arm.jaw_reference > last_sent
            torque = -2.51
            clock.advance()
            with pytest.raises(ValueError, match=r"±2\.50 Nm"):
                arm.tick()


def test_drag_contact_checks_the_configured_feedback_limit():
    with drag_owner() as owner:
        arm = owner.arm
        arm.plan = replace(arm.plan, gripper_feedback_limit_nm=2.50)
        arm.start()
        arm.tick()
        arm.tick()
        clock = Clock()
        current = feedback(owner, clock)
        wrist = replace(current.values[-1], torque=-2.40)
        arm.group_feedback.poll = lambda *_: Sample(current.values[:-1]+(wrist,), current.receipt_ns)
        with patch.object(time, "time_ns", side_effect=lambda: clock.wall):
            assert arm._feedback()
            wrist = replace(wrist, torque=-2.51)
            with pytest.raises(ValueError, match=r"±2\.50 Nm: -2\.5100 Nm"):
                arm._feedback()


def test_drag_replay_and_final_hold_use_the_selected_support_plan():
    with drag_owner() as owner:
        arm = owner.arm
        limits = (10., 1.5, 2.95, 2.95, .6, .6, .6, .20)
        arm.plan = replace(arm.plan, torque_limits=limits)
        arm.start()
        arm.tick()
        arm.tick()
        clock = Clock()
        arm.group_feedback.poll = lambda *_: feedback(owner, clock)
        arm._sleep = clock.advance
        demand = np.full(7, 20.)
        with patch.object(time, "time_ns", side_effect=lambda: clock.wall), \
             patch.object(time, "monotonic", side_effect=lambda: clock.mono), \
             patch.object(arm, "_gravity", return_value=demand):
            for _ in range(105):
                clock.advance()
                arm.tick()
            assert arm.phase == "drag"
            np.testing.assert_array_equal(arm._support_torques[:7], limits[:7])
            assert all(param.kp == param.kd == 0. for param in owner.can.arm.sends[-1])
            arm.replay = types.SimpleNamespace(sample=lambda _: arm.reference.copy(), duration=10., time_scale=1.)
            arm.replay_times, arm.replay_feedback_times, arm.replay_measured, arm.replay_targets = [], [], [], []
            arm.replay_started = clock.mono
            arm.phase = "replay"
            clock.advance()
            arm.tick()
            np.testing.assert_array_equal(arm._support_torques[:7], limits[:7])
            arm.phase = "hold"
            clock.advance()
            arm.tick()
            np.testing.assert_array_equal(arm._support_torques[:7], limits[:7])
            np.testing.assert_allclose([p.kp for p in owner.can.arm.sends[-1]], arm.kps[:7])


def test_moving_feedback_does_not_become_a_host_damping_or_spring_command():
    with drag_owner() as owner:
        arm=owner.arm
        arm.start();arm.tick();arm.tick()
        clock=Clock()
        arm.group_feedback.poll=lambda *_:feedback(owner,clock)
        arm._sleep=clock.advance
        with patch.object(time,"time_ns",side_effect=lambda:clock.wall), \
             patch.object(time,"monotonic",side_effect=lambda:clock.mono):
            # Both gains fade in the motor's packet during the two-second release.
            for _ in range(50):clock.advance();arm.tick()
            fraction=(clock.mono-arm.transition_at)/arm.TRANSITION_S
            assert .49<fraction<.51
            middle=owner.can.arm.sends[-1]
            np.testing.assert_allclose([p.kp for p in middle],arm.kps[:7]*(1.-fraction))
            np.testing.assert_allclose([p.kd for p in middle],arm.kds[:7]*(1.-fraction))
            for _ in range(55):clock.advance();arm.tick()
            assert arm.phase=="drag"
            # Position and encoder velocity may change during manual guidance.
            torque_fields=[]
            for direction in (1.,-1.):
                owner.can.velocity=np.r_[direction*np.array([.1,.2,.3,.4,.5,.6,.7]),0.]
                owner.can.q[:7]+=direction*.001
                clock.advance();arm.tick()
                params=owner.can.arm.sends[-1]
                assert all(p.kp==p.kd==0 for p in params)
                torque_fields.append([p.tau for p in params])
            np.testing.assert_array_equal(*torque_fields)
            # Replaying uses local firmware PD, while feedforward still does not
            # depend on delayed measured velocity or position error on the host.
            arm.phase="hold"
            arm.reference=arm.latest_state["qpos"].copy()
            arm.reference[0]+=.001
            for direction in (1.,-1.):
                owner.can.velocity[:7]*=-1
                clock.advance();arm.tick()
                params=owner.can.arm.sends[-1]
                np.testing.assert_allclose([p.kp for p in params],arm.kps[:7])
                np.testing.assert_allclose([p.kd for p in params],arm.kds[:7])
                np.testing.assert_allclose([p.q for p in params],arm.reference[:7]+arm.joint_offsets[:7])
                np.testing.assert_array_equal([p.tau for p in params],torque_fields[0])


@pytest.mark.parametrize("terminal", [None, [{"type": "STOP"}]])
def test_control_clock_keeps_cadence_skips_overruns_and_stops(terminal):
    from drag_clock import control_events

    now_ns = 0
    def sleep(seconds):
        nonlocal now_ns
        now_ns += round(seconds * 1e9)

    command = {"type": "INPUT", "id": "command"}
    result = {"type": "INPUT", "id": "record_result"}
    old_tick = {"type": "INPUT", "id": "tick"}
    batches = iter([[command, result, old_tick], [], [], terminal])
    node = types.SimpleNamespace(drain=lambda: next(batches))
    with patch.object(time, "monotonic_ns", side_effect=lambda: now_ns), patch.object(time, "sleep", sleep):
        events = control_events(node)
        assert next(events) is command
        assert next(events) is result
        assert next(events)["id"] == "tick" and now_ns == 20_000_000
        now_ns += 3_000_000
        assert next(events)["id"] == "tick" and now_ns == 40_000_000
        now_ns += 205_000_000
        assert next(events)["id"] == "tick" and now_ns == 265_000_000
        assert next(events, None) is None


def test_drag_leaves_a_gap_between_control_and_feedback_query():
    with drag_owner() as owner:
        arm, can = owner.arm, owner.can
        arm.start()
        arm.tick()
        arm.tick()
        assert arm.phase == "softening"
        clock = Clock()

        def fresh_feedback():
            sample = feedback(owner, clock)
            arm.group_feedback.values[:] = sample.values
            arm.group_feedback.stamps[:] = sample.receipt_ns

        with patch.object(time, "time_ns", side_effect=lambda: clock.wall), \
             patch.object(time, "monotonic", side_effect=lambda: clock.mono):
            fresh_feedback()
            arm.tick()
            writes = (len(can.arm.sends), len(can.jaw.sends))
            queries = can.events.count(("query_state",))

            clock.advance(.001)
            arm.group_feedback.stamps[7] = clock.wall - arm.audit.MAX_AGE_NS - 1
            arm.tick()
            assert can.events.count(("query_state",)) == queries
            assert (len(can.arm.sends), len(can.jaw.sends)) == writes

            clock.advance(CONTROL_TO_QUERY_GAP_S)
            arm.tick()
            assert can.events.count(("query_state",)) == queries + 1
            assert (len(can.arm.sends), len(can.jaw.sends)) == writes

            clock.advance(.001)
            fresh_feedback()
            arm.tick()
            assert (len(can.arm.sends), len(can.jaw.sends)) == writes

            clock.advance(CONTROL_TO_QUERY_GAP_S)
            arm.tick()
            assert (len(can.arm.sends), len(can.jaw.sends)) == (writes[0]+1, writes[1]+1)
            assert can.events.count(("query_state",)) == queries + 1


def test_replay_dispatch_adapts_to_retiming_and_the_next_joint_step():
    arm = object.__new__(DragDriver)
    arm.pause_at_start = True
    arm.replay_offset = 0.
    arm.replay_started = arm.last_sent_at = 1.
    arm.physical_target = np.zeros(8)
    arm.replay = types.SimpleNamespace(
        time_scale=3., return_duration=.08, duration=1.,
        sample=lambda elapsed: np.full(8, .015*elapsed),
    )

    assert arm._replay_sample_for_tick(1.02) is None
    elapsed, _, reference = arm._replay_sample_for_tick(1.04)
    assert elapsed == pytest.approx(.04)
    np.testing.assert_allclose(reference, np.full(8, .0006))

    # At 2 degrees/second, delaying the next joint update would exceed MAX_STEP.
    arm.replay.sample = lambda elapsed: np.r_[np.deg2rad(2)*elapsed, np.zeros(7)]
    assert arm._replay_sample_for_tick(1.02) is not None

    arm.replay.sample = lambda elapsed: np.zeros(8)
    arm.replay.time_scale = 1.5
    assert arm._replay_sample_for_tick(1.02) is not None

    arm.replay.time_scale = 3.
    arm.last_sent_at = 1.07
    elapsed, end, _ = arm._replay_sample_for_tick(1.081)
    assert elapsed == end == arm.replay.return_duration
