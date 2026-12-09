"""Offline VR path. No CAN, headset, X server or cameras."""
import json
import os
from pathlib import Path
import sys
import time
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import pyarrow as pa
import pytest
import yaml
from scipy.spatial.transform import Rotation

from test_left_collection import ROOT, T0, AcknowledgingBus, Bus, event, native_events, record
from teleop_limits import target_limits
from vr_pose import Clutch, FRAME_NS, Sample
from vr_node import FollowLog, Session, Teleop, make_kinematics, next_episode, telemetry_view
from vr_link import Link, URL
from vr_launch import PreviewArm

P = np.array([.2, .13, -.3, 1., 0., 0., 0.])
Q = np.array([.1, -.1, .2, .8, .1, 0., -.1, .4])


def hand(**kw):
    return dict(dict(hand="left", tracked=True, grip=False, trigger=0., record=False, fail=False,
                     p=[0., 0., 0.], q=[0., 0., 0., 1.]), **kw)


def sample(generation=1, **kw):
    return Sample.parse(hand(**kw), time.monotonic_ns(), generation)


def test_all_axes_rotation_trigger_and_clutch_rebase():
    clutch = Clutch([.05, .75])
    def move(pose=P, gen=1, **kw):
        return clutch.update(sample(generation=gen, **kw), time.monotonic_ns(), pose, .4)
    assert move(grip=True) is None
    assert move() is None
    np.testing.assert_allclose(move(grip=True), np.r_[P, .75])
    t = move(grip=True, trigger=.25, p=[.02, .03, -.01],
             q=Rotation.from_euler("y", 30., degrees=True).as_quat().tolist())
    np.testing.assert_allclose(t[:3] - P[:3], [.01, -.02, .03])
    np.testing.assert_allclose(t[[4, 5, 6, 3]], Rotation.from_euler("z", 30., degrees=True).as_quat())
    assert t[7] == pytest.approx(.575)
    assert move(grip=True, trigger=.5)[7] == pytest.approx(.4)
    assert move(grip=True, trigger=1.)[7] == .05
    assert move(grip=True, gen=2) is None
    assert move(gen=2) is None
    np.testing.assert_allclose(move(P + [0, .01, 0, 0, 0, 0, 0], gen=2, grip=True,
                                    trigger=.25, p=[1., 1., 1.]),
                               np.r_[P + [0, .01, 0, 0, 0, 0, 0], .575])


@pytest.mark.parametrize("invalid", [dict(tracked=False), dict(q=[0]*4), dict(p=[np.nan, 0, 0]),
                                    dict(trigger=1.2), dict(grip=1), dict(q=[1, 2]),
                                    dict(hand="right"), dict(hand="none")])
def test_bad_tracking_interrupts_gesture(invalid):
    link = Link("left")
    link.accept({"hands": {"left": hand()}}, time.monotonic_ns())
    previous = link.read("left")
    link.accept({"hands": {"left": hand(**invalid)}}, time.monotonic_ns())
    assert link.read("left") is None
    link.accept({"hands": {"left": hand(grip=True)}}, time.monotonic_ns())
    assert link.read("left").generation != previous.generation
    link.accept({"hands": {"left": hand()}}, time.monotonic_ns() - FRAME_NS - 1)
    assert link.read("left") is None


def test_both_hands_move_and_disconnect_independently():
    link = Link("both", preview=True)
    left, right = PreviewArm("left"), PreviewArm("right")

    def frame(l, r):
        link.accept({"hands": {"right": r, "left": l}}, time.monotonic_ns())
        left.update(link.read("left"), time.monotonic_ns())
        right.update(link.read("right"), time.monotonic_ns())

    frame(hand(), hand(hand="right"))
    frame(hand(grip=True), hand(hand="right", grip=True))
    rot = Rotation.from_euler("y", 30., degrees=True).as_quat().tolist()
    frame(hand(grip=True, p=[0, .03, 0]),
          hand(hand="right", grip=True, p=[0, 0, -.02], trigger=.7, q=rot))
    np.testing.assert_allclose(left.pose, [0, 0, .03, 1, 0, 0, 0])
    np.testing.assert_allclose(right.pose[:3], [.02, 0, 0])
    np.testing.assert_allclose(right.pose[[4, 5, 6, 3]], Rotation.from_euler("z", 30., degrees=True).as_quat())
    assert left.opening == 1. and right.opening == pytest.approx(.3)
    held = right.pose.copy()
    frame(hand(grip=True, p=[0, .05, 0]), None)
    assert link.read("right") is None
    frame(hand(grip=True, p=[0, .07, 0]), hand(hand="right", grip=True, p=[1, 0, 0]))
    assert left.pose[2] == pytest.approx(.07)
    np.testing.assert_allclose(right.pose, held)
    frame(None, hand(hand="right"))
    frame(None, hand(hand="right", grip=True, p=[1, 0, 0]))
    np.testing.assert_allclose(right.pose, held)
    frame(None, hand(hand="right", grip=True, p=[1, .01, 0]))
    assert right.pose[2] == pytest.approx(.01)
    assert left.pose[2] == pytest.approx(.07)


def test_right_input_cannot_start_or_record_left_session(tmp_path):
    link = Link("left")
    bus = Bus([])
    owner = Session(bus, link, tmp_path)
    right = hand(hand="right", record=True, fail=True)
    for hands in ({"right": right}, {"left": right}, {"left": {"tracked": True}}):
        link.accept({"hands": hands}, time.monotonic_ns())
        owner.start()
        assert link.read("left") is None and not bus.outputs
    owner.phase, owner.record_state = "active", "ready"
    owner.teleop = SimpleNamespace(step=lambda s: "hold")
    for r in (hand(hand="right"), right):
        link.accept({"hands": {"left": hand(), "right": r}}, time.monotonic_ns())
        owner.tick()
    assert not bus.outputs
    link.accept({"hands": {"left": hand(record=True), "right": right}}, time.monotonic_ns())
    owner.tick()
    assert [(k, v.to_pylist()) for k, v, _ in bus.outputs] == [("record_command", ["start"])]


@pytest.mark.parametrize("side", ["left", "right"])
def test_clutch_rejects_other_hand_even_when_gripping(side):
    clutch = Clutch((0., 1.), side=side)
    other = "left" if side == "right" else "right"
    clutch.update(sample(hand=side), time.monotonic_ns(), P, .4)
    assert clutch.update(sample(hand=side, grip=True), time.monotonic_ns(), P, .4) is not None
    assert clutch.update(sample(hand=other, grip=True), time.monotonic_ns(), P, .4) is None
    assert clutch.update(sample(hand=side, grip=True), time.monotonic_ns(), P, .4) is None


def test_preview_defaults_to_both_and_field_accepts_only_left(monkeypatch, capsys, tmp_path):
    import vr_launch
    with patch.object(vr_launch, "preview") as preview:
        monkeypatch.setattr(sys, "argv", ["vr.sh", "--preview"])
        vr_launch.main()
        preview.assert_called_once_with("both")
    monkeypatch.setenv("OPENARM_DATASETS_DIR", str(tmp_path))
    monkeypatch.setattr(sys, "argv", ["vr.sh", "--check"])
    vr_launch.main()
    assert "左手柄  →  左臂" in capsys.readouterr().out
    for mode in ("right", "both"):
        with pytest.raises(ValueError, match="仅接收左手柄"):
            Link(mode)
        monkeypatch.setattr(sys, "argv", ["vr.sh", "--check", "--hand", mode])
        with pytest.raises(SystemExit) as exc:
            vr_launch.main()
        assert exc.value.code == 2
        assert "仅接收左手柄" in capsys.readouterr().err


def test_desktop_field_check_reports_missing_records_and_never_starts_dora(monkeypatch, capsys, tmp_path):
    import follower
    import vr_launch
    monkeypatch.setenv("OPENARM_DATASETS_DIR", str(tmp_path))
    monkeypatch.setattr(sys, "argv", ["vr.sh", "--check-field", "--hand", "left"])
    monkeypatch.setattr(os, "execlp", lambda *args: pytest.fail("unexpected Dora launch"))
    monkeypatch.setattr(vr_launch, "preview", lambda *args: pytest.fail("unexpected preview"))
    with patch.object(follower, "read_field_plan", side_effect=follower.FieldPreflightError("缺少承载核验记录")):
        with pytest.raises(SystemExit) as exc:
            vr_launch.main()
        assert exc.value.code == 2
        assert capsys.readouterr().err.strip() == "缺少承载核验记录"
    config, checked = object(), []
    plan = SimpleNamespace(validate=checked.append)
    with patch.object(follower, "read_field_plan", return_value=(config, plan)):
        vr_launch.main()
    assert checked == [config] and not list(tmp_path.iterdir())


def test_empty_desktop_defaults_require_same_session_confirmation(monkeypatch, tmp_path):
    import follower
    import runpy
    from unittest.mock import MagicMock

    path = ROOT / "configs/left-safe-native.yaml"
    empty = yaml.safe_load(path.read_text())["vr_empty_defaults"]
    monkeypatch.setenv("OPENARM_DATASETS_DIR", str(tmp_path))
    for key in ("OPENARM_LEFT_CONFIG", "OPENARM_VR_DATASET", "OPENARM_VR_PROMPT",
                "OPENARM_LEFT_HARDWARE_AUTHORIZED", "OPENARM_VR_EMPTY_CONFIRMED"):
        monkeypatch.delenv(key, raising=False)
    tk = MagicMock()
    tk.StringVar.side_effect = lambda value: SimpleNamespace(get=lambda: value)
    desktop = ROOT.parent / "src/openarm_teleop_vr/openarm_teleop_vr/vr_desktop.py"
    with patch.dict(sys.modules, {"tkinter": tk}):
        ui = runpy.run_path(str(desktop))
    assert ui["name"].get() == "left_arm_vr_empty"
    assert ui["task"].get() == empty["prompt"]
    with patch.object(os, "execve") as launch:
        tk.messagebox.askokcancel.return_value = False
        ui["launch"](True)
        launch.assert_not_called()
        text = tk.messagebox.askokcancel.call_args.args[1]
        assert empty["support"] in text and empty["handoff"] in text
        tk.messagebox.askokcancel.return_value = True
        ui["launch"](True)
        tk.messagebox.showerror.assert_not_called()
        launch.assert_called_once()
        _, cmd, env = launch.call_args.args
        assert cmd[-1] == "--live"
    env.update(OPENARM_VR_DATASET=empty["dataset"], OPENARM_VR_PROMPT=empty["prompt"])
    with patch.dict(os.environ, env):
        config, plan = follower.read_field_plan()
        plan.validate(config)
        assert config.vr_empty_confirmed is True
        assert plan.loaded_support_reference == empty["support"]
        assert plan.fault_handoff_reference == empty["handoff"]
        for key, value in (("OPENARM_VR_PROMPT", "抓瓶"), ("OPENARM_VR_DATASET", "other"),
                           ("OPENARM_VR_EMPTY_CONFIRMED", ""), ("OPENARM_LEFT_HARDWARE_AUTHORIZED", "")):
            with patch.dict(os.environ, {key: value}), pytest.raises(follower.FieldPreflightError):
                follower.read_field_plan()
    assert not list(tmp_path.iterdir())


def test_empty_follow_log_pairs_command_and_measured_pose_without_stale_receipts(capsys):
    log = FollowLog()
    link, bus = Link("left"), Bus([])
    control = Teleop(bus.send_output, target_limits(), None, "epoch", log)
    control.pose, control.q, control.jaw = P.copy(), Q, .4
    mono, wall = [T0], [T0+3_000_000_000]
    def tick(grip, p=None, fresh=True):
        mono[0] += 20_000_000
        wall[0] += 20_000_000
        if fresh:
            control.stamp = control.jaw_stamp = wall[0]-6_000_000
        if grip is None:
            return control.step(None)
        link.accept({"hands":{"left":hand(grip=grip,p=p or [0.,0.,0.])}},mono[0]-2_000_000)
        return control.step(link.read("left"))
    try:
        with patch("vr_node.solve_waypoint", return_value=Q), \
                patch("vr_node.time.monotonic_ns", side_effect=lambda:mono[0]), \
                patch("vr_node.time.time_ns", side_effect=lambda:wall[0]):
            tick(False)
            tick(True)
            control.speed_percent = 100
            tick(True, [0.,0.,-.02])
            tick(True, [0.,0.,-.02], fresh=False)
            tick(None)
            tick(False)
            tick(True)
    finally:
        log.close()
    rows=[json.loads(l[len("[VR FOLLOW] "):]) for l in capsys.readouterr().out.splitlines()
          if l.startswith("[VR FOLLOW] ")]
    assert [r["event"] for r in rows] == ["follow","follow","hold","follow"]
    a,b,hold,c=rows
    assert [a["pct"],b["pct"]] == [10,100] and b["epoch"] == "epoch"
    assert a["anchor_mono_ns"] == b["anchor_mono_ns"] == hold["anchor_mono_ns"] != c["anchor_mono_ns"]
    assert hold["reason"]=="input" and b["host_ns"]-b["encoder_ns"]==6_000_000
    assert b["host_ns"]-b["hand_ns"]==2_000_000
    np.testing.assert_allclose(b["hand_xyz_xyzw"],[0,0,-.02,0,0,0,1])
    np.testing.assert_allclose(b["target_xyz_wxyz"],P + [.02,0,0,0,0,0,0])
    np.testing.assert_allclose(b["measured_xyz_wxyz"],P)


@pytest.mark.parametrize("empty", [True, False])
def test_field_plan_binds_smoother_profile_and_trace_to_the_same_session(empty, monkeypatch, tmp_path):
    import follower
    from split_control import SplitSession
    cfg = yaml.safe_load((ROOT / "configs/left-safe-native.yaml").read_text())
    template = cfg["vr_empty_defaults"]
    monkeypatch.setenv("OPENARM_LEFT_HARDWARE_AUTHORIZED", "1")
    monkeypatch.setenv("OPENARM_VR_EMPTY_CONFIRMED", yaml.safe_dump(template, allow_unicode=True))
    if not empty:
        # A loaded plan stays loaded even with a stale empty-task environment.
        cfg["vr_support_plan"].update(loaded_support_reference="loaded support",
                                      fault_handoff_reference="loaded handoff")
    path = tmp_path / "field.yaml"
    path.write_text(yaml.safe_dump(cfg, allow_unicode=True))
    monkeypatch.setattr(follower, "config_path", lambda:path)
    config, _ = follower.read_field_plan(dataset=template["dataset"], prompt=template["prompt"])
    emitted = []
    router = SplitSession(None, lambda *row:emitted.append(row))
    router.arm = SimpleNamespace(phase="active", epoch="live", start_qpos=Q, captured_sample_time_ns=T0,
                                 failure=None, vr_empty_confirmed=config.vr_empty_confirmed)
    router.session()
    kind, state, meta = emitted[-1]
    assert kind == "session" and meta["vr_empty_confirmed"] is empty
    trace = [].append
    session = Session(Bus([]), Link("left"), tmp_path, trace)
    with patch("vr_node.make_kinematics", return_value=None):
        session.session(state, meta)
    assert session.teleop.trace is (trace if empty else None)


def test_server_request_reply_and_disconnect():
    from fastapi.testclient import TestClient
    from starlette.websockets import WebSocketDisconnect
    link = Link("left", preview=True)
    with TestClient(link.app(), base_url=URL) as api:
        page = api.get("/").text
        assert 'hand="left", preview=true' in page
        assert api.get("/camera/main").status_code == 204
        link.frames["main"] = (time.time_ns(), b"jpeg")
        assert api.get("/camera/main").content == b"jpeg"
        with pytest.raises(WebSocketDisconnect):
            with api.websocket_connect("ws://127.0.0.1:8765/input", headers={"origin": "http://other"}):
                pass
        with api.websocket_connect("ws://127.0.0.1:8765/input", headers={"origin": URL}) as ws:
            request = ws.receive_json()
            ws.send_json(dict(seq=request["seq"], hands={"left": hand()}))
            ws.receive_json()
            assert link.read("left") is not None
            ws.send_json(dict(seq=request["seq"], hands={"left": hand()}))
            with pytest.raises(WebSocketDisconnect):
                ws.receive_json()
        assert link.read("left") is None


def test_real_mujoco_fk_ik_and_release(monkeypatch):
    monkeypatch.chdir(ROOT)
    limits = target_limits()
    kin = make_kinematics(Q, limits)
    solver = kin._require_ik()
    assert solver._substep_dt * solver._max_iters == pytest.approx(.020)
    bus = Bus([])
    control = Teleop(bus.send_output, limits, kin, "live")
    def feedback(epoch="live"):
        meta = dict(start_epoch=epoch, sample_time_ns=time.time_ns(), jaw_reference=.4)
        control.feedback("current_position", pa.array([dict(qpos=Q)]), meta)
        control.feedback("jaw_position", pa.array([.4]), meta)
    feedback("other")
    assert control.stamp == 0
    feedback()
    control.step(sample())
    control.step(sample(grip=True))
    feedback()
    control.step(sample(grip=True, p=[0, 0, -.006], trigger=.3))
    poses = [v[0].as_py()["qpos"] for k,v,m in bus.outputs if k=="target_position"]
    assert len(poses) == 2
    assert np.isfinite(poses).all()
    assert (kin.fk("left", np.array(poses[-1]))[0] - kin.fk("left", Q)[0]) > 0
    closed, opened = limits[7]
    goals = [v[0].as_py() for k, v, _ in bus.outputs if k == "jaw_target"]
    assert goals == pytest.approx([opened, .7 * opened + .3 * closed])
    control.step(None)
    assert [k for k,v,m in bus.outputs[-2:] if m.get("vr_hold")] == ["jaw_target","target_position"]
    count = len(bus.outputs)
    control.step(sample(grip=True))
    assert len(bus.outputs) == count


def test_vr_ik_uses_new_encoder_samples_once_per_tick():
    bus = Bus([])
    kin = SimpleNamespace(fk=lambda side, q: P)
    control = Teleop(bus.send_output, target_limits(), kin, "live")
    state = pa.array([dict(qpos=Q)])
    start = time.time_ns()
    with patch("vr_node.solve_waypoint", return_value=Q) as solve, patch("vr_node.time.time_ns") as now:
        # A new vector can arrive every 20 ms. Missing and older samples must not be integrated.
        for tick, source in enumerate([0, 1, 2, 3, 4, 5, 5, 4, 8]):
            now.return_value = start + tick * 20_000_000
            control.feedback("current_position", state,
                             dict(start_epoch="live", sample_time_ns=start + source * 20_000_000))
            control.feedback("jaw_position", pa.array([.4]),
                             dict(start_epoch="live", sample_time_ns=now.return_value, jaw_reference=.4))
            control.step(sample(grip=tick > 0, p=[0., 0., -.001 * tick]))
    stamps = [m["sample_time_ns"] for k, _, m in bus.outputs if k == "target_position"]
    assert stamps == [start + i * 20_000_000 for i in (1, 2, 3, 4, 5, 8)]
    assert solve.call_count == len(stamps)


def test_no_remote_enable_and_local_lifecycle(tmp_path):
    bus = Bus([])
    link = Link("left")
    owner = Session(bus, link, tmp_path)
    owner.start()
    assert not bus.outputs
    link.accept({"hands": {"left": hand(grip=True)}}, time.monotonic_ns())
    owner.tick()
    owner.start()
    assert not bus.outputs
    link.accept({"hands": {"left": hand()}}, time.monotonic_ns())
    owner.tick()
    assert not bus.outputs
    owner.start()
    owner.start()
    assert len(bus.outputs)==1 and bus.outputs[0][1].to_pylist()==["start"]
    owner.session(dict(phase="ready", start_epoch="live"))
    owner.disable()
    assert len(bus.outputs)==1
    owner.finish()
    assert bus.outputs[-1][0]=="finish_return"
    owner.session(dict(phase="finished", start_epoch="live"))
    owner.disable()
    assert bus.outputs[-1][2]==dict(start_epoch="live",externally_supported=True)


def test_input_loss_and_recovery_require_reclutch(tmp_path):
    bus = Bus([])
    link = Link("left")
    owner = Session(bus, link, tmp_path)
    owner.phase, owner.epoch = "active", "live"
    control = owner.teleop = Teleop(bus.send_output, target_limits(), None, "live")
    control.pose, control.q, control.jaw = P, Q, .4

    def tick(grip):
        control.stamp = control.jaw_stamp = time.time_ns()
        if grip is None:
            link.lost()
        else:
            link.accept({"hands": {"left": hand(grip=grip)}}, time.monotonic_ns())
        return owner.tick()

    with patch("vr_node.solve_waypoint", return_value=Q):
        tick(False)
        assert "跟随中" in tick(True) and owner.input_level == "normal"
        assert "松开侧握键" in tick(None) and "中断" in owner.device
        assert owner.input_level == "hold"
        assert [key for key, _, meta in bus.outputs if meta.get("vr_hold")] == ["jaw_target", "target_position"]
        count = len(bus.outputs)
        assert "松开侧握键" in tick(True) and "已连接" in owner.device
        assert "保持" in tick(False) and len(bus.outputs) == count
        assert "跟随中" in tick(True) and owner.input_level == "normal"
        assert not any(key == "command" for key, _, _ in bus.outputs)
    owner.session(dict(start_epoch="live", phase="stop_unconfirmed"))
    assert "停用未确认" in owner.tick() and owner.input_level == "stop"


@pytest.mark.parametrize("reason", ["idle", "input", "feedback", "control"])
def test_hold_reason_matches_both_cancelled_goals(reason):
    bus = Bus([])
    control = Teleop(bus.send_output, target_limits(), None, "live")
    control.pose, control.q, control.jaw = P, Q, .4
    control.stamp = control.jaw_stamp = time.time_ns()
    with patch("vr_node.solve_waypoint", side_effect=[Q, None]):
        control.step(sample())
        control.step(sample(grip=True))
        control.stamp += 1
        if reason == "feedback":
            control.jaw_stamp -= 101_000_000
        control.step(None if reason == "input" else sample(grip=reason != "idle"))
    holds = [(key, meta["vr_hold_reason"]) for key, _, meta in bus.outputs if meta.get("vr_hold")]
    assert holds == [("jaw_target", reason), ("target_position", reason)]
    assert not control.following


def monitor_payload(now):
    return dict(time_ns=now, phase="active",
                motors=[dict(joint=i, position=np.pi/2, velocity=-np.pi, torque=.3,
                             receipt_ns=now-20_000_000, fresh=True, error_code=1)
                        for i in range(8, 0, -1)],
                hz=dict(arm_feedback=49.3, jaw_feedback=47.5, arm_control=48.2, jaw_control=46.1),
                jaw=dict(state="contact", goal=np.pi/4, reference=np.pi/3),
                fault=dict(level="normal", kind="none", detail="", joints=[]))


def test_monitor_decodes_units_rates_and_ages_each_motor_from_its_receipt():
    now = 2_000_000_000
    data = monitor_payload(now)
    data["motors"][0]["receipt_ns"] = now - 95_000_000
    raw = pa.array([json.dumps(data)])[0].as_py()
    assert "接触" in telemetry_view(raw, now)[1]
    rows, summary, _, level = telemetry_view(raw, now + 10_000_000)
    assert len(rows) == 8 and level == "normal"
    assert rows[0] == (("J1", "90.00", "-180.00", "0.30", "30.0", "已使能"), "normal")
    assert rows[7][0][4] == "105.0" and rows[7][1] == "hold"
    for text in ("49.30 / 48.20 Hz", "47.50 / 46.10 Hz", "反馈过期", "45.00°", "60.00°"):
        assert text in summary
    rows, summary, _, level = telemetry_view(raw, now + 350_000_000)
    assert rows[0][0][4] == "370.0" and all(tag == "hold" for _, tag in rows)
    assert "中断" in summary and "Hz" not in summary and level == "hold"
    assert "中断" in telemetry_view(raw, now, closed=True)[1]


def test_monitor_preserves_preflight_fault_before_driver_exists():
    from openarm_motor_manager.errors import ConfigurationError
    from openarm_motor_manager.telemetry import snapshot

    arm = SimpleNamespace(phase="idle", session=SimpleNamespace(arm=None), last_error=None)
    idle = snapshot(arm)
    rows, summary, _, level = telemetry_view(json.dumps(idle), idle["time_ns"])
    assert len(rows) == 8 and "等待" in summary and level == "normal"
    arm.phase, arm.last_error = "aborted", ConfigurationError("缺少现场核验")
    failed = snapshot(arm)
    _, summary, detail, level = telemetry_view(json.dumps(failed), failed["time_ns"])
    assert "等待" in summary and "配置" in detail and "缺少现场核验" in detail and level == "stop"


def test_monitor_reports_stopped_axes_and_handles_absent_or_invalid_data():
    now = 2_000_000_000
    data = monitor_payload(now)
    data["fault"] = dict(level="stop", kind="load", detail="扭矩越界", joints=[4, 8])
    data["motors"][0]["error_code"] = 11
    rows, _, detail, level = telemetry_view(json.dumps(data), now)
    assert level == "stop" and "负载" in detail and "J4 J8" in detail and "扭矩越界" in detail
    assert rows[3][1] == rows[7][1] == "stop" and "故障 11" in rows[7][0][5]
    data["motors"] = []
    data["jaw"] = dict(state="idle", goal=None, reference=None)
    assert telemetry_view(json.dumps(data), now)[3] == "stop"
    for raw in (None, "broken", "{}", "[]"):
        rows, _, _, level = telemetry_view(raw, now)
        assert len(rows) == 8 and level == "hold"


@pytest.mark.parametrize("release", [True,False])
def test_smoother_keeps_velocity_then_holds_ack_on_release_or_expiry(release):
    import arm_smoother as sm
    mono = [1_000_000_000]
    stamp = time.time_ns()
    def stream():
        yield event("session",pa.array([dict(start_epoch="e",phase="active",captured_qpos=Q.tolist(),
                                             captured_sample_time_ns=stamp)]))
        goal = Q.copy()
        goal[0] += .08
        for seq in (1,2):
            yield event("target_position",sm.build_qpos_output(goal),start_epoch="e",command_seq=seq,
                        sample_time_ns=stamp,vr_until_ns=mono[0]+FRAME_NS,cartesian=True)
            yield event("tick",None)
        if release:
            yield event("target_position",pa.array([False]),start_epoch="e",command_seq=3,vr_hold=True)
            yield event("target_position",sm.build_qpos_output(goal),start_epoch="e",command_seq=2,
                        sample_time_ns=stamp,vr_until_ns=mono[0]+FRAME_NS,cartesian=True)
        else:
            mono[0]+=FRAME_NS+1
        yield event("tick",None)
    bus = AcknowledgingBus(stream())
    with patch.object(sm.time,"time_ns",return_value=stamp), patch.object(sm.time,"monotonic_ns",side_effect=lambda:mono[0]):
        sm.run(bus,target_limits(),vr=True)
    positions = [v[0].as_py()["qpos"][0] for k,v,m in bus.outputs if k=="move_position_right"]
    assert positions[2]-positions[1] > positions[1]-positions[0] > 0
    assert positions[3]==positions[2]


def test_vr_dataset_resume_and_export(tmp_path):
    from test_pi05_export import TestEncoder, export_dataset
    settings = dict(NAME="海绵 放托盘")
    dataset = record(tmp_path, native_events(), **settings, OPENARM_VR_PROMPT="放入盒子")
    assert dataset == tmp_path / settings["NAME"]
    assert next_episode(dataset) == 1
    before = (dataset / "metadata.yaml").read_bytes()
    record(tmp_path, [], **settings)
    assert yaml.safe_load((dataset/"metadata.yaml").read_text())["equipment"]["id"]=="OpenArmVRCollection"
    with pytest.raises(ValueError, match="已登记任务"):
        record(tmp_path, [], **settings, OPENARM_VR_PROMPT="其他任务")
    assert (dataset / "metadata.yaml").read_bytes() == before
    out = tmp_path/"train"
    export_dataset(dataset, out, TestEncoder())
    assert json.loads((out/"meta/tasks.jsonl").read_text())["task"]=="放入盒子"


def test_graph_only_connects_vr_and_original_left_owner():
    nodes = {n["id"]: n for n in yaml.safe_load((ROOT/"dataflow-left-vr.yaml").read_text())["nodes"]}
    assert set(nodes)=={"vr","follower-left","smoother","recorder","camera-main","camera-wrist-left"}
    assert all("build" not in node for node in nodes.values())
    assert nodes["follower-left"]["args"] == "python collection/follower.py --vr"
    assert nodes["smoother"]["args"] == "python collection/arm_smoother.py --vr"
    assert nodes["recorder"]["inputs"]["command"] == "vr/record_command"
    for n in nodes.values():
        for value in n["inputs"].values():
            port = value if isinstance(value, str) else value["source"]
            source, name = port.split("/",1)
            assert source=="dora" or name in nodes[source]["outputs"]
    assert nodes["follower-left"]["inputs"]["command"]=="vr/command"
    assert nodes["recorder"]["inputs"]["arm_left_action"]=="follower-left/action"
    assert nodes["smoother"]["inputs"]["target_position"]=="vr/target_position"
    vr = nodes["vr"]["inputs"]
    smoother = nodes["smoother"]["inputs"]
    assert vr["current_position"] == smoother["current_position"] == {
        "source": "follower-left/smoother_position", "queue_size": 1}
    assert vr["tick"]["source"] == smoother["tick"]["source"] == "dora/timer/millis/20"
    assert nodes["follower-left"]["inputs"]["request_position"]["source"] == "dora/timer/millis/100"
    assert nodes["recorder"]["inputs"]["arm_left_observation"] == "follower-left/position"
