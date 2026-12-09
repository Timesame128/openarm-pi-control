"""Dora VR input, measured left-arm IK, local session controls and episode marking."""
import argparse
import json
import math
import os
from pathlib import Path
from queue import Empty, Full, Queue
import threading
import time

import numpy as np
import pyarrow as pa
import yaml

from openarm_description import ARM_ORIGIN, BIMANUAL_XML
from .left_ik import solve_waypoint
from openarm_motor_manager.utils.teleop_limits import VR_SLOW_PERCENT, target_limits
from openarm_teleop_vr.openarm_teleop_vr.vr_pose import Clutch, FRAME_NS


def make_kinematics(captured, limits):
    from dora_openarm_smoother.main import RATE_HZ
    from ik import register_common_args, register_ik_args, session_kinematics
    parser = argparse.ArgumentParser()
    register_common_args(parser)
    register_ik_args(parser)
    args = parser.parse_args(["--mode", "left", "--xml", str(BIMANUAL_XML),
                              "--origin-frame", ARM_ORIGIN, "--tick-hz", str(RATE_HZ), "--limit-velocity"])
    kin = session_kinematics(args, captured, limits)
    kin.set_gripper("left", float(captured[7]))
    return kin


def next_episode(root):
    ids = [int(p.name) for p in (root / "episodes").glob("*") if p.name.isdecimal()]
    index = root / "metadata.yaml"
    if index.is_file():
        data = yaml.safe_load(index.read_text(encoding="utf-8"))
        ids.extend(int(row["id"]) for row in data.get("episodes", []))
    return max(ids, default=-1) + 1


class FollowLog:
    """Write to the existing Dora node log without waiting in the VR input loop."""

    def __init__(self):
        self.rows = Queue(maxsize=64)
        self.closed = threading.Event()
        self.dropped = 0
        self.thread = threading.Thread(target=self._write, daemon=True)
        self.thread.start()

    def __call__(self, row):
        if self.closed.is_set():
            return
        if self.dropped:
            row["dropped_before"] = self.dropped
        try:
            self.rows.put_nowait(row)
        except Full:
            self.dropped += 1
        else:
            self.dropped = 0

    def _write(self):
        try:
            while not self.closed.is_set() or not self.rows.empty():
                try:
                    row = self.rows.get(timeout=.1)
                except Empty:
                    continue
                print("[VR FOLLOW] " + json.dumps(row, separators=(",", ":"), allow_nan=False,
                      default=lambda v: np.round(v, 6).tolist()), flush=True)
            if self.dropped:
                print('[VR FOLLOW] ' + json.dumps({"event": "log_gap", "dropped": self.dropped}), flush=True)
        except OSError:
            self.closed.set()

    def close(self):
        self.closed.set()
        self.thread.join(timeout=.5)


class Teleop:
    def __init__(self, send, limits, kin, epoch, trace=None):
        self.send = send
        self.clutch = Clutch(limits[7], side="left")
        self.speed_percent = VR_SLOW_PERCENT
        self.kin, self.epoch = kin, epoch
        self.q = self.pose = self.jaw = None
        self.stamp = self.jaw_stamp = self.last_solved = self.seq = 0
        self.following = False
        self.trace, self.trace_anchor = trace, None

    def feedback(self, key, value, meta):
        stamp = meta.get("sample_time_ns")
        if (meta.get("start_epoch") != self.epoch or type(stamp) is not int
                or not 0 <= time.time_ns() - stamp <= 200_000_000):
            return
        if key == "current_position" and stamp > self.stamp:
            q = np.array(value.field("qpos")[0].values, dtype=float)
            if q.shape == (8,) and np.isfinite(q).all():
                pose = self.kin.fk("left", q)
                if np.isfinite(pose).all():
                    self.q, self.pose, self.stamp = q, pose.copy(), stamp
        if key == "jaw_position" and stamp > self.jaw_stamp:
            jaw = meta.get("jaw_reference")
            if isinstance(jaw, (float, int)) and np.isfinite(jaw):
                self.jaw, self.jaw_stamp = float(jaw), stamp

    def hold(self, reason="idle"):
        if self.following:
            self.seq += 1
            meta = dict(start_epoch=self.epoch, command_seq=self.seq, vr_hold=True, vr_hold_reason=reason)
            self.send("jaw_target", pa.array([self.jaw]), meta)
            self.send("target_position", pa.array([False]), meta)
            self.following = False
            self.last_solved = 0
            if self.trace is not None and self.trace_anchor is not None:
                self.trace(dict(event="hold", epoch=self.epoch, anchor_mono_ns=self.trace_anchor,
                                seq=self.seq, reason=reason, host_ns=time.time_ns()))
                self.trace_anchor = None

    def step(self, sample):
        wall = time.time_ns()
        fresh = (0 <= wall - self.stamp <= 200_000_000 and
                 0 <= wall - self.jaw_stamp <= 100_000_000)
        now = time.monotonic_ns()
        target = self.clutch.update(sample, now, self.pose if fresh else None, self.jaw)
        if target is None:
            if sample is None or sample.side != self.clutch.side or not 0 <= now - sample.sent_ns <= FRAME_NS:
                self.hold("input")
                return "输入中断 · 保持参考，恢复后先松开侧握键再握住接管"
            if not fresh:
                self.hold("feedback")
                return "等待新鲜反馈 · 恢复后松开侧握键再握住"
            self.hold("input" if sample.grip else "idle")
            return "请先松开侧握键，再握住接管" if sample.grip else "保持 · 握住侧键跟随"
        until = sample.sent_ns + FRAME_NS
        self.seq += 1
        meta = dict(start_epoch=self.epoch, command_seq=self.seq, sample_time_ns=self.stamp,
                    command_time_ns=wall, vr_until_ns=until, cartesian=True)
        new_feedback = self.stamp != self.last_solved
        if new_feedback:
            # One differential update per measured joint vector. Never integrate a stale pose.
            q = solve_waypoint(self.kin, self.q, target[:7])
            if q is None or time.monotonic_ns() >= until:
                self.hold("control" if q is None else "input")
                self.clutch.reset()
                return "逆解不可用 · 松开侧键重试" if q is None else "输入超时 · 松开侧握键再握住接管"
            self.last_solved = self.stamp
            value = pa.array([{"qpos": q.tolist()}], type=pa.struct({"qpos": pa.list_(pa.float32())}))
            self.send("target_position", value, dict(meta, vr_speed_percent=self.speed_percent))
        self.send("jaw_target", pa.array([float(target[7])]), meta)
        self.following = True
        if self.trace is not None and new_feedback:
            self.trace_anchor = self.clutch.anchor[0].sent_ns
            # Hand time is receiver-aligned monotonic time. Convert it at this tick
            # to the same host clock as the kernel encoder receipt; keep both sources.
            self.trace(dict(event="follow", epoch=self.epoch, anchor_mono_ns=self.trace_anchor,
                            seq=self.seq, pct=self.speed_percent, host_ns=wall,
                            hand_ns=wall - (now - sample.sent_ns), encoder_ns=self.stamp,
                            hand_xyz_xyzw=np.r_[sample.position, sample.rotation.as_quat()],
                            target_xyz_wxyz=target[:7].copy(), measured_xyz_wxyz=self.pose.copy()))
        return "跟随中"


class Session:
    def __init__(self, node, link, dataset, trace=None):
        self.send, self.link, self.dataset = node.send_output, link, dataset
        self.trace = trace
        self.epoch = ""
        self.phase = "idle"
        self.detail = ""
        self.record_state = "offline"
        self.last_result = ""
        self.teleop = None
        self.pressed = None
        self.pending = False
        self.device = "等待左手柄"
        self.input_level = "hold"

    def start(self):
        sample = self.link.read("left")
        if self.phase == "idle" and not self.pending:
            if sample is None or sample.grip:
                self.detail = "等待左手柄连接并松开侧握键。"
                return
            self.pending = True
            self.detail = "已请求使能，等待现场检查。"
            self.send("command", pa.array(["start"]), {})

    def finish(self):
        if self.phase in ("ready", "active") and not self.pending and self.epoch:
            if self.record_state in ("pending", "recording"):
                self.detail = "请先结束录制，再请求回程。"
                return
            if self.teleop:
                self.teleop.hold()
            self.pending = True
            self.send("finish_return", pa.array([True]), {"start_epoch": self.epoch})

    def disable(self):
        if self.phase == "finished" and not self.pending and self.epoch:
            self.pending = True
            self.send("command", pa.array(["disable_supported"]),
                      {"start_epoch": self.epoch, "externally_supported": True})

    def record(self, fail=False):
        if self.record_state == "recording":
            self.send("record_command", pa.array(["fail" if fail else "success"]), {})
        elif (self.record_state == "ready" and self.phase == "active" and not self.pending
              and not fail and self.link.read("left") is not None):
            self.send("record_command", pa.array(["start"]),
                      {"episode_number": next_episode(self.dataset), "task_index": 0})
        else:
            return
        self.record_state = "pending"

    def session(self, state, meta=None):
        phase, epoch = state["phase"], state["start_epoch"]
        if self.epoch and epoch != self.epoch:
            if self.teleop:
                self.teleop.hold()
            self.phase, self.detail = "stop_unconfirmed", "会话标识变化，请现场核对。"
            return
        if self.phase in ("disabled", "aborted", "stop_unconfirmed"):
            return
        if phase == "idle":
            return
        if phase in ("ready", "active") and not epoch:
            return
        if phase != self.phase:
            self.pending = False
        self.phase, self.epoch, self.detail = phase, epoch, state.get("detail", "")
        if phase == "active" and self.teleop is None:
            captured = np.asarray(state["captured_qpos"], dtype=float)
            limits = target_limits()
            trace = self.trace if (meta or {}).get("vr_empty_confirmed") is True else None
            self.teleop = Teleop(self.send, limits, make_kinematics(captured, limits), epoch, trace)
        if phase != "active":
            self.teleop = None

    def tick(self):
        sample = self.link.read("left")
        if sample is not None:
            self.device = "左手柄已连接"
        elif self.device != "等待左手柄":
            self.device = "左手柄输入中断"
        status = {"idle": "等待现场使能", "ready": "重力交接", "returning": "回程中",
                  "finished": "已回程 · 保持", "disabled": "已停用", "aborted": "会话中止",
                  "stop_unconfirmed": "停用未确认"}.get(self.phase, self.phase)
        if self.pending:
            status = "等待控制器确认"
        elif self.teleop and self.phase == "active":
            self.teleop.speed_percent = self.link.speed_percent
            status = self.teleop.step(sample)
            keys = (sample.record, sample.fail) if sample else None
            if keys and self.pressed is not None:
                if keys[1] and not self.pressed[1]:
                    self.record(fail=True)
                elif keys[0] and not keys[1] and not self.pressed[0]:
                    self.record()
            self.pressed = keys
        self.input_level = "normal"
        if self.phase in ("aborted", "stop_unconfirmed"):
            self.input_level = "stop"
        elif sample is None or (self.phase == "active" and self.teleop and
                                not getattr(self.teleop, "following", False)):
            self.input_level = "hold"
        self.link.status = status
        return f"{status}   ·   右 A 切档  {self.link.speed_percent}%"


COLORS = {"normal": "#165752", "hold": "#915200", "stop": "#ad2626"}
JAW_STATES = {"idle": "空闲", "opening": "张开中", "closing": "闭合中",
              "holding": "保持", "contact": "接触", "stale": "反馈过期"}
FAULT_KINDS = {"none": "", "input": "输入", "feedback": "反馈", "communication": "通信",
               "load": "负载", "configuration": "配置", "control": "控制"}


def telemetry_view(raw, now_ns, closed=False):
    """Render wall-clock ages from the last snapshot. Never feed UI data into motion."""
    rows = [(("J" + str(i), "—", "—", "—", "—", "等待反馈"), "hold") for i in range(1, 9)]
    if raw is None:
        return rows, "等待频率与夹爪数据", "监控中断" if closed else "等待监控数据", "hold"

    def number(x, scale=1.):
        if x is None:
            return "—"
        if type(x) not in (float, int) or not math.isfinite(x):
            raise ValueError("Invalid telemetry value")
        return f"{x * scale:.2f}"

    try:
        data = json.loads(raw)
        # Missing three 10 Hz reports is a display warning, never a control timeout.
        stale = closed or not 0 <= now_ns - data["time_ns"] <= 300_000_000
        fault = data["fault"]
        level = fault["level"]
        label = {"normal": "无报告故障", "hold": "保持", "stop": "故障"}[level]
        axes = " ".join(f"J{j}" for j in fault["joints"])
        detail = " · ".join(filter(None, (label, FAULT_KINDS[fault["kind"]], axes, fault["detail"])))
        jaw_state = data["jaw"]["state"]
        for motor in data["motors"]:
            joint = motor["joint"]
            if type(joint) is not int or not 1 <= joint <= 8:
                raise ValueError("Invalid motor index")
            age = now_ns - motor["receipt_ns"]
            fresh = not stale and motor["fresh"] and 0 <= age <= 100_000_000
            code = motor["error_code"]
            state = {0: "未使能", 1: "已使能"}.get(code, f"故障 {code}")
            if not fresh:
                state = "过期 · " + state
                if joint == 8:
                    jaw_state = "stale"
            color = "normal" if fresh else "hold"
            if code not in (0, 1) or (level == "stop" and joint in fault["joints"]):
                color = "stop"
            rows[joint - 1] = ((f"J{joint}", number(motor["position"], 180 / math.pi),
                                number(motor["velocity"], 180 / math.pi), number(motor["torque"]),
                                f"{age / 1e6:.1f}" if age >= 0 else "时钟异常", state), color)
        if stale:
            return (rows, "监控中断 · 表格为最后一次上报，频率与夹爪状态已失效",
                    "上次上报 · " + detail, "stop" if level == "stop" else "hold")
        hz, jaw = data["hz"], data["jaw"]
        if not hz:
            # Before the driver exists a configuration fault can already be available.
            return rows, "等待频率与夹爪数据", detail, level
        summary = (f"实际频率（反馈 / 控制）   七轴 {number(hz['arm_feedback'])} / {number(hz['arm_control'])} Hz"
                   f"     夹爪 {number(hz['jaw_feedback'])} / {number(hz['jaw_control'])} Hz\n"
                   f"夹爪 · {JAW_STATES[jaw_state]}     目标 {number(jaw['goal'], 180 / math.pi)}°"
                   f"     参考 {number(jaw['reference'], 180 / math.pi)}°")
        return rows, summary, detail, level
    except (KeyError, ValueError, TypeError, OverflowError):
        return rows, "监控数据无效", "请核对反馈来源", "hold"


def main():
    import dora
    import tkinter as tk
    from tkinter import ttk
    from openarm_teleop_vr.openarm_teleop_bridge_vr.vr_link import make_link

    link = make_link(os.environ.get("OPENARM_VR_HAND", "left"))
    node = dora.Node()
    root = tk.Tk()
    root.title("OpenArm  ·  PICO VR 示教")
    server = link.start()
    follow_log = FollowLog()
    session = Session(node, link, Path(os.environ["DIRECTORY"]) / os.environ["NAME"], follow_log)
    font = ("song ti", -19)
    tk.Label(root, text=f"{link.instructions}      左手柄 → 左臂\n{session.dataset.name}",
             font=font, pady=12).pack()
    status = tk.Label(root, font=font, wraplength=750, justify="left", fg="#165752")
    status.pack(padx=18, pady=4)
    table = ttk.Treeview(root, columns=("joint", "position", "velocity", "torque", "age", "state"),
                         height=8, show="headings", selectmode="none")
    for col, title, width in zip(table["columns"],
                                  ("关节", "角度 (°)", "速度 (°/s)", "力矩 (Nm)", "反馈年龄 (ms)", "驱动状态"),
                                  (62, 108, 117, 116, 132, 148)):
        table.heading(col, text=title)
        table.column(col, anchor="center", width=width)
    for level, color in COLORS.items():
        table.tag_configure(level, foreground=color, background="#f8faf9")
    slots = [table.insert("", "end") for _ in range(8)]
    table.pack(fill="x", padx=18, pady=5)
    metrics = tk.Label(root, font=("sans", -16), justify="left")
    metrics.pack(padx=18, pady=3)
    alert = tk.Label(root, font=("sans", -16), wraplength=750, justify="left")
    alert.pack(padx=18, pady=3)
    telemetry, telemetry_closed, next_render = None, False, 0
    buttons = tk.Frame(root)
    buttons.pack(padx=15, pady=6)
    for i, (label, callback) in enumerate([
        ("现场使能", session.start), ("回到起点", session.finish),
        ("已确认外部承重，停用", session.disable),
        ("录制 / 保存成功段", session.record), ("保存失败段", lambda: session.record(True))]):
        tk.Button(buttons, text=label, font=font, command=callback).grid(row=i//3, column=i%3,
                                                                         padx=6, pady=6, sticky="ew")
    running = True

    def close():
        nonlocal running
        if session.phase in ("idle", "disabled", "aborted") and not session.pending and session.record_state not in ("recording", "pending"):
            running = False
        else:
            session.detail = "会话仍在进行。结束录制并完成现场交接后关闭。"

    root.protocol("WM_DELETE_WINDOW", close)
    try:
        for event in node:
            if not running or event["type"] == "STOP":
                break
            if event["type"] == "INPUT_CLOSED" and event["id"] == "record_result":
                session.record_state, session.last_result = "offline", "记录器已退出"
                continue
            if event["type"] == "INPUT_CLOSED" and event["id"] == "telemetry":
                telemetry_closed = True
                continue
            if event["type"] != "INPUT":
                continue
            key, value, meta = event["id"], event["value"], event.get("metadata", {})
            if key == "session":
                session.session(value[0].as_py(), meta)
            elif key == "telemetry":
                telemetry = value[0].as_py() if len(value) else ""
                telemetry_closed = False
            elif key in ("current_position", "jaw_position") and session.teleop:
                session.teleop.feedback(key, value, meta)
            elif key == "record_result":
                session.record_state = meta["recorder_state"]
                link.recording = session.record_state == "recording"
                session.last_result = value[0].as_py()
            elif key in ("camera_main", "camera_wrist_left"):
                name = "main" if key == "camera_main" else "wrist"
                link.frames[name] = meta["capture_time_ns"], value.to_numpy().tobytes()
            elif key == "tick":
                mode = session.tick()
                status.config(text=f"{session.device}   ·   {mode}\n{session.detail}\n{session.last_result}",
                              fg=COLORS[session.input_level])
                now = time.monotonic_ns()
                if now >= next_render:
                    next_render = now + 100_000_000
                    rows, summary, detail, level = telemetry_view(telemetry, time.time_ns(), telemetry_closed)
                    for item, (values, tag) in zip(slots, rows):
                        table.item(item, values=values, tags=(tag,))
                    metrics.config(text=summary)
                    alert.config(text=detail, fg=COLORS[level])
                root.update_idletasks()
                root.update()
    finally:
        server.should_exit = True
        follow_log.close()
        root.destroy()


if __name__ == "__main__":
    main()
