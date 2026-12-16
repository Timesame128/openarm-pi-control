"""Dora coordinator for an operator-started hand-eye capture."""

import json
import os
from pathlib import Path
import time

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from openarm_motor_manager.config.left import VR_ARM_FULL_SPEED_DEG_S, VR_SLOW_PERCENT
from openarm_motor_manager.utils.teleop_limits import target_limits
from .hand_eye import (
    BASE_FRAME, COUNT, SAMPLES, TOOL_FRAME, CharucoTarget, WristCharucoTarget,
    load_config, transform, wrist_poses, write_result,
)
from .realsense_intrinsics import RGB_INTRINSICS_METADATA


FEEDBACK_NS = 100_000_000
CAMERA_NS = 250_000_000
TARGET_NS = 150_000_000
SETTLE_NS = 400_000_000


class Capture:
    def __init__(self, detector, directory, angle, fk, publish):
        self.detector, self.directory, self.angle = detector, directory, angle
        self.fk, self.publish = fk, publish
        self.epoch = ""
        self.index = self.seq = self.sample_ns = self.used_frame_ns = 0
        self.active = False
        self.frame = self.ack = self.settled_ns = self.still_q = None
        self.status = "将标定板固定在桌面，等待双路相机。"

    def begin(self, epoch, captured, limits):
        self.epoch = epoch
        self.poses = wrist_poses(captured, limits, self.angle)
        self.jaw = captured[7]
        self.active = True
        self._advance(captured[:7])

    def _advance(self, origin):
        target = self.poses[self.index]
        loaded_slow_speed = np.deg2rad(VR_ARM_FULL_SPEED_DEG_S) * (VR_SLOW_PERCENT / 100.)
        allowance_s = np.max(np.abs(origin - target) / loaded_slow_speed) + 20.
        self.deadline = time.monotonic() + allowance_s
        self.ack = self.settled_ns = None
        self.status = f"移动至第 {self.index + 1}/{COUNT} 组位姿"

    def stop(self, detail):
        if self.active:
            self.seq += 1
            self.publish(None, dict(start_epoch=self.epoch, command_seq=self.seq, vr_hold=True))
        self.active = False
        self.status = detail

    def feedback(self, q, stamp, now):
        if (not self.active or type(stamp) is not int or stamp <= self.sample_ns
                or not 0 <= now - stamp <= FEEDBACK_NS or q.shape != (8,) or not np.isfinite(q).all()):
            return
        gap = stamp - self.sample_ns
        self.q, self.sample_ns = q[:7], stamp
        target = self.poses[self.index]
        if (self.ack is None or np.max(np.abs(self.ack - target)) > .0005
                or np.max(np.abs(self.q - target)) > .012):
            self.settled_ns = None
            return
        # Check the whole still interval against a fixed encoder vector, not consecutive deltas.
        if self.settled_ns is None or gap > FEEDBACK_NS or np.max(np.abs(self.q - self.still_q)) > .0015:
            self.settled_ns, self.still_q = stamp, self.q.copy()

    def tick(self, wall_ns, mono_ns):
        if not self.active:
            return
        if time.monotonic() >= self.deadline:
            self.stop(f"第 {self.index + 1} 组等待到位或有效图像超时，已保留前 {self.index} 组。")
            return
        if self.frame is None or not 0 <= wall_ns - self.frame[0] <= CAMERA_NS:
            self.settled_ns = None
            self.status = "等待新鲜的腕相机图像"
            return
        if not 0 <= wall_ns - self.sample_ns <= FEEDBACK_NS:
            self.settled_ns = None
            self.status = "等待新鲜的编码器反馈"
            return
        target = self.poses[self.index]
        self.seq += 1
        self.publish(np.r_[target, self.jaw], dict(start_epoch=self.epoch, command_seq=self.seq,
                                                  sample_time_ns=self.sample_ns, command_time_ns=wall_ns,
                                                  vr_until_ns=mono_ns + TARGET_NS, vr_speed_percent=VR_SLOW_PERCENT))
        frame_ns, jpeg = self.frame
        if (self.settled_ns is None or frame_ns < self.settled_ns + SETTLE_NS
                or not 0 <= self.sample_ns - frame_ns <= FEEDBACK_NS or frame_ns <= self.used_frame_ns):
            return
        self.used_frame_ns = frame_ns
        row = self.detector.observe(jpeg)
        if row is None:
            self.status = f"第 {self.index + 1}/{COUNT} 组已到位，等待腕相机识别标定板"
            return
        pose = self.fk(np.r_[self.q, self.jaw])
        base_tool = transform(Rotation.from_quat(np.roll(pose[3:7], -1)).as_matrix(), pose[:3])
        filename = f"sample_{self.index + 1:02}.jpg"
        with (self.directory / filename).open("xb") as out:
            out.write(jpeg)
        row.update(index=self.index + 1, image=filename, image_time_ns=frame_ns, encoder_time_ns=self.sample_ns,
                   measured_q_rad=self.q.tolist(), target_q_rad=target.tolist(), T_base_tool=base_tool.tolist())
        with (self.directory / SAMPLES).open("a", encoding="utf-8") as out:
            out.write(json.dumps(row, allow_nan=False) + "\n")
        self.index += 1
        print(f"手眼标定 {self.index}/{COUNT} · 腕相机识别 {len(row['corner_ids'])} 个角点", flush=True)
        if self.index == COUNT:
            self.stop(f"已采集 {COUNT} 组，正在求解外参。")
            self.status = f"已完成 {COUNT} 组。外参已保存至 {write_result(self.directory)}"
        else:
            self._advance(self.q)


def main():
    import dora
    import pyarrow as pa
    import tkinter as tk
    from dora_openarm_smoother.main import build_qpos_output
    from openarm_control import ArmSetup, Kinematics  # teaching environment's OpenArm SDK
    from openarm_description import BIMANUAL_XML

    settings, board, angle = load_config(Path(os.environ["OPENARM_HAND_EYE_CONFIG"]))
    directory = Path(os.environ["OPENARM_HAND_EYE_OUTPUT"])
    setup = ArmSetup.from_args(str(BIMANUAL_XML), "left", "right_ee_control_point", "site",
                               TOOL_FRAME, "site", origin_frame=BASE_FRAME)
    kin = Kinematics(setup)
    limits = target_limits()
    node = dora.Node()
    root = tk.Tk()
    root.title("OpenArm · 手眼标定")
    status = tk.Label(root, wraplength=540, justify="left", padx=20, pady=16)
    status.pack(fill="x")

    def publish(q, metadata):
        value = build_qpos_output(q) if q is not None else pa.array([False])
        node.send_output("target_position", value, metadata)

    capture = Capture(WristCharucoTarget(board), directory, angle, lambda q: kin.fk("left", q), publish)
    phase, epoch, pending = "idle", "", False
    main_open = wrist_open = True
    main_detector = main_frame = intrinsics_metadata = None

    def start():
        nonlocal pending
        if phase != "idle" or pending or not main_open or not wrist_open:
            return
        try:
            now = time.time_ns()
            if (main_detector is None or main_frame is None or capture.frame is None
                    or any(not 0 <= now - frame[0] <= CAMERA_NS for frame in (main_frame, capture.frame))):
                capture.status = "等待主相机出厂内参和两路新鲜图像。"
                return
            if capture.detector.observe(capture.frame[1]) is None:
                capture.status = "腕相机尚未识别标定板，请调整起始视野。"
                return
            stamp, jpeg = main_frame
            reference = main_detector.observe(jpeg)
            if reference is None:
                capture.status = "主相机尚未识别标定板，请调整桌面布置。"
                return
            reference.update(image="main_reference.jpg", image_time_ns=stamp)
            directory.mkdir(parents=True, exist_ok=False)
            (directory / reference["image"]).write_bytes(jpeg)
            (directory / "config.json").write_text(
                json.dumps(dict(settings, main_reference=reference), indent=2, ensure_ascii=False, allow_nan=False),
                encoding="utf-8",
            )
            pending = True
            capture.status = "等待左臂使能及重力补偿交接"
            node.send_output("command", pa.array(["start"]))
        except (cv2.error, RuntimeError, ValueError, OSError) as exc:
            capture.status = str(exc)

    def finish():
        if phase in ("ready", "active") and epoch:
            capture.stop("回到起点，等待外部承托交接。" if capture.index < COUNT else capture.status)
            node.send_output("finish_return", pa.array([True]), {"start_epoch": epoch})

    def disable():
        if phase == "finished":
            node.send_output("command", pa.array(["disable_supported"]),
                             {"start_epoch": epoch, "externally_supported": True})

    for label, callback in (("使能并采集 18 组", start), ("回到起点", finish), ("已确认外部承托，停用", disable)):
        tk.Button(root, text=label, command=callback).pack(fill="x", padx=20, pady=4)

    running = True

    def close():
        nonlocal running
        if phase in ("idle", "disabled", "aborted") and not pending:
            running = False
        else:
            capture.status = "左臂仍在会话中，请完成现场交接。"

    root.protocol("WM_DELETE_WINDOW", close)
    try:
        for event in node:
            kind, key = event["type"], event.get("id")
            if not running or kind == "STOP":
                break
            if kind == "INPUT_CLOSED" and key == "camera_main":
                main_open = False
                main_frame = None
                if phase == "idle" and not pending:
                    capture.status = "主相机停止发送图像。请查看相机节点日志。"
            if kind == "INPUT_CLOSED" and key == "camera_wrist_left":
                wrist_open = False
                capture.frame = None
                capture.stop("腕相机停止发送图像。请查看相机节点日志。")
            if kind != "INPUT":
                continue
            value, meta = event["value"], event.get("metadata", {})
            now = time.time_ns()
            try:
                if key == "session":
                    state = value[0].as_py()
                    phase, epoch = state["phase"], state["start_epoch"]
                    pending = pending and phase == "idle"
                    if phase == "active" and not capture.epoch:
                        capture.begin(epoch, np.array(state["captured_qpos"], dtype=float), limits)
                    elif phase in ("returning", "finished", "aborted", "stop_unconfirmed", "disabled"):
                        capture.active = False
                        if phase in ("aborted", "stop_unconfirmed"):
                            capture.status = state["detail"] or phase
                elif key == "current_position" and meta.get("start_epoch") == epoch:
                    q = np.asarray(value.field("qpos")[0].values, dtype=float)
                    capture.feedback(q, meta.get("sample_time_ns"), now)
                elif key == "dispatch_ack" and meta.get("start_epoch") == epoch and meta.get("accepted") is True:
                    capture.ack = np.asarray(value.field("qpos")[0].values, dtype=float)
                elif key == "camera_main" and main_open and phase == "idle" and not pending:
                    rgb_intrinsics = meta.get(RGB_INTRINSICS_METADATA)
                    if (not isinstance(rgb_intrinsics, str)
                            or (intrinsics_metadata is not None and rgb_intrinsics != intrinsics_metadata)):
                        main_open = False
                        main_frame = None
                        capture.status = "主相机出厂内参缺失或已改变，请重新启动标定。"
                        continue
                    if intrinsics_metadata is None:
                        settings.update(json.loads(rgb_intrinsics))
                        main_detector = CharucoTarget(settings, board)
                        intrinsics_metadata = rgb_intrinsics
                        capture.status = "已读取主相机出厂内参，请确认两路相机均可看到桌面标定板。"
                    stamp = meta.get("capture_time_ns")
                    if type(stamp) is int and (main_frame is None or stamp > main_frame[0]):
                        main_frame = stamp, value.to_numpy().tobytes()
                elif key == "camera_wrist_left" and wrist_open:
                    stamp = meta.get("capture_time_ns")
                    if type(stamp) is int and (capture.frame is None or stamp > capture.frame[0]):
                        capture.frame = stamp, value.to_numpy().tobytes()
                elif key == "tick":
                    capture.tick(now, time.monotonic_ns())
            except (cv2.error, RuntimeError, ValueError, OSError, KeyError, TypeError) as exc:
                if key == "camera_main":
                    main_open = False
                    main_frame = None
                capture.stop(f"采集中止 · {exc}")
            if key == "tick":
                label = {"idle": "等待现场使能", "ready": "重力补偿交接", "active": "采集会话",
                         "returning": "回程中", "finished": "已回程并保持，等待外部承托",
                         "disabled": "已停用", "aborted": "会话中止", "stop_unconfirmed": "停用未确认"}
                status.config(text=f"{label.get(phase, phase)}\n{capture.status}")
                root.update_idletasks()
                root.update()
    finally:
        root.destroy()


if __name__ == "__main__":
    main()
