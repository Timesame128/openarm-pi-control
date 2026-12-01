"""Full desktop keyboard behavior adapted to the native left session protocol."""
import math
import os
from pathlib import Path
import time
import tkinter as tk

import dora
import pyarrow as pa
from dora_openarm_keyboard.main import (
    MAX_FEEDBACK_AGE_NS, build_pose_output, build_qpos_output,
    extract_pose, extract_qpos,
)
from cartesian_line import approach_direction, line_waypoint
from keyboard_targets import CARTESIAN_KEYS, CartesianTarget, JOINT_KEY_MAP, step_joint
from teleop_limits import target_limits


def can1_start_message():
    if os.environ.get("OPENARM_LEFT_HARDWARE_AUTHORIZED") != "1":
        return ""
    interface = Path("/sys/class/net/can1")
    try:
        up = int((interface / "flags").read_text().strip(), 16) & 1
        fd = int((interface / "mtu").read_text()) == 72
    except (OSError, ValueError):
        return "未找到左臂 can1 接口，请检查 USB-CAN 连接后再按 Enter。"
    if not (up and fd):
        return "左臂 can1 未就绪。请先在 Ubuntu 打开 CAN FD 接口，再在此窗口按 Enter。"
    return ""


def main():
    node = dora.Node()
    latest_pose = latest_qpos = goal = anchor_pose = None
    limits = target_limits()
    pos_step = 0.01
    joint_mode = False
    joint_target = None
    jaw_ns = 0
    jaw_measured = jaw_target = None
    jaw_seq = 0
    pose_ns = qpos_ns = 0
    epoch = None
    ready_epoch = None
    captured_qpos = None
    command_seq = 0
    cartesian_seq = None
    last_solution_ns = 0
    start_sent = finished = False
    session_phase = "idle"
    return_on_start = return_pending = disable_sent = False
    running = True
    approach = approach_direction(os.environ.get("OPENARM_APPROACH_DIRECTION", "1,0,0"))
    # Keep the original native Tk window and labels, with this profile's controls.
    root = tk.Tk()
    root.title("OpenArm 左臂键盘示教")
    root.geometry("820x420")
    # The deployment's Tk 9 uses X11 core fonts. Song Ti supplies its GB2312 glyphs.
    ui_font = ("song ti", -20)
    tk.Label(root, text=("Enter 开始会话，Esc 请求回程保持。回程完成且支撑已承重时，Ctrl+Enter 停用\n"
        f"W/S 沿 ±({approach[0]:.2f},{approach[1]:.2f},{approach[2]:.2f})，A/D 沿 Y，R/F 沿 Z。Ctrl+1 / Ctrl+2 步长 1 / 5 cm\n"
        "U/O 绕 X 轴、I/K 绕 Y 轴、J/L 绕 Z 轴，每次 ±5°（arm_origin 坐标系）\n"
        "G/H 闭合 / 打开夹爪，每次 0.05 rad\n"
        "Ctrl+0 关节模式；Q/A W/S E/D R/F T/G Y/H U/J I/K 对应 J1–J8 ±0.5°"),
        justify="left", font=ui_font, wraplength=795).pack()
    idle_hint = "先在网页开始录制，再点此窗口并按 Enter 使能左臂。"
    link_message = can1_start_message()
    next_link_check = time.monotonic() + 1
    status = tk.Label(root, text=link_message or idle_hint, font=ui_font, fg="blue", wraplength=780)
    status.pack(pady=6)
    pose_label = tk.Label(root,text="Cartesian target: --",justify="left",font=("Courier",11))
    pose_label.pack(pady=6)

    def update_pose_label():
        if goal is not None:
            lines = ["      Target (mm)    Encoder FK (mm)    Error (mm)"]
            for i, axis in enumerate("XYZ"):
                actual = latest_pose[i] if latest_pose is not None and fresh(pose_ns) else None
                line = f"{axis}      {goal.pose[i]*1000:+8.1f}"
                if actual is not None:
                    line += f"        {actual*1000:+8.1f}      {(goal.pose[i]-actual)*1000:+7.1f}"
                lines.append(line)
            if goal.line_start is not None and latest_pose is not None and fresh(pose_ns):
                _, lateral = line_waypoint(goal.line_start, goal.pose[:3], latest_pose[:3])
                lines.append(f"Cross-track error (encoder FK): {lateral*1000:.2f} mm")
            jaw = f"Gripper target={jaw_target:+.3f} rad" if jaw_target is not None else "Gripper target=--"
            if jaw_measured is not None and fresh(jaw_ns):
                jaw += f"    Encoder={jaw_measured:+.3f} rad"
            lines.append(jaw)
            pose_label.config(text="\n".join(lines))

    def request_finish(source):
        nonlocal running, finished, return_on_start, return_pending, goal, cartesian_seq
        current_epoch = epoch or ready_epoch
        print(f"Return input source={source} phase={session_phase} epoch={current_epoch}", flush=True)
        if session_phase in ("ready", "active") and current_epoch and (not finished or return_pending):
            # Block new motion immediately. Only the follower can acknowledge return.
            finished = True
            return_pending = True
            return_on_start = False
            if cartesian_seq and latest_pose is not None and fresh(pose_ns):
                print(f"Return from goal={cartesian_seq} target_xyz_m={goal.pose[:3]} "
                      f"measured_xyz_m={latest_pose[:3]} sample_ns={pose_ns}", flush=True)
            goal = cartesian_seq = None
            try:
                node.send_output("finish_return", pa.array([True]), {"start_epoch": current_epoch})
            except Exception as exc:
                print(f"Return send failed epoch={current_epoch}: {exc!r}", flush=True)
                status.config(text="回程请求发送失败。可再按 Esc 或点回程按钮重试。")
                return
            print(f"Return sent epoch={current_epoch}", flush=True)
            status.config(text="回程请求已发出，等待控制器确认。可点回程按钮重新发送。")
        elif session_phase == "idle" and start_sent:
            return_on_start = True
            status.config(text="正在等候本次使能结果。进入使能状态后将立即请求回程。")
        elif session_phase in ("idle", "aborted", "disabled"):
            running = False

    return_button = tk.Button(root, text="回到本次起点（Esc）", font=ui_font, state="disabled",
                              command=lambda: request_finish("button"))
    return_button.pack(pady=4)

    def fresh(timestamp):
        return 0 <= time.time_ns() - timestamp <= MAX_FEEDBACK_AGE_NS

    pressed_keys = set()

    release_times = {}

    def on_key_release(event):

        key = event.keysym.lower()
        pressed_keys.discard(key)
        release_times[key] = getattr(event, "time", None)

    def on_key_press(event):
        nonlocal goal, command_seq, cartesian_seq, start_sent, joint_mode, joint_target, pos_step, last_solution_ns, disable_sent
        nonlocal jaw_seq, jaw_target
        key = event.keysym.lower()
        release_time = release_times.pop(key, None)
        # X11 auto-repeat can synthesize a release and press with the same server time.
        if release_time is not None and release_time == getattr(event, "time", None):
            pressed_keys.add(key)
            return
        if key in pressed_keys:
            return
        pressed_keys.add(key)
        if key == "escape":
            request_finish("Esc")
            return
        if key in ("return", "kp_enter") and event.state & 0x0004:
            current_epoch = epoch or ready_epoch
            if session_phase == "finished" and current_epoch and not disable_sent:
                disable_sent = True
                node.send_output("command", pa.array(["disable_supported"]),
                                 {"start_epoch": current_epoch, "externally_supported": True})
                status.config(text="已确认外部支撑承重并请求停用，等候八轴停用反馈。")
            elif session_phase in ("ready", "active") and not return_pending:
                status.config(text="请先按 Esc 或点回程按钮。回程完成且支架承重后，才能按 Ctrl+Enter 停用。")
            return
        if finished or not running:
            return
        if key in ("return", "kp_enter"):
            if not start_sent:
                message = can1_start_message()
                if message:
                    status.config(text=message)
                    return
                start_sent = True
                node.send_output("command", pa.array(["start"]))
                print("Keyboard requested left arm enable", flush=True)
                status.config(text="已请求使能，等候八轴反馈。")
            return
        if session_phase == "ready":
            return
        if event.state & 0x0004:
            if key not in {"0", "1", "2"}:
                return
        elif key not in (JOINT_KEY_MAP if joint_mode else CARTESIAN_KEYS):
            return
        jaw_key = key in (("i", "k") if joint_mode else ("g", "h"))
        if jaw_key and not event.state & 0x0004:
            if session_phase != "active" or return_pending or jaw_target is None or not fresh(jaw_ns):
                return
            delta = (JOINT_KEY_MAP[key][1] * math.radians(.5) if joint_mode
                     else (-.05 if key == "g" else .05))
            jaw_target = min(limits[7, 1], max(limits[7, 0], jaw_target + delta))
            jaw_seq += 1
            node.send_output("jaw_target", pa.array([jaw_target]), {"start_epoch": epoch,
                             "command_seq": jaw_seq, "command_time_ns": time.time_ns()})
            update_pose_label()
            return
        if epoch is None or latest_pose is None or latest_qpos is None or anchor_pose is None:
            status.config(text="Waiting for left session, FK and joint feedback.")
            return
        if not fresh(pose_ns) or not fresh(qpos_ns):
            status.config(text="Stale left feedback.")
            return
        if event.state & 0x0004:
            joint_mode = key == "0"
            pos_step = .05 if key == "2" else .01
            joint_target = latest_qpos.copy()
            goal = CartesianTarget(latest_pose, approach)
            cartesian_seq = None
            status.config(text="Joint mode" if joint_mode else f"Cartesian step {pos_step:g} m")
            return
        if joint_mode:
            axis = step_joint(joint_target, key, limits)
            command_seq += 1
            node.send_output("move_position_right", build_qpos_output(joint_target),
                             {"start_epoch": epoch, "command_seq": command_seq, "sample_time_ns": qpos_ns})
            status.config(text=f"J{axis+1}: {math.degrees(joint_target[axis]):.2f}°")
            return
        goal.apply(key, latest_pose, pos_step, limits[7])
        command_seq += 1
        cartesian_seq = command_seq
        last_solution_ns = 0
        print(f"Cartesian key={key} goal={command_seq} key_time_ns={time.time_ns()} "
              f"jaw_target_rad={goal.pose[7]:.9f} target_xyz_m={goal.pose[:3]} "
              f"measured_xyz_m={latest_pose[:3]} sample_ns={pose_ns} "
              f"target_wxyz={goal.pose[3:7]} measured_wxyz={latest_pose[3:7]}", flush=True)
        metadata = {"start_epoch": epoch, "command_seq": command_seq, "sample_time_ns": min(pose_ns, qpos_ns)}
        if goal.line_start is not None:
            metadata.update({f"line_start_{axis}": float(v) for axis, v in zip("xyz", goal.line_start)})
            if goal.line_key in ("r", "f"):
                metadata["vertical_line"] = True
        node.send_output("target_right", build_pose_output(goal.pose), metadata)
        update_pose_label()

    root.bind("<KeyPress>", on_key_press)
    root.bind("<KeyRelease>", on_key_release)
    # Key releases can go to the recording browser after a focus change.
    def on_focus_out(_event):
        pressed_keys.clear()
        release_times.clear()
    root.bind("<FocusOut>", on_focus_out)
    root.protocol("WM_DELETE_WINDOW", lambda: request_finish("window-close"))
    root.focus_force()
    try:
        for event in node:
            if not running:
                break
            if event["type"] == "STOP":
                break
            if event["type"] != "INPUT":
                continue
            event_id = event["id"]
            metadata = event.get("metadata", {})
            if event_id == "ui_tick" and not start_sent and time.monotonic() >= next_link_check:
                next_link_check = time.monotonic() + 1
                message = can1_start_message()
                if message != link_message:
                    link_message = message
                    status.config(text=message or idle_hint)
            elif event_id == "session":
                row = event["value"].to_pylist()[0]
                new_epoch, phase = row.get("start_epoch"), row.get("phase")
                if session_phase in ("disabled", "aborted", "stop_unconfirmed"):
                    continue
                if phase == "idle" and epoch is None:
                    continue
                if phase == "ready":
                    if (session_phase == "idle" and isinstance(new_epoch, str) and new_epoch):
                        ready_epoch, session_phase = new_epoch, phase
                        return_button.config(state="normal")
                        status.config(text="左臂已使能，正在重力交接，请等待。")
                        if return_on_start:
                            request_finish("deferred")
                    continue
                current_epoch = epoch or ready_epoch
                if current_epoch and new_epoch != current_epoch:
                    if phase == "active":
                        finished = True
                        return_pending = False
                        return_button.config(state="disabled")
                        goal = cartesian_seq = None
                        status.config(text="使能会话已变更，已锁定原会话的示教按键。")
                    continue
                if phase in {"returning", "finished", "disabled"} and not current_epoch:
                    continue
                if phase == "active" and isinstance(new_epoch,str) and new_epoch:
                    if finished:
                        if return_pending:
                            session_phase = phase
                        continue
                    if epoch is None:
                        capture = row.get("captured_qpos")
                        capture_ns = row.get("captured_sample_time_ns")
                        if (not isinstance(capture,list) or len(capture)!=8
                            or not all(isinstance(x,(int,float)) and math.isfinite(x) for x in capture)
                            or not isinstance(capture_ns,int) or capture_ns<=0):
                            finished = True
                            return_button.config(state="disabled")
                            continue
                        captured_qpos = [float(x) for x in capture]
                        jaw_measured = jaw_target = captured_qpos[7]
                        jaw_ns = capture_ns
                        epoch = new_epoch
                        latest_pose = latest_qpos = goal = anchor_pose = None
                        pose_ns = qpos_ns = 0
                        session_phase = phase
                        return_button.config(state="normal")
                        status.config(text="左臂已使能。请在此窗口按键示教。")
                        if return_on_start:
                            request_finish("deferred")
                else:
                    finished = True
                    return_pending = False
                    return_button.config(state="disabled")
                    goal = cartesian_seq = None
                    session_phase = phase
                    if phase == "returning":
                        status.config(text="控制器已确认，左臂正在回到本次起点。")
                    elif phase == "finished":
                        detail = row.get("detail") or "回程末帧已发送，正在保持。"
                        status.config(text=f"{detail}\n确认支架已托住左臂后，按 Ctrl+Enter 停用八轴。")
                    elif phase == "disabled":
                        status.config(text="八轴停用反馈已确认。可关闭此窗口，在录制网页保存本段。")
                    else:
                        detail = row.get("detail") or "已停止接收示教按键。"
                        if phase == "stop_unconfirmed":
                            detail = f"停用未确认，请现场急停或隔离驱动电源。{detail}"
                        status.config(text=f"左臂会话 {phase}。{detail}")
            elif event_id == "jaw_position":
                stamp = metadata.get("sample_time_ns", 0)
                if epoch and metadata.get("start_epoch") == epoch and stamp > jaw_ns and fresh(stamp):
                    jaw_measured = event["value"].to_pylist()[0]
                    jaw_ns = stamp
                    if jaw_target is None:
                        jaw_target = captured_qpos[7]
                    update_pose_label()
            elif event_id == "captured_pose":
                reference = extract_pose(event["value"])
                if (epoch and not finished and metadata.get("start_epoch")==epoch
                    and captured_qpos is not None and anchor_pose is None
                    and reference is not None and all(math.isfinite(x) for x in reference)):
                    anchor_pose = reference.copy()
                    anchor_pose[7] = captured_qpos[7]
                    goal = CartesianTarget(anchor_pose, approach)
                    update_pose_label()
            elif event_id in {"initial_pose", "current_position"}:
                stamp = metadata.get("sample_time_ns", 0)
                if epoch and not finished and metadata.get("start_epoch") == epoch and fresh(stamp):
                    values = extract_pose(event["value"]) if event_id == "initial_pose" else extract_qpos(event["value"])
                    if values is not None and all(math.isfinite(x) for x in values):
                        if event_id == "initial_pose" and stamp > pose_ns:
                            latest_pose, pose_ns = values, stamp
                            update_pose_label()
                        elif event_id == "current_position" and stamp > qpos_ns:
                            latest_qpos, qpos_ns = values, stamp
            elif event_id == "ik_position_right":
                qpos = extract_qpos(event["value"])
                stamp = metadata.get("sample_time_ns", 0)
                if (not finished and epoch and cartesian_seq is not None
                    and metadata.get("start_epoch") == epoch
                    and metadata.get("command_seq") == cartesian_seq
                    and stamp > last_solution_ns and fresh(stamp)):
                    if qpos is not None and all(math.isfinite(x) for x in qpos) and anchor_pose:
                        last_solution_ns = stamp
                        node.send_output("move_position_right",build_qpos_output(qpos),metadata)
            try:
                root.update_idletasks()
                root.update()
            except tk.TclError:
                break
    finally:
        try:
            if session_phase in ("ready", "active") and not finished:
                request_finish("keyboard-exit")
        finally:
            try:
                root.destroy()
            except tk.TclError:
                pass

if __name__ == "__main__":
    main()
