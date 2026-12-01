"""Operator-owned start, record and replay buttons for the hand-guiding graph."""
import os
from pathlib import Path
import subprocess
import tkinter as tk

import numpy as np


def next_episode(dataset):
    directory = Path(dataset)/"episodes"
    if not directory.exists():
        return 0
    numbers = [int(p.name) for p in directory.iterdir() if p.is_dir() and p.name.isdigit()]
    return max(numbers, default=-1)+1


def main():
    import dora
    import pyarrow as pa
    from keyboard import can1_start_message
    from dora_openarm.main import extract_values

    node = dora.Node()
    dataset = Path(os.environ.get("DIRECTORY", "datasets"))/os.environ.get("NAME", "left_arm_drag_rgb_dual")
    state = {"phase": "idle", "start_epoch": "", "recording": False, "record_pending": False}
    recorder_ready = False
    can_setup = None
    root = tk.Tk()
    root.title("OpenArm 左臂拖动示教")
    root.geometry("920x570+80+80")
    font = ("song ti", -20)
    tk.Label(root, font=font, justify="left", wraplength=880, text=(
        "Enter 原地使能，等待交接完成后用手引导左臂。\n"
        "空格开始/结束录制；G/H 闭合/打开夹爪。\n"
        "P 先沿录制轨迹倒回起点，再正序重放一次；重放时手离开路径。\n"
        "Esc 停止重放并保持；托稳后 Ctrl+Enter 停用。Enter 可从保持恢复拖动。"
    )).pack(pady=10)
    status = tk.Label(root, font=font, fg="blue", wraplength=880, justify="left")
    status.pack(pady=8)
    feedback = tk.Label(root, font=("Courier", 13), justify="left")
    feedback.pack(pady=8)
    result = tk.Label(root, font=font, wraplength=880, justify="left")
    result.pack(pady=8)

    def send(command, metadata=None):
        node.send_output("command", pa.array([command]), metadata or {})

    def can_setup_open():
        return can_setup is not None and can_setup.poll() is None

    def connect_can():
        nonlocal can_setup
        if state["phase"] != "idle" or can_setup_open():
            return
        script = Path(__file__).resolve().parents[1] / "start-left-can-fd.sh"
        try:
            can_setup = subprocess.Popen([
                "gnome-terminal", "--wait", "--title=OpenArm CAN FD 连接", "--", str(script),
            ])
        except OSError as exc:
            status.config(text=f"无法打开 CAN FD 设置终端：{exc}")
        refresh_can_controls()

    def refresh_can_controls():
        idle = state["phase"] == "idle"
        connect_button.config(state=tk.NORMAL if idle and not can_setup_open() else tk.DISABLED)
        check_button.config(state=tk.NORMAL if idle else tk.DISABLED)
        if idle and os.environ.get("OPENARM_LEFT_HARDWARE_AUTHORIZED") == "1":
            link_status.config(text="can1 未就绪" if can1_start_message() else "can1 CAN FD 已就绪")
        else:
            link_status.config(text="")

    def poll_can_controls():
        refresh_can_controls()
        root.after(1000, poll_can_controls)

    def start():
        if can_setup_open():
            status.config(text="请先完成 CAN FD 连接并关闭连接终端。")
            return
        message = can1_start_message()
        if message:
            status.config(text="左臂 can1 未就绪。请先点「连接 CAN FD」。")
        elif state["phase"] in ("idle", "hold"):
            send("start")

    def record():
        if state.get("record_pending"):
            return
        if state.get("recording"):
            send("finish_record")
        elif state["phase"] == "drag" and recorder_ready:
            send("record", {"episode_number": next_episode(dataset)})

    def replay():
        if (state["phase"] == "drag" and not state.get("recording")
                and not state.get("record_pending") and recorder_ready and state.get("trajectory")):
            send("replay")

    def disable():
        if state["phase"] in ("drag", "hold") and not state.get("recording"):
            send("disable_supported", {"start_epoch": state["start_epoch"], "externally_supported": True})

    buttons = tk.Frame(root)
    buttons.pack(pady=10)
    for label, callback in (("使能 / 恢复拖动", start), ("开始 / 结束录制", record),
                            ("回起点并重放一次", replay), ("已托稳，停用", disable)):
        tk.Button(buttons, text=label, font=font, command=callback).pack(side="left", padx=4)

    can_controls = tk.Frame(root)
    can_controls.pack(pady=4)
    connect_button = tk.Button(can_controls, text="连接 CAN FD", font=font, command=connect_can)
    connect_button.pack(side="left", padx=4)
    check_button = tk.Button(can_controls, text="检查使能条件", font=font,
                             command=lambda: send("check_config"))
    check_button.pack(side="left", padx=4)
    link_status = tk.Label(can_controls, font=font)
    link_status.pack(side="left", padx=4)
    poll_can_controls()

    pressed, releases = set(), {}
    def key_down(event):
        key = event.keysym.lower()
        released = releases.pop(key, None)
        if key in pressed or (released is not None and released == getattr(event, "time", None)):
            return
        pressed.add(key)
        if key in ("return", "kp_enter"):
            disable() if event.state & 0x0004 else start()
        elif key == "space":
            record()
        elif key == "p":
            replay()
        elif key in ("g", "h") and state["phase"] == "drag":
            send("jaw_close" if key == "g" else "jaw_open")
        elif key == "escape":
            record() if state.get("recording") else send("pause")

    def key_up(event):
        key = event.keysym.lower()
        pressed.discard(key)
        releases[key] = getattr(event, "time", None)

    root.bind("<KeyPress>", key_down)
    root.bind("<KeyRelease>", key_up)
    root.bind("<FocusOut>", lambda _: (pressed.clear(), releases.clear()))
    root.protocol("WM_DELETE_WINDOW", lambda: send("request_close"))
    root.focus_force()
    try:
        for event in node:
            if event["type"] == "STOP":
                break
            if event["type"] != "INPUT":
                continue
            key = event["id"]
            if key == "session":
                state = event["value"][0].as_py()
                status.config(text=state["detail"]+("\n正在录制" if state["recording"] else ""))
            elif key == "position":
                q = extract_values(event["value"], "qpos")
                feedback.config(text="Encoder J1-J7 (deg)\n"+np.array2string(np.rad2deg(q[:7]), precision=2)
                                +f"\nGripper encoder {q[7]:.4f} rad")
            elif key == "record_result":
                recorder_ready = event.get("metadata", {}).get("recorder_state") == "ready"
                result.config(text=event["value"][0].as_py())
            root.update_idletasks()
            root.update()
    except tk.TclError:
        pass


if __name__ == "__main__":
    main()
