"""Dora entry for independent hand-guided collection and one-shot replay."""
import os
import signal
from pathlib import Path

from drag_clock import control_events
from drag_driver import DragDriver
from follower import FieldPreflightError, open_field_driver, read_field_plan


DETAILS = {
    "idle": "按 Enter 原地使能。先等待重力交接和柔顺切换完成。",
    "ready": "正在重力交接，请继续托稳并等待。",
    "softening": "正在降低位置刚度，请托稳并等待。",
    "drag": "可以用手引导左臂。空格开始/结束录制，G/H 控制夹爪。",
    "stiffening": "正在切换位置跟踪，请手离开运动路径。",
    "replay": "先沿录制轨迹倒回起点，再正序重放一次。Esc 可停止重放并保持。",
    "hold": "重放已结束或停止，正在保持。Enter 恢复拖动；托稳后 Ctrl+Enter 停用。",
    "disabled": "八轴停用反馈已确认。",
}


def stop_drag_dataflow():
    """Interrupt only the local dora run that started this node."""
    parent = os.getppid()
    expected = os.environ.get("OPENARM_DRAG_RUN_PID")
    if parent <= 1 or (expected is not None and expected != str(parent)):
        raise RuntimeError("无法确认本次示教的 Dora 启动进程。")
    args = Path(f"/proc/{parent}/cmdline").read_bytes().rstrip(b"\0").split(b"\0")
    if not (len(args) in (3, 4) and args[-3].rsplit(b"/", 1)[-1] == b"dora"
            and args[-2:] == [b"run", b"dataflow-left-drag.yaml"]
            and (len(args) == 3 or args[0].rsplit(b"/", 1)[-1].startswith(b"python"))
            and os.getppid() == parent):
        raise RuntimeError("无法确认本次示教的 Dora 启动进程。")
    os.kill(parent, signal.SIGINT)


class DragSession:
    def __init__(self, factory, emit, dataset, *, check_config=None):
        self.factory, self.emit, self.dataset = factory, emit, Path(dataset)
        self.arm = None
        self.start_seen = False
        self.check_config = check_config
        self.start_notice = ""
        self.pending_record = None
        self.last_observation = 0
        self.last_session = None
        self.notice = ""
        self.close_notice = ""
        self.pending_save = None
        self.refresh_preflight()
        self.publish_session()

    def refresh_preflight(self):
        if self.check_config is None or self.start_seen:
            return
        try:
            self.check_config()
        except Exception as exc:
            self.start_notice = str(exc)
        else:
            self.start_notice = "现场配置通过使能前检查。托稳左臂后点「使能 / 恢复拖动」。"

    def publish_session(self):
        arm = self.arm
        phase = arm.phase if arm is not None else "idle"
        recording = arm.recording if arm is not None else False
        trajectory = str(arm.trajectory_path or "") if arm is not None else ""
        detail = (arm.failure if arm is not None else "") or self.notice or DETAILS.get(phase, phase)
        if arm is None and self.start_notice:
            detail = self.start_notice
        if phase == "drag" and detail == DETAILS["drag"] and arm.jaw_contact_torque is not None:
            detail = f"检测到夹爪接触（J8 {arm.jaw_contact_torque:.2f} N·m），已停止合拢并保持开度目标。按 H 打开。"
        if phase == "stop_unconfirmed":
            detail = "停用未确认，请保持支撑并现场急停或隔离。"+detail
        if self.close_notice:
            detail += "\n" + self.close_notice
        row = dict(phase=phase, detail=detail, recording=recording, trajectory=trajectory,
                   record_pending=self.pending_record is not None,
                   start_epoch=arm.epoch if arm is not None else "")
        if row != self.last_session:
            print(f"Drag session {phase}: {detail}", flush=True)
            self.emit("session", row, {})
            self.last_session = row

    def finish_record(self, complete):
        self.arm.finish_record(complete=complete)
        self.pending_save = True
        self.emit("record_command", ["success" if complete else "fail"], {})
        self.notice = f"轨迹已保存 {self.arm.trajectory_path}。P 沿原路径返回并重放一次。"

    def request_close(self):
        arm = self.arm
        if self.pending_record is not None or self.pending_save is not None or (arm is not None and arm.recording):
            self.close_notice = "请先结束录制并等待保存完成，再关闭窗口。"
        elif arm is not None and (arm.phase not in ("disabled", "aborted") or arm.enable_attempted is not False):
            self.close_notice = "请先托稳并完成停用，确认八轴停用后再关闭窗口。"
        else:
            try:
                stop_drag_dataflow()
                return True
            except (OSError, RuntimeError) as exc:
                self.close_notice = f"无法关闭本次示教：{exc}"
        self.publish_session()
        return False

    def handle(self, key, value=None, meta=None):
        meta = meta or {}
        arm = self.arm
        self.notice = ""
        try:
            if key == "command":
                self.close_notice = ""
                if value == "check_config":
                    self.refresh_preflight()
                    self.last_session = None
                elif value == "start":
                    if arm is not None and arm.phase == "hold":
                        arm.resume_drag()
                    elif not self.start_seen:
                        self.start_seen = True
                        try:
                            self.arm = arm = self.factory()
                        except FieldPreflightError:
                            self.start_seen = False
                            raise
                        arm.start()
                elif value == "record":
                    if arm is None or arm.phase != "drag" or arm.recording or self.pending_record is not None:
                        raise ValueError("请等待可以拖动后再开始录制")
                    number = meta.get("episode_number")
                    if type(number) is not int or number < 0:
                        raise ValueError("Invalid drag episode number")
                    self.pending_record = number
                    self.emit("record_command", ["start"], {"episode_number": number, "task_index": 0})
                elif value == "finish_record":
                    self.finish_record(True)
                elif value == "replay":
                    if arm is None or self.pending_record is not None:
                        raise ValueError("请先保存一段拖动轨迹")
                    arm.start_replay()
                elif value in ("jaw_close", "jaw_open") and arm is not None:
                    arm.jaw_key(value == "jaw_close")
                elif value == "pause" and arm is not None:
                    arm.stop_replay()
                elif value == "disable_supported" and arm is not None:
                    arm.disable_supported(meta.get("start_epoch"), meta.get("externally_supported"))
            elif key == "record_result":
                if meta.get("recorder_state") == "ready":
                    self.pending_save = None
                if meta.get("recorder_state") == "recording" and self.pending_record is not None:
                    arm.begin_record(self.dataset/"episodes"/str(self.pending_record))
                    self.pending_record = None
            elif key == "tick" and arm is not None:
                arm.tick()
                if arm.phase in arm.CONTROL_PHASES and arm.sample.sample_time_ns > self.last_observation:
                    stamp = int(arm.sample.sample_time_ns)
                    self.emit("position", {"qpos": arm.latest_state["qpos"].copy()},
                              {"observation_timestamp": stamp, "sample_time_ns": stamp})
                    if arm.recording:
                        measured = arm.latest_state["qpos"].copy()
                        measured[7] = arm.jaw_reference
                        self.emit("action", {"qpos": measured}, {"command_time_ns": stamp,
                                  "accepted": True, "target_seq": 1})
                    self.last_observation = stamp
        except Exception as exc:
            if arm is None and key == "command" and value == "start":
                self.start_notice = str(exc)
            elif isinstance(exc, ValueError) and key == "command":
                self.notice = str(exc)
            elif arm is not None:
                arm.abort(str(exc))
                if arm.recording:
                    try:
                        self.finish_record(False)
                    except Exception as save_error:
                        print(f"Partial drag save failed: {save_error}", flush=True)
                        self.emit("record_command", ["fail"], {})
                if arm.replay is not None:
                    arm._save_replay(False)
            else:
                self.notice = str(exc)
        self.publish_session()

    def cleanup(self):
        if self.arm is None:
            return True
        if self.arm.recording:
            self.finish_record(False)
        return self.arm.close()


def main():
    import dora
    import pyarrow as pa
    from dora_openarm.main import build_qpos_output

    node = dora.Node()
    def emit(key, value, meta):
        if key in ("action", "position"):
            payload = build_qpos_output(value["qpos"])
        else:
            payload = pa.array(value if isinstance(value, list) else [value])
        node.send_output(key, payload, meta)

    dataset = Path(os.environ.get("DIRECTORY", "datasets"))/os.environ.get("NAME", "left_arm_drag_rgb_dual")
    session = DragSession(lambda: open_field_driver(DragDriver, drag=True), emit, dataset,
                          check_config=lambda: read_field_plan(drag=True))
    try:
        for event in control_events(node):
            value = event.get("value")
            if event["id"] in ("command", "record_result"):
                value = value[0].as_py()
            if event["id"] == "command" and value == "request_close":
                if session.request_close():
                    break
                continue
            session.handle(event["id"], value, event.get("metadata"))
    finally:
        if not session.cleanup():
            print("STOP_UNCONFIRMED: keep external support and use the site emergency stop.", flush=True)


if __name__ == "__main__":
    main()
