from pathlib import Path
import json
import os
import time
from types import SimpleNamespace

import dora
import numpy as np
import openarm_can as sdk
import pyarrow as pa
import yaml
from desktop_gravity import DesktopLeftGravity
from drag_clock import control_events
from drag_driver import DragDriver, bounded_torque_param
from drag_trajectory import DragTrajectory, ReplayPlan
from dora_openarm.main import build_qpos_output
from follower import GRAVITY_MODEL

OUT = Path(__file__).resolve().parent
SRC = Path(os.environ["REPLAY_SOURCE"])
clock = time.monotonic_ns

def session(node, phase):
    node.send_output("session", pa.array([dict(phase=phase, detail="电机停用 · 第四段诊断回放", recording=False,
        record_pending=False, start_epoch="", trajectory="episode4")]), {})

def main():
    cfg = yaml.safe_load((SRC / "session.yaml").read_text())
    offsets = np.array(cfg["joint_offsets"]["left_arm"])
    teach = DragTrajectory.load(SRC / "drag_trajectory.npz", offsets)
    q = np.array(teach.positions)
    first = np.r_[q[0,:7], teach.jaw_targets[0]]
    plan = ReplayPlan(teach, first, np.r_[np.full(7,np.deg2rad(2)),.025],
        np.r_[np.full(7,np.deg2rad(8)),.05], np.array(cfg["joint_limits"]["left_arm"]),
        pause_at_start=True, start_at_beginning=True)
    driver = SimpleNamespace(replay=plan, pause_at_start=True, replay_offset=plan.return_duration,
                              physical_target=first.copy())
    gravity = DesktopLeftGravity(GRAVITY_MODEL, scale=.65, dispatch=None)
    motors = [sdk.Motor(getattr(sdk.MotorType, name), i+1, i+17)
              for i,name in enumerate(cfg["motor_config"]["types"])]
    kp = cfg["control_gains"]["kps"]
    kd = cfg["control_gains"]["kds"]
    caps = cfg["drag_support_plan"]["torque_limits"]
    jaw_speed, jaw_limit = cfg["gripper_posforce_limits"]
    duration = plan.duration - plan.return_duration
    node = dora.Node()
    time_ready = clock() + 4_000_000_000
    start = None
    records = []
    targets = []
    previous_exit = None
    columns = "wall_ns entry_ns previous_exit_ns previous_dispatch_end_ns feedback_end_ns gravity_end_ns sample_end_ns encode_end_ns publish_end_ns cpu_start_ns cpu_end_ns sent".split()
    for event in control_events(node):
        if event["type"] == "STOP":
            break
        if event["type"] != "INPUT" or event["id"] != "tick":
            continue
        entry = clock()
        if entry < time_ready:
            continue
        if start is None:
            session(node, "replay")
            entry = clock()
            start = entry
            previous_exit = entry
            last_dispatch = entry
            driver.replay_started = start / 1e9
            (OUT/"started.json").write_text(json.dumps(dict(wall_ns=time.time_ns(), start_ns=start,
                duration_s=duration, timer_metadata_repr=str(event["metadata"])[:500])))
            print("Forward shadow replay started", flush=True)
        wall = time.time_ns()
        cpu = time.thread_time_ns()
        prior = last_dispatch
        driver.last_sent_at = prior / 1e9
        if entry - prior > 200_000_000:
            records.append((wall,entry,previous_exit,prior,entry,entry,entry,entry,entry,cpu,cpu,0))
            session(node,"stop_unconfirmed")
            np.savez(OUT/"timing.npz",columns=np.array(columns),ticks=np.array(records,np.int64),
                     targets=np.asarray(targets),expected_end=plan.positions[-1])
            print("Shadow replay stopped: dispatch heartbeat exceeded 200 ms", flush=True)
            return
        elapsed = min((entry-start)/1e9, duration)
        # Surrogate measurement uses the recorded observations on the retimed teaching grid.
        where = np.searchsorted(plan.times[1:], plan.return_duration + elapsed, side="right")-1
        measured = q[min(max(0, where), len(q)-1)]
        f = clock()
        gravity_values = gravity._gravity_at_pose(measured, gravity._gravity_data)
        g = clock()
        sample = DragDriver._replay_sample_for_tick(driver, entry / 1e9)
        s = clock()
        if sample is not None:
            _, _, ref = sample
            for i,motor in enumerate(motors[:7]):
                p = bounded_torque_param(sdk, motor, gravity_values[i], caps[i], kp=kp[i],
                                         kd=kd[i], position=float(ref[i]+offsets[i]))
                sdk.CanPacketEncoder.create_mit_control_command(motor,p)
            jaw = sdk.PosForceParam(float(ref[7]+offsets[7]), jaw_speed, min(jaw_limit,caps[7])/4.5)
            sdk.CanPacketEncoder.create_posforce_control_command(motors[7], jaw)
            driver.physical_target = ref.copy()
            targets.append(ref)
            last_dispatch = clock()
        enc = clock()
        node.send_output("position", build_qpos_output(measured), {"observation_timestamp":wall, "sample_time_ns":wall})
        end = clock()
        records.append((wall, entry, previous_exit, prior, f, g, s, enc, end, cpu, time.thread_time_ns(), int(sample is not None)))
        previous_exit = end
        if elapsed >= duration and sample is not None:
            session(node, "hold")
            np.savez(OUT/"timing.npz", columns=np.array(columns), ticks=np.array(records,np.int64),
                     targets=np.stack(targets), expected_end=plan.positions[-1])
            print("Forward shadow replay completed", len(records), len(targets), flush=True)
            return
    raise RuntimeError("Shadow replay ended before reaching the final waypoint")

if __name__ == "__main__":
    main()
