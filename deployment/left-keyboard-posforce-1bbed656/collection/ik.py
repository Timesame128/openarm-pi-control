"""Desktop IK solve loop on the left side with the native epoch and source timestamps."""
import argparse
import time

import dora
import numpy as np
import pyarrow as pa
from dora_openarm_kinematics.ik import (
    Kinematics, build_qpos_output, extract_values, ik_params_from_args,
    register_common_args, register_ik_args, setup_from_args,
)
from teleop_limits import session_limits, target_limits
from cartesian_line import line_waypoint
from left_ik import solve_waypoint


def session_kinematics(args, captured, limits):
    setup = setup_from_args(args)
    # The solver takes its redundant-posture reference at construction.
    # A keyboard session starts at its handover posture, not the XML default.
    setup.joint_resolver.set_qpos(setup.data.qpos, captured, "left")
    arm_indices = setup.joint_resolver.arm_qpos_indices("left")
    bounds = session_limits(limits, captured, margin_deg=.5)
    for axis, index in enumerate(arm_indices):
        joint, = np.flatnonzero(setup.model.jnt_qposadr == index)
        lower, upper = setup.model.jnt_range[joint]
        setup.model.jnt_range[joint] = max(lower, bounds[axis, 0]), min(upper, bounds[axis, 1])
    return Kinematics(setup, ik_params_from_args(args))


def run(node, make_kinematics, limits):
    epoch = None
    feedback_ns = seq = 0
    measured = goal = line_start = None
    vertical_line = False
    node.send_output("status", pa.array(["ready"]))
    for event in node:
        if event["type"] != "INPUT":
            continue
        key, value, meta = event["id"], event["value"], event["metadata"]
        if key == "session":
            state = value[0].as_py()
            if state["phase"] in ("ready", "idle") and epoch is None:
                continue
            if state["phase"] != "active" or not state["start_epoch"] or epoch not in (None, state["start_epoch"]):
                return
            if epoch is None:
                capture = np.asarray(state.get("captured_qpos"), dtype=float)
                if capture.shape != (8,) or not np.isfinite(capture).all():
                    return
                kin = make_kinematics(capture, limits)
                kin.set_gripper("left", float(capture[7]))  # Fixed model slot for the desktop FK/IK schema.
                epoch = state["start_epoch"]
            continue
        if key == "finish_return":
            return
        stamp = meta.get("sample_time_ns", 0)
        now = time.time_ns()
        if not epoch or meta.get("start_epoch") != epoch or not 0 <= now - stamp <= 200_000_000:
            continue
        if key == "position_left":
            q = extract_values(value, "qpos")
            if q.shape != (8,) or not np.isfinite(q).all() or stamp <= feedback_ns:
                continue
            measured, feedback_ns = q, stamp
        elif key == "target_left":
            command = meta.get("command_seq", 0)
            pose = extract_values(value, "pose")
            if (command <= seq or pose.shape != (8,) or not np.isfinite(pose).all()
                    or abs(np.linalg.norm(pose[3:7]) - 1.) > 1e-4):
                continue
            origin = [meta.get(f"line_start_{axis}") for axis in "xyz"]
            if any(v is not None for v in origin):
                if not all(isinstance(v, (float, int)) and np.isfinite(v) for v in origin):
                    continue
                line_start = np.asarray(origin)
            else:
                line_start = None
            goal, seq = pose, command
            vertical_line = line_start is not None and meta.get("vertical_line") is True
        else:
            continue
        if goal is None or measured is None or not 0 <= now - feedback_ns <= 200_000_000:
            continue
        # Each differential solution starts from encoders, also when several
        # taps arrive between observations. The 50 Hz smoother owns actuation.
        waypoint = goal[:7].copy()
        if line_start is not None:
            actual = kin.fk("left", measured)
            if not np.isfinite(actual).all():
                continue
            waypoint[:3], _ = line_waypoint(line_start, goal[:3], actual[:3])
        left_q = solve_waypoint(kin, measured, waypoint)
        if left_q is not None:
            metadata = {"start_epoch": epoch, "command_seq": seq, "cartesian": True,
                        "sample_time_ns": min(feedback_ns, stamp)}
            if vertical_line:
                metadata["vertical_line"] = True
            node.send_output("position_left", build_qpos_output(left_q),
                             metadata)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    register_common_args(parser)
    register_ik_args(parser)
    args = parser.parse_args()
    run(dora.Node(), lambda q, limits: session_kinematics(args, q, limits), target_limits())
