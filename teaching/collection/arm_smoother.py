"""Desktop 50 Hz braking-limited joint smoother with the left hardware profile."""
import time

import dora
import numpy as np
import pyarrow as pa
from dora_openarm_smoother.main import DT, MAX_ACC_DEG_S2, MAX_VEL_DEG_S, build_qpos_output, extract_qpos
from joint_reference import arm_reference, vr_arm_reference, vr_empty_full_speed
from openarm_motor_manager.config.left import VR_ARM_RAMP_S, VR_ARM_FEEDBACK_S
from teleop_limits import (
    VR_ARM_FULL_SPEED_DEG_S, VR_FAST_PERCENT, VR_SLOW_PERCENT,
    session_limits, target_limits,
)

# Encoder bin width and the largest settled arm-axis bias observed in episode 5
# (J1, 0.275 degrees, rounded up). Keep the correction inside that measured range.
ENCODER_BIN = 25. / 65535
STATIC_BIAS_MAX = np.deg2rad(.28)


def _vr_metadata(until, percent, dq):
    """Dora metadata supports scalar floats. Joint speeds are in radians per second."""
    if dq.shape != (7,) or not np.isfinite(dq).all():
        raise ValueError("Expected seven finite VR joint speeds")
    return {"vr_until_ns": until, "vr_speed_percent": percent,
            **{f"vr_dq{i}": float(v) for i, v in enumerate(dq, 1)}}


def run(node, limits, *, vr=False):
    vmax = np.full(7, np.deg2rad(MAX_VEL_DEG_S))
    accel = np.full(7, np.deg2rad(MAX_ACC_DEG_S2))
    vr_full_speed = np.deg2rad(VR_ARM_FULL_SPEED_DEG_S)
    empty_brake_accel = None
    percent = VR_SLOW_PERCENT
    acknowledged = False
    epoch = None
    command = target = None
    latest_actual = None
    velocity = np.zeros(7)
    sample_ns = last_seq = output_seq = 0
    pending_sample_ns = 0
    rejected_sample_ns = 0
    last_target_ns = 0
    observed_command = None
    static_bias = np.zeros(7)
    cartesian = False
    vertical_line = False
    vr_until = released_seq = 0

    def update_actual(q, stamp):
        nonlocal observed_command, latest_actual, sample_ns
        if cartesian and observed_command is not None:
            settled = ((np.abs(command - observed_command) <= ENCODER_BIN)
                       & (np.abs(q - latest_actual) <= ENCODER_BIN))
            static_bias[settled] = np.clip(
                (observed_command - q)[settled], -STATIC_BIAS_MAX, STATIC_BIAS_MAX)
        observed_command = command.copy()
        latest_actual = q
        sample_ns = stamp

    node.send_output("status", pa.array(["ready"]))
    for event in node:
        if event["type"] != "INPUT":
            continue
        key, value, meta = event["id"], event["value"], event["metadata"]
        if key == "session":
            state = value[0].as_py()
            if epoch is None and state["phase"] in ("idle", "ready"):
                continue
            if state["phase"] != "active" or not state["start_epoch"] or epoch not in (None, state["start_epoch"]):
                return
            if epoch is None:
                epoch = state["start_epoch"]
                # Only the CAN owner's active-session message selects the empty profile.
                if vr and meta.get("vr_empty_confirmed") is True:
                    empty_brake_accel = vr_full_speed / VR_ARM_RAMP_S
                    vr_full_speed = vr_empty_full_speed(vr_full_speed, DT)
                    vmax = vr_full_speed * VR_SLOW_PERCENT / VR_FAST_PERCENT
                command = np.asarray(state["captured_qpos"], dtype=float)
                if (command.shape != (8,) or not np.isfinite(command).all()
                        or np.any(command < limits[:,0]) or np.any(command > limits[:,1])):
                    raise ValueError("Captured position outside left teleoperation bounds")
                # Gravity validates motion relative to the handover posture.
                limits = session_limits(limits, command, margin_deg=.5)
                limits = limits[:7]
                command = command[:7]
                target = command.copy()
                # Handover already supplies the verified hold pose and its CAN receipt.
                # Dispatch the first hold without waiting for two asynchronous timers.
                stamp = state.get("captured_sample_time_ns")
                packet = build_qpos_output(command)
                now = time.time_ns()
                if type(stamp) is int and stamp > 0 and 0 <= now - stamp <= 100_000_000:
                    output_seq += 1
                    sample_ns = stamp
                    latest_actual = command.copy()
                    observed_command = command.copy()
                    pending_sample_ns = stamp
                    node.send_output("move_position_right", packet, {
                        "start_epoch": epoch, "command_seq": output_seq, "target_seq": 0,
                        "sample_time_ns": stamp, "command_time_ns": now,
                        **(_vr_metadata(0, percent, velocity) if vr else {}),
                    })
            continue
        if key == "finish_return":
            return
        if epoch is None:
            continue
        now = time.time_ns()
        if key == "dispatch_ack":
            if (not pending_sample_ns or meta.get("start_epoch") != epoch
                    or meta.get("command_seq") != output_seq):
                continue
            accepted = meta.get("accepted")
            dispatched = np.asarray(value.field("qpos")[0].values, dtype=float)
            if type(accepted) is not bool or dispatched.shape != (7,) or not np.isfinite(dispatched).all():
                raise ValueError("Invalid left-arm dispatch acknowledgement")
            command = dispatched
            acknowledged = accepted
            if not accepted:
                rejected_sample_ns = pending_sample_ns
                velocity.fill(0.)
            stamp = meta.get("feedback_time_ns")
            if (type(stamp) is int and stamp > sample_ns
                    and 0 <= now - stamp <= 200_000_000):
                measured = np.asarray(value.field("measured_qpos")[0].values, dtype=float)
                if measured.shape != (7,) or not np.isfinite(measured).all():
                    raise ValueError("Invalid measured arm feedback in dispatch acknowledgement")
                update_actual(measured, stamp)
            pending_sample_ns = 0
            continue
        if key in ("current_position", "target_position"):
            if vr and key == "target_position" and meta.get("start_epoch") == epoch:
                seq = meta.get("command_seq", 0)
                if type(seq) is not int or seq <= max(released_seq, last_seq):
                    continue
                if meta.get("vr_hold") is True:
                    released_seq = seq
                    vr_until = 0
                    continue
                until = meta.get("vr_until_ns")
                if type(until) is not int or until <= time.monotonic_ns():
                    continue
            stamp = meta.get("sample_time_ns", 0)
            if meta.get("start_epoch") != epoch or not 0 <= now - stamp <= 200_000_000:
                continue
            q = extract_qpos(value)
            if q is None:
                continue
            q = q[:7]
            if key == "current_position":
                if stamp > sample_ns:
                    update_actual(q, stamp)
            else:
                seq = meta.get("command_seq", 0)
                if seq <= 0 or (seq, stamp) <= (last_seq, last_target_ns):
                    continue
                if not last_seq:
                    if latest_actual is None or not 0 <= now - sample_ns <= 200_000_000:
                        continue
                    # The desktop soft workspace starts at the latest measured pose.
                    # The left graph already sent a hold. Start interpolating its
                    # command directly toward the key target to avoid a feedback jump.
                    workspace = session_limits(limits, latest_actual)
                    if np.any(workspace[:, 0] > workspace[:, 1]):
                        continue
                    limits = workspace
                if vr:
                    # Consecutive poses belong to one continuous gesture.
                    if time.monotonic_ns() >= vr_until:
                        velocity.fill(0.)
                    vr_until = until
                    percent = meta.get("vr_speed_percent")
                    if type(percent) is not int or percent != VR_FAST_PERCENT:
                        percent = VR_SLOW_PERCENT
                    vmax = vr_full_speed * percent / VR_FAST_PERCENT
                elif seq != last_seq:
                    velocity.fill(0)
                cartesian = meta.get("cartesian") is True
                vertical_line = cartesian and meta.get("vertical_line") is True
                if cartesian:
                    q = q.copy()
                    q[:7] += static_bias
                else:
                    static_bias.fill(0.)
                last_seq, last_target_ns = seq, stamp
                target = np.clip(q, limits[:, 0], limits[:, 1])
            continue
        if key != "tick" or not sample_ns:
            continue
        if not 0 <= now - sample_ns <= 200_000_000:
            return
        # Interpolate from the last physical reference accepted by the owner.
        # After a drop, wait for a newer encoder sample and take a single normal step.
        if pending_sample_ns or sample_ns <= rejected_sample_ns:
            continue
        if vr and (time.monotonic_ns() >= vr_until or
                   (empty_brake_accel is not None and now - sample_ns > VR_ARM_FEEDBACK_S * 1e9)):
            # Use the last acknowledged reference, including a late in-flight ACK.
            target = command.copy()
            velocity.fill(0.)
            cartesian = False
            static_bias.fill(0.)
            vr_until = 0
        if vr:
            proposed, velocity = vr_arm_reference(command, target, latest_actual, velocity,
                                                  vmax, vr_full_speed, DT, vertical_line=vertical_line,
                                                  empty_brake_accel=empty_brake_accel)
        else:
            proposed, velocity = arm_reference(command, target, velocity, vmax, accel, DT,
                                               vertical_line=vertical_line)
        packet = build_qpos_output(proposed)
        extra = {}
        if vr:
            # The final partial step can be nonzero even after the ramp resets
            # its internal velocity. Use the actual float32 wire positions.
            dq = np.zeros(7)
            if acknowledged and vr_until:
                wire = np.asarray(packet.field("qpos")[0].values, dtype=float)
                dq = np.clip((wire - command) / DT, -vr_full_speed, vr_full_speed)
            extra = _vr_metadata(vr_until, percent, dq)
        output_seq += 1
        pending_sample_ns = sample_ns
        node.send_output("move_position_right", packet,
                         {"start_epoch": epoch, "command_seq": output_seq, "target_seq": last_seq,
                          "sample_time_ns": sample_ns, "command_time_ns": time.time_ns(),
                          **extra})


if __name__ == "__main__":
    import sys
    run(dora.Node(), target_limits(), vr=sys.argv[1:] == ["--vr"])
