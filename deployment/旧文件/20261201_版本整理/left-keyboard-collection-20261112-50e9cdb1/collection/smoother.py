"""Desktop 50 Hz braking-limited joint smoother with the left hardware profile."""
import time

import dora
import numpy as np
import pyarrow as pa
from dora_openarm_smoother.main import DT, MAX_ACC_DEG_S2, MAX_VEL_DEG_S, build_qpos_output, extract_qpos
from teleop_limits import JAW_ACCEL, JAW_SPEED, session_limits, target_limits

# Encoder bin width and the largest settled arm-axis bias observed in episode 5
# (J1, 0.275 degrees, rounded up). Keep the correction inside that measured range.
ENCODER_BIN = 25. / 65535
STATIC_BIAS_MAX = np.deg2rad(.28)

# Empty-jaw MIT trial 20261026T110231Z_c13871 used full rate through
# 0.015 rad of tracking error and its minimum rate at 0.020 rad.
JAW_FULL_RATE_LEAD = .015
JAW_LEAD = .020


def run(node, limits):
    vmax = np.r_[np.full(7, np.deg2rad(MAX_VEL_DEG_S)), JAW_SPEED]
    accel = np.r_[np.full(7, np.deg2rad(MAX_ACC_DEG_S2)), JAW_ACCEL]
    epoch = None
    command = target = None
    latest_actual = None
    velocity = np.zeros(8)
    sample_ns = last_seq = output_seq = 0
    pending_sample_ns = 0
    rejected_sample_ns = 0
    last_target_ns = 0
    observed_command = None
    static_bias = np.zeros(7)
    cartesian = False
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
                command = np.asarray(state["captured_qpos"], dtype=float)
                if (command.shape != (8,) or not np.isfinite(command).all()
                        or np.any(command < limits[:,0]) or np.any(command > limits[:,1])):
                    raise ValueError("Captured position outside left teleoperation bounds")
                # Gravity validates motion relative to the handover posture.
                limits = session_limits(limits, command, margin_deg=.5)
                target = command.copy()
                # Handover already supplies the verified hold pose and its CAN receipt.
                # Dispatch the first hold without waiting for two asynchronous timers.
                stamp = state.get("captured_sample_time_ns")
                packet = build_qpos_output(command)
                now = time.time_ns()
                if type(stamp) is int and stamp > 0 and 0 <= now - stamp <= 100_000_000:
                    output_seq += 1
                    pending_sample_ns = stamp
                    node.send_output("move_position_right", packet, {
                        "start_epoch": epoch, "command_seq": output_seq, "target_seq": 0,
                        "jaw_goal": float(command[7]), "sample_time_ns": stamp, "command_time_ns": now,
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
            dispatched = extract_qpos(value)
            if type(accepted) is not bool or dispatched is None:
                raise ValueError("Invalid left-arm dispatch acknowledgement")
            command = dispatched
            if not accepted:
                rejected_sample_ns = pending_sample_ns
                velocity.fill(0.)
                # The owner queried all eight encoders while validating this
                # command. Use their original receipt, or wait for a newer poll.
                stamp = meta.get("feedback_time_ns")
                if (type(stamp) is int and stamp > max(sample_ns, rejected_sample_ns)
                        and 0 <= now - stamp <= 200_000_000
                        and "measured_qpos" in value.type.names):
                    measured = extract_qpos(value.field("measured_qpos")[0].values)
                    if measured is not None:
                        latest_actual = measured
                        observed_command = command.copy()
                        sample_ns = stamp
            pending_sample_ns = 0
            continue
        if key in ("current_position", "target_position"):
            stamp = meta.get("sample_time_ns", 0)
            if meta.get("start_epoch") != epoch or not 0 <= now - stamp <= 200_000_000:
                continue
            q = extract_qpos(value)
            if q is None:
                continue
            if key == "current_position":
                if stamp > sample_ns:
                    if cartesian and observed_command is not None:
                        # Estimate load error only on axes stationary over the
                        # observation interval. No accumulation of TCP error.
                        settled = ((np.abs(command[:7] - observed_command[:7]) <= ENCODER_BIN)
                                   & (np.abs(q[:7] - latest_actual[:7]) <= ENCODER_BIN))
                        static_bias[settled] = np.clip(
                            (observed_command[:7] - q[:7])[settled], -STATIC_BIAS_MAX, STATIC_BIAS_MAX)
                    observed_command = command.copy()
                    latest_actual = q
                    sample_ns = stamp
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
                if seq != last_seq:
                    velocity.fill(0)
                cartesian = meta.get("cartesian") is True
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
        error = target - command
        # Keep the requested opening, but advance the moving reference only as
        # the encoder follows. At a stall, hold rather than reverse the command.
        jaw_direction = np.sign(error[7])
        headroom = JAW_LEAD - jaw_direction * (command[7] - latest_actual[7])
        error[7] = jaw_direction * min(abs(error[7]), max(0., headroom))
        desired = np.sign(error) * np.minimum(vmax, np.sqrt(2 * accel * np.abs(error)))
        rate = np.clip(headroom / (JAW_LEAD - JAW_FULL_RATE_LEAD), .05, 1.)
        desired[7] = np.clip(desired[7], -JAW_SPEED * rate, JAW_SPEED * rate)
        velocity += np.clip(desired - velocity, -accel * DT, accel * DT)
        step = velocity * DT
        at_target = (error == 0.) | ((step * error > 0.) & (np.abs(step) >= np.abs(error)))
        step[at_target] = error[at_target]
        velocity[at_target] = 0.
        output_seq += 1
        pending_sample_ns = sample_ns
        node.send_output("move_position_right", build_qpos_output(command + step),
                         {"start_epoch": epoch, "command_seq": output_seq, "target_seq": last_seq,
                          "jaw_goal": float(target[7]),
                          "sample_time_ns": sample_ns, "command_time_ns": time.time_ns()})


if __name__ == "__main__":
    run(dora.Node(), target_limits())
