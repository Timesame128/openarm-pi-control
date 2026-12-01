import math
import time

import dora
import numpy as np
import pyarrow as pa


# ============================================================
# Control parameters
# ============================================================

RATE_HZ = 50.0
DT = 1.0 / RATE_HZ

# J1 ~ J7
MAX_VEL_DEG_S = 2.0
MAX_ACC_DEG_S2 = 8.0

# J8
GRIPPER_MAX_VEL_DEG_S = 10.0
GRIPPER_MAX_ACC_DEG_S2 = 40.0

POSITION_EPS_DEG = 0.005
VELOCITY_EPS_DEG_S = 0.01

# Print HOLD tracking information once per second
HOLD_LOG_EVERY_TICKS = 50


QPOS_TYPE = pa.struct(
    {
        "qpos": pa.list_(pa.float32())
    }
)


def extract_qpos(value):
    try:
        if isinstance(value, pa.StructArray):

            if "qpos" not in value.type.names:
                return None

            q = np.asarray(
                value.field("qpos")[0].values,
                dtype=np.float64,
            )

        else:
            q = np.asarray(
                value,
                dtype=np.float64,
            )

        q = q.reshape(-1)

        if q.shape != (8,):
            return None

        if not np.all(np.isfinite(q)):
            return None

        return q

    except Exception:
        return None


def build_qpos_output(q):
    return pa.array(
        [
            {
                "qpos": np.asarray(
                    q,
                    dtype=np.float32,
                ).tolist()
            }
        ],
        type=QPOS_TYPE,
    )


def format_deg(q):
    values = np.rad2deg(q)

    return "[" + ", ".join(
        f"{v:+.2f}"
        for v in values
    ) + "]"


def main():
    node = dora.Node()

    node.send_output(
        "status",
        pa.array(["ready"]),
    )

    # ========================================================
    # Runtime state
    # ========================================================

    epoch = None
    terminal = False
    sample_ns = 0
    target_seq = 0
    output_seq = 0
    captured_qpos = None
    start_actual = None
    latest_actual = None

    latest_qtorque = None

    current_command = None

    target = None

    velocity = np.zeros(
        8,
        dtype=np.float64,
    )

    moving = False

    motion_tick_count = 0

    hold_tick_count = 0

    # --------------------------------------------------------
    # Command continuity flag
    #
    # First target:
    #   synchronize once to latest REAL qpos.
    #
    # Later targets:
    #   continue from the previous command.
    # --------------------------------------------------------

    has_received_target = False
   
    # --------------------------------------------------------
    # Post-handover soft motion envelope
    #
    # J1-J7 are limited relative to the REAL qpos captured
    # when the first external target arrives.
    #
    # J8 is intentionally excluded here because the gripper
    # has its own position limits and POS_FORCE path.
    # --------------------------------------------------------

    # --------------------------------------------------------
    # Per-joint post-handover soft workspace
    #
    # Relative to the REAL qpos captured when the first
    # external target arrives.
    #
    # J2 has an asymmetric negative range because its
    # configured physical lower limit is close to -10 deg.
    #
    # J8 is excluded and keeps its own gripper limits.
    # --------------------------------------------------------

    # Tightened first-test envelope: +/- 0.05 rad from session capture.
    SOFT_LOWER_DEG = np.rad2deg(np.full(7, -0.05))
    SOFT_UPPER_DEG = np.rad2deg(np.full(7, +0.05))

    soft_lower_rad = np.deg2rad(
        SOFT_LOWER_DEG
    )

    soft_upper_rad = np.deg2rad(
        SOFT_UPPER_DEG
    )

    soft_limit_reference = None

    # ========================================================
    # Limits
    # ========================================================

    max_vel = np.deg2rad(
        np.array(
            [MAX_VEL_DEG_S] * 7
            + [GRIPPER_MAX_VEL_DEG_S],
            dtype=np.float64,
        )
    )

    max_acc = np.deg2rad(
        np.array(
            [MAX_ACC_DEG_S2] * 7
            + [GRIPPER_MAX_ACC_DEG_S2],
            dtype=np.float64,
        )
    )

    position_eps = math.radians(
        POSITION_EPS_DEG
    )

    velocity_eps = math.radians(
        VELOCITY_EPS_DEG_S
    )

    print(
        "[SMOOTHER] ready | "
        f"{RATE_HZ:.0f} Hz | "
        f"arm vmax={MAX_VEL_DEG_S:.1f} deg/s | "
        f"amax={MAX_ACC_DEG_S2:.1f} deg/s^2 | "
        "HOLD diagnostic enabled",
        flush=True,
    )

    # ========================================================
    # Dora event loop
    # ========================================================

    for event in node:

        if event["type"] != "INPUT":
            continue

        event_id = event["id"]
        metadata = event.get("metadata", {})
        if event_id in {"session", "finish_return"}:
            if event_id == "session":
                row = event["value"].to_pylist()[0]
                candidate = row.get("start_epoch")
                if row.get("phase") in {"idle", "ready"} and epoch is None:
                    continue
                if row.get("phase") == "active" and candidate and not terminal:
                    if epoch is None:
                        capture = row.get("captured_qpos")
                        capture_ns = row.get("captured_sample_time_ns")
                        if (not isinstance(capture,list) or len(capture)!=8
                            or not all(isinstance(x,(int,float)) and math.isfinite(x) for x in capture)
                            or not isinstance(capture_ns,int) or capture_ns<=0):
                            terminal = True
                            continue
                        captured_qpos = np.asarray(capture,dtype=np.float64)
                        epoch = candidate
                    elif candidate != epoch:
                        terminal = True
                    if not terminal:
                        continue
            terminal = True
            target = current_command = latest_actual = None
            velocity[:] = 0
            moving = False
            continue
        if terminal or not epoch:
            continue
        if event_id != "tick":
            if metadata.get("start_epoch") != epoch:
                continue
            stamp = metadata.get("sample_time_ns", 0)
            if not 0 <= time.time_ns() - stamp <= 200_000_000:
                continue
        if event_id == "target_position":
            seq = metadata.get("command_seq", 0)
            if not isinstance(seq,int) or seq <= target_seq:
                continue
        if event_id == "tick" and sample_ns == 0:
            continue
        if event_id == "tick" and not 0 <= time.time_ns()-sample_ns <= 200_000_000:
            # Staleness latches closed, no old target replay after recovery.
            terminal = True
            target = current_command = None
            velocity[:] = 0
            continue

        # ====================================================
        # Actual robot qpos
        # ====================================================

        if event_id == "current_position":

            q = extract_qpos(
                event["value"]
            )

            if q is None:
                continue

            latest_actual = q.copy()
            sample_ns = stamp
            if start_actual is None:
                start_actual = captured_qpos.copy()
                # Active session + first verified matching feedback: hold exactly
                # the captured pose before any key. This is not an external
                # target and never reuses a target from a previous epoch.
                target = start_actual.copy()
                soft_limit_reference = start_actual.copy()

            if current_command is None:

                current_command = start_actual.copy()

                velocity[:] = 0.0

                print(
                    "[SMOOTHER] initialized from real qpos",
                    flush=True,
                )

            continue

        # ====================================================
        # Full robot state
        # ====================================================

        if event_id == "state":

            try:
                value = event["value"]

                if (
                    isinstance(value, pa.StructArray)
                    and "qtorque" in value.type.names
                ):

                    qtorque = np.asarray(
                        value.field(
                            "qtorque"
                        )[0].values,
                        dtype=np.float64,
                    ).reshape(-1)

                    if (
                        qtorque.shape == (8,)
                        and np.all(
                            np.isfinite(
                                qtorque
                            )
                        )
                    ):

                        latest_qtorque = (
                            qtorque.copy()
                        )

            except Exception as e:

                print(
                    "[SMOOTHER] state parse error: "
                    + repr(e),
                    flush=True,
                )

            continue

        # ====================================================
        # New target
        # ====================================================

        if event_id == "target_position":

            q = extract_qpos(
                event["value"]
            )

            if q is None:

                print(
                    "[SMOOTHER] invalid target ignored",
                    flush=True,
                )

                continue

            if latest_actual is None:

                print(
                    "[SMOOTHER] target ignored: "
                    "waiting for real qpos",
                    flush=True,
                )

                continue

            # ------------------------------------------------
            # Command continuity
            #
            # First external target:
            #     begin from latest REAL qpos.
            #
            # Later external targets:
            #     begin from previous current_command.
            #
            # This prevents a later target from jumping the
            # command back to the measured robot position.
            # ------------------------------------------------

            if not has_received_target:

                # Preserve captured-position HOLD continuity. Do not jump to
                # newer measured sag when the first external key target arrives.
                if current_command is None:
                    current_command = start_actual.copy()

                soft_limit_reference = start_actual.copy()

                has_received_target = True

                print(
                    "[SMOOTHER] first target anchored to real qpos",
                    flush=True,
                )

                print(
                    "[SMOOTHER SOFT LIMIT] "
                    "reference_deg = "
                    + format_deg(
                        soft_limit_reference
                    ),
                    flush=True,
                )

                print(
                    "[SMOOTHER SOFT LIMIT] "
                    "workspace_deg | "
                    "J1-J7=+/-0.05 rad from session start; J8 held",
                    flush=True,
                )

            else:

                print(
                    "[SMOOTHER] continuing from previous command",
                    flush=True,
                )

            # ------------------------------------------------
            # J1-J7 soft envelope
            #
            # Clamp the requested physical target BEFORE it
            # becomes the smoother target.
            #
            # This guarantees that:
            #
            #   smoother output == allowed physical action
            #
            # and prevents the downstream GravityDriver from
            # repeatedly rejecting an unreachable target.
            #
            # J8 is deliberately untouched.
            # ------------------------------------------------

            requested_target = q.copy()

            if abs(q[7] - start_actual[7]) > 1e-6:
                continue
            target = q.copy()
            target[7] = start_actual[7]
            target_seq = seq

            lower = (
                soft_limit_reference[:7]
                + soft_lower_rad
            )

            upper = (
                soft_limit_reference[:7]
                + soft_upper_rad
            )

            target[:7] = np.clip(
                target[:7],
                lower,
                upper,
            )

            clipped = (
                np.abs(
                    target[:7]
                    - requested_target[:7]
                )
                > 1e-12
            )

            if np.any(clipped):

                clipped_indices = np.where(
                    clipped
                )[0]

                for joint_index in clipped_indices:

                    requested_offset_deg = math.degrees(
                        requested_target[joint_index]
                        - soft_limit_reference[joint_index]
                    )

                    clamped_offset_deg = math.degrees(
                        target[joint_index]
                        - soft_limit_reference[joint_index]
                    )

                    print(
                        "[SMOOTHER SOFT LIMIT] "
                        f"J{joint_index + 1} "
                        f"requested={requested_offset_deg:+.3f} deg "
                        f"-> clamped={clamped_offset_deg:+.3f} deg "
                        f"(limit="
                        f"{SOFT_LOWER_DEG[joint_index]:+.3f}/"
                        f"{SOFT_UPPER_DEG[joint_index]:+.3f} deg)",
                        flush=True,
                    )

            # Start each new trajectory with zero commanded
            # velocity, but preserve current_command position.
            velocity[:] = 0.0

            moving = True

            motion_tick_count = 0

            hold_tick_count = 0

            delta_deg = np.rad2deg(
                target
                - current_command
            )

            print(
                "[SMOOTHER] new target | "
                f"max_delta="
                f"{np.max(np.abs(delta_deg)):.3f} deg",
                flush=True,
            )

            print(
                "[SMOOTHER] start actual_deg = "
                + format_deg(
                    latest_actual
                ),
                flush=True,
            )

            print(
                "[SMOOTHER] start command_deg = "
                + format_deg(
                    current_command
                ),
                flush=True,
            )

            print(
                "[SMOOTHER] start target_deg = "
                + format_deg(
                    target
                ),
                flush=True,
            )

            continue

        # ====================================================
        # 50 Hz control tick
        # ====================================================

        if event_id != "tick":
            continue

        if current_command is None:
            continue

        # ====================================================
        # MOVING
        # ====================================================

        if (
            moving
            and target is not None
        ):

            error = (
                target
                - current_command
            )

            # ------------------------------------------------
            # Braking-limited desired velocity
            # ------------------------------------------------

            braking_velocity = np.sqrt(
                2.0
                * max_acc
                * np.abs(error)
            )

            desired_speed = np.minimum(
                max_vel,
                braking_velocity,
            )

            desired_velocity = (
                np.sign(error)
                * desired_speed
            )

            # ------------------------------------------------
            # Acceleration limiting
            # ------------------------------------------------

            dv = (
                desired_velocity
                - velocity
            )

            max_dv = (
                max_acc
                * DT
            )

            dv = np.clip(
                dv,
                -max_dv,
                max_dv,
            )

            velocity += dv

            # ------------------------------------------------
            # Integrate one control step
            # ------------------------------------------------

            step = (
                velocity
                * DT
            )

            overshoot = (
                np.abs(step)
                >= np.abs(error)
            )

            step[overshoot] = (
                error[overshoot]
            )

            current_command += step

            velocity[overshoot] = 0.0

            # ------------------------------------------------
            # Send command
            # ------------------------------------------------

            output_seq += 1
            node.send_output(
                "move_position_right",
                build_qpos_output(current_command),
                {"start_epoch": epoch, "command_seq": output_seq,
                 "target_seq": target_seq, "sample_time_ns": sample_ns,
                 "command_time_ns": time.time_ns()},
            )

            motion_tick_count += 1

            # ------------------------------------------------
            # Motion diagnostic every 5 ticks = 0.1 s
            # ------------------------------------------------

            if motion_tick_count % 5 == 0:

                remaining_deg = np.rad2deg(
                    target
                    - current_command
                )

                step_deg = np.rad2deg(
                    step
                )

                print(
                    "[SMOOTHER] running | "
                    f"max_step="
                    f"{np.max(np.abs(step_deg)):.4f} deg | "
                    f"remaining="
                    f"{np.max(np.abs(remaining_deg)):.4f} deg",
                    flush=True,
                )

                if latest_actual is not None:

                    tracking_error_deg = np.rad2deg(
                        current_command
                        - latest_actual
                    )

                    print(
                        "[TRACK] cmd_deg    = "
                        + format_deg(
                            current_command
                        ),
                        flush=True,
                    )

                    print(
                        "[TRACK] actual_deg = "
                        + format_deg(
                            latest_actual
                        ),
                        flush=True,
                    )

                    print(
                        "[TRACK] error_deg  = "
                        + format_deg(
                            current_command
                            - latest_actual
                        )
                        + " | max="
                        + f"{np.max(np.abs(tracking_error_deg)):.3f} deg",
                        flush=True,
                    )

            # ------------------------------------------------
            # Command trajectory reached target
            # ------------------------------------------------

            remaining = np.max(
                np.abs(
                    target
                    - current_command
                )
            )

            speed = np.max(
                np.abs(
                    velocity
                )
            )

            if (
                remaining <= position_eps
                and speed <= velocity_eps
            ):

                current_command = (
                    target.copy()
                )

                velocity[:] = 0.0

                moving = False

                hold_tick_count = 0

                # Already sent this tick; next HOLD tick emits the final value.
                # Suppress the native duplicate (which had no epoch metadata).

                print(
                    "[SMOOTHER] command target reached -> HOLD",
                    flush=True,
                )

            continue

        # ====================================================
        # HOLD
        #
        # Continue sending the final target at 50 Hz.
        # ====================================================

        if (
            not moving
            and target is not None
        ):

            current_command = (
                target.copy()
            )

            output_seq += 1
            node.send_output(
                "move_position_right",
                build_qpos_output(current_command),
                {"start_epoch": epoch, "command_seq": output_seq,
                 "target_seq": target_seq, "sample_time_ns": sample_ns,
                 "command_time_ns": time.time_ns()},
            )

            hold_tick_count += 1

            # ------------------------------------------------
            # HOLD diagnostic once per second
            # ------------------------------------------------

            if (
                hold_tick_count
                % HOLD_LOG_EVERY_TICKS
                == 0
            ):

                if latest_actual is None:
                    continue

                error = (
                    target
                    - latest_actual
                )

                error_deg = np.rad2deg(
                    error
                )

                print(
                    "[HOLD] target_deg = "
                    + format_deg(
                        target
                    ),
                    flush=True,
                )

                print(
                    "[HOLD] actual_deg = "
                    + format_deg(
                        latest_actual
                    ),
                    flush=True,
                )

                print(
                    "[HOLD] error_deg  = "
                    + format_deg(
                        error
                    )
                    + " | max="
                    + f"{np.max(np.abs(error_deg)):.3f} deg",
                    flush=True,
                )

                if latest_qtorque is not None:

                    print(
                        "[HOLD] qtorque   = ["
                        + ", ".join(
                            f"{v:+.3f}"
                            for v
                            in latest_qtorque
                        )
                        + "]",
                        flush=True,
                    )


if __name__ == "__main__":
    main()
