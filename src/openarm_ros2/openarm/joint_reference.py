"""Compute a single joint-space reference step. Positions and velocities use radians."""
import numpy as np

from openarm_motor_manager.config.left import (
    JAW_SPEED, VR_ARM_BUDGET_S, VR_ARM_FEEDBACK_S, VR_ARM_MAX_LEAD_RAD, VR_ARM_RAMP_S,
)

# Empty-jaw MIT trial 20261026T110231Z_c13871 used full rate through
# 0.015 rad of tracking error and its minimum rate at 0.020 rad.
JAW_FULL_RATE_LEAD = .015
JAW_LEAD = .020


def next_joint_reference(command, target, measured, velocity, vmax, accel, dt, *, vertical_line=False):
    """Return the proposed position and velocity, starting from the last accepted command."""
    error = target - command
    # Keep the requested opening, but advance the moving reference only as
    # the encoder follows. At a stall, hold rather than reverse the command.
    jaw_direction = np.sign(error[7])
    headroom = JAW_LEAD - jaw_direction * (command[7] - measured[7])
    error[7] = jaw_direction * min(abs(error[7]), max(0., headroom))
    desired = np.sign(error) * np.minimum(vmax, np.sqrt(2 * accel * np.abs(error)))
    rate = np.clip(headroom / (JAW_LEAD - JAW_FULL_RATE_LEAD), .05, 1.)
    desired[7] = np.clip(desired[7], -JAW_SPEED * rate, JAW_SPEED * rate)
    if vertical_line:
        # Advance all arm joints by the same fraction of the vertical IK move.
        # Independent caps let the shoulder outrun the elbow on a Z step.
        arm_error = error[:7]
        moving = arm_error != 0
        if moving.any():
            fraction_per_second = np.min(np.abs(desired[:7][moving] / arm_error[moving]))
            desired[:7] = fraction_per_second * arm_error
    change = desired - velocity
    increment = np.clip(change, -accel * dt, accel * dt)
    if vertical_line:
        acceleration_ratio = np.max(np.abs(change[:7]) / (accel[:7] * dt))
        increment[:7] = change[:7] / max(1., acceleration_ratio)
    velocity = velocity + increment
    step = velocity * dt
    at_target = (error == 0.) | ((step * error > 0.) & (np.abs(step) >= np.abs(error)))
    step[at_target] = error[at_target]
    velocity[at_target] = 0.
    return command + step, velocity


def vr_braking_speed(headroom, accel, dt):
    """Speed whose next step, feedback window and braking travel fit in headroom."""
    a_t = accel * (dt + VR_ARM_FEEDBACK_S)
    return np.sqrt(a_t * a_t + 2. * accel * np.maximum(0., headroom)) - a_t


def vr_empty_full_speed(loaded_speed, dt):
    return vr_braking_speed(VR_ARM_MAX_LEAD_RAD, loaded_speed / VR_ARM_RAMP_S, dt)


def vr_arm_reference(command, target, measured, velocity, vmax, full_speed, dt, *,
                     vertical_line=False, empty_brake_accel=None):
    """Limit each axis's advance without blocking retreat towards the encoder."""
    lead = np.sign(target - command) * (command - measured)
    if empty_brake_accel is None:
        available = np.maximum(0., VR_ARM_MAX_LEAD_RAD - lead) / VR_ARM_BUDGET_S
        accel = np.where(np.abs(velocity) > vmax, full_speed, vmax) / VR_ARM_RAMP_S
    else:
        # Keep the original per-gear acceleration, including fast braking on a downshift.
        accel = np.where(np.abs(velocity) > vmax, 1., vmax / full_speed) * empty_brake_accel
        available = vr_braking_speed(VR_ARM_MAX_LEAD_RAD - np.maximum(0., lead), accel, dt)
    proposed, velocity = arm_reference(command, target, velocity, np.minimum(vmax, available),
                                       accel, dt, vertical_line=vertical_line)
    if empty_brake_accel is not None:
        # During a reversal the proposed step can still point away from the encoder.
        # A suddenly smaller margin must also limit that outgoing step.
        delta = proposed - command
        outgoing_lead = np.maximum(0., np.sign(delta) * (command - measured))
        step_cap = dt * vr_braking_speed(VR_ARM_MAX_LEAD_RAD - outgoing_lead, accel, dt)
        bounded = np.clip(delta, -step_cap, step_cap)
        velocity = np.where(bounded != delta, bounded / dt, velocity)
        proposed = command + bounded
    # A sudden load change can consume the remaining margin during braking.
    # Bound further advance without commanding an unsolicited reverse move.
    limited = np.clip(proposed, np.minimum(command, measured - VR_ARM_MAX_LEAD_RAD),
                      np.maximum(command, measured + VR_ARM_MAX_LEAD_RAD))
    velocity[limited != proposed] = 0.
    return limited, velocity


def arm_reference(command, target, velocity, vmax, accel, dt, *, vertical_line=False):
    """Advance only the seven arm references from their accepted position."""
    error = target - command
    desired = np.sign(error) * np.minimum(vmax, np.sqrt(2 * accel * np.abs(error)))
    if vertical_line:
        # Advance all arm joints by the same fraction of the vertical IK move.
        # Independent caps let the shoulder outrun the elbow on a Z step.
        arm_error = error[:7]
        moving = arm_error != 0
        if moving.any():
            fraction_per_second = np.min(np.abs(desired[:7][moving] / arm_error[moving]))
            desired[:7] = fraction_per_second * arm_error
    change = desired - velocity
    increment = np.clip(change, -accel * dt, accel * dt)
    if vertical_line:
        acceleration_ratio = np.max(np.abs(change[:7]) / (accel[:7] * dt))
        increment[:7] = change[:7] / max(1., acceleration_ratio)
    velocity = velocity + increment
    step = velocity * dt
    at_target = (error == 0.) | ((step * error > 0.) & (np.abs(step) >= np.abs(error)))
    step[at_target] = error[at_target]
    velocity[at_target] = 0.
    return command + step, velocity
