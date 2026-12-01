"""Compute a single joint-space reference step. Positions and velocities use radians."""
import numpy as np

from teleop_limits import JAW_SPEED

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
