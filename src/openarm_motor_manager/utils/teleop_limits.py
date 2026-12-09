"""Left native coordinates are encoder radians minus the configured offsets."""
import os
from pathlib import Path

import numpy as np
import yaml

from ..config.left import (
    CLOSED_RAW, DEFAULT_CONFIG, JAW_ACCEL, JAW_SPEED, OPEN_RAW, VR_ARM_BUDGET_S,
    VR_ARM_FULL_SPEED_DEG_S, VR_ARM_MAX_LEAD_RAD, VR_ARM_RAMP_S, VR_FAST_PERCENT, VR_SLOW_PERCENT,
)


def config_path(side="left"):
    if side not in ("left", "right"):
        raise ValueError("Unknown arm side")
    default = DEFAULT_CONFIG if side == "left" else DEFAULT_CONFIG.with_name("right-safe-native.yaml")
    return Path(os.environ.get(f"OPENARM_{side.upper()}_CONFIG", default))


def target_limits():
    return left_target_limits(yaml.safe_load(config_path().read_text(encoding="utf-8")))


def left_target_limits(config):
    limits = np.asarray(config["joint_limits"]["left_arm"], dtype=float).copy()
    if limits.shape != (8, 2) or not np.isfinite(limits).all():
        raise ValueError("Expected eight calibrated left joint limits")
    offset = config["joint_offsets"]["left_arm"][7]
    limits[7, 0] = max(limits[7, 0], CLOSED_RAW - offset)
    limits[7, 1] = min(limits[7, 1], OPEN_RAW - offset)
    if not np.all(limits[:, 0] < limits[:, 1]):
        raise ValueError("Empty left joint or gripper interval")
    return limits


def session_limits(absolute, captured, *, margin_deg=0.0):
    """Intersect the desktop capture-relative envelope with the left calibration."""
    # Desktop -15/+30 (J1) and -8/+15 (J2) reflect to the opposite side.
    # J4 flexion keeps its sign. The other desktop ranges are symmetric.
    relative = np.deg2rad(np.array([[-30,15], [-15,8], [-15,15], [-60,15],
                                    [-15,15], [-25,25], [-25,25]]) + [-margin_deg, margin_deg])
    limits = absolute.copy()
    limits[:7,0] = np.maximum(limits[:7,0], captured[:7] + relative[:,0])
    limits[:7,1] = np.minimum(limits[:7,1], captured[:7] + relative[:,1])
    return limits
