"""Interpret operator input in arm_origin. Pose order is xyz, wxyz, jaw (m, rad)."""
import math

from dora_openarm_keyboard.rotation import rotate_about_axis


ROTATION_KEYS = {"u": (0, 5.), "o": (0, -5.),
                 "i": (1, 5.), "k": (1, -5.),
                 "j": (2, 5.), "l": (2, -5.)}
CARTESIAN_KEYS = frozenset("wsadrfgh") | frozenset(ROTATION_KEYS)
JOINT_KEY_MAP = {
    "q": (0, +1),
    "a": (0, -1),

    "w": (1, +1),
    "s": (1, -1),

    "e": (2, +1),
    "d": (2, -1),

    "r": (3, +1),
    "f": (3, -1),

    "t": (4, +1),
    "g": (4, -1),

    "y": (5, +1),
    "h": (5, -1),

    "u": (6, +1),
    "j": (6, -1),

    "i": (7, +1),
    "k": (7, -1),
}


class CartesianTarget:
    def __init__(self, pose, approach):
        self.pose = pose.copy()
        self.line_start = self.line_key = None
        self.directions = {"w": approach, "s": -approach, "a": (0, 1, 0), "d": (0, -1, 0),
                           "r": (0, 0, 1), "f": (0, 0, -1)}

    def apply(self, key, measured_pose, step_m, jaw_limits):
        if key in self.directions:
            if self.line_key != key:
                self.pose[:7] = measured_pose[:7]
                self.line_start = measured_pose[:3].copy()
                self.line_key = key
            for axis, component in enumerate(self.directions[key]):
                self.pose[axis] += component * step_m
        elif key in ROTATION_KEYS:
            self.line_start = self.line_key = None
            self.pose[:7] = measured_pose[:7]
            axis, angle = ROTATION_KEYS[key]
            rotate_about_axis(self.pose, axis, angle)
        elif key in ("g", "h"):
            lower, upper = jaw_limits
            self.pose[7] = min(upper, max(lower, self.pose[7] + (-.05 if key == "g" else .05)))
        else:
            raise ValueError(f"Unknown Cartesian key {key!r}")


def step_joint(target, key, limits):
    axis, direction = JOINT_KEY_MAP[key]
    lower, upper = limits[axis]
    target[axis] = min(upper, max(lower, target[axis] + direction * math.radians(.5)))
    return axis
