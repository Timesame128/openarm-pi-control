"""Quaternion operations shared by the desktop and collection keyboard controls."""
import math


def quat_multiply(q1, q2):
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2
    return [
        w1*w2 - x1*x2 - y1*y2 - z1*z2,
        w1*x2 + x1*w2 + y1*z2 - z1*y2,
        w1*y2 - x1*z2 + y1*w2 + z1*x2,
        w1*z2 + x1*y2 - y1*x2 + z1*w2,
    ]


def normalize_quaternion(q):
    norm = math.sqrt(sum(v*v for v in q))
    if norm < 1e-12:
        return [1., 0., 0., 0.]
    return [v / norm for v in q]


def rotate_about_axis(pose, axis, angle_deg):
    """Apply a reference-frame X/Y/Z rotation to the wxyz attitude at pose[3:7]."""
    if axis not in (0, 1, 2):
        raise ValueError("Rotation axis must be 0 (X), 1 (Y), or 2 (Z)")
    half = math.radians(angle_deg) / 2.
    delta = [math.cos(half), 0., 0., 0.]
    delta[axis + 1] = math.sin(half)
    pose[3:7] = normalize_quaternion(quat_multiply(delta, pose[3:7]))


def rotate_about_z(pose, angle_deg):
    """Apply a world-Z rotation in place to the wxyz attitude at pose[3:7]."""
    rotate_about_axis(pose, 2, angle_deg)
