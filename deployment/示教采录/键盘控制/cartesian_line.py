"""Cartesian waypoints in the arm_origin frame. Distances are in metres."""
import math

import numpy as np


LOOKAHEAD_M = 0.001


def approach_direction(value):
    vector = np.asarray([float(x) for x in value.split(",")])
    length = np.linalg.norm(vector)
    if vector.shape != (3,) or not np.isfinite(length) or length == 0:
        raise ValueError("OPENARM_APPROACH_DIRECTION must contain three finite XYZ values with nonzero norm")
    return vector / length


def line_waypoint(start, end, actual):
    """Interpolate one reference on the segment using the encoder TCP projection."""
    delta = np.subtract(end, start, dtype=float)
    length = np.linalg.norm(delta)
    if length == 0:
        return np.asarray(start, dtype=float), float(np.linalg.norm(np.subtract(actual, start)))
    unit = delta / length
    offset = np.subtract(actual, start)
    along = float(offset @ unit)
    lateral = float(np.linalg.norm(offset - along * unit))
    # Intersection of the reference line and a sphere around the measured TCP.
    # Outside the sphere's reach, aim at the perpendicular foot first.
    forward = math.sqrt(max(0., LOOKAHEAD_M**2 - lateral**2))
    fraction = np.clip((along + forward) / length, 0., 1.)
    return start + fraction * delta, lateral
