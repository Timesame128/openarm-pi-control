"""Relative VR arm pose in arm_origin and absolute trigger-to-jaw mapping."""
from dataclasses import dataclass
import math

import numpy as np
from scipy.spatial.transform import Rotation

# WebXR right/up/back -> arm forward/left/up. Both bases are right handed.
BASIS = np.array([[0., 0., -1.], [-1., 0., 0.], [0., 1., 0.]])
FRAME_NS = 150_000_000


@dataclass(frozen=True)
class Sample:
    side: str
    position: np.ndarray
    rotation: Rotation
    grip: bool
    trigger: float
    record: bool
    fail: bool
    sent_ns: int
    generation: int

    @classmethod
    def parse(cls, row, sent_ns, generation):
        if not isinstance(row, dict) or row.get("tracked") is not True:
            raise ValueError("No tracked controller")
        if row.get("hand") not in ("left", "right"):
            raise ValueError("Missing controller handedness")
        p, q = row.get("p"), row.get("q")
        if not (isinstance(p, list) and len(p) == 3 and isinstance(q, list) and len(q) == 4):
            raise ValueError("Invalid grip pose")
        t = row.get("trigger")
        if (not all(type(x) in (float, int) and math.isfinite(x) for x in [*p, *q, t])
                or not 0 <= t <= 1 or abs(np.linalg.norm(q) - 1) > .001
                or not all(type(row.get(k)) is bool for k in ("grip", "record", "fail"))):
            raise ValueError("Invalid controller fields")
        return cls(row["hand"], np.asarray(p, dtype=float), Rotation.from_quat(q), row["grip"], t,
                   row["record"], row["fail"], sent_ns, generation)


class Clutch:
    """Anchor the hand to the measured TCP. The trigger selects the jaw opening."""

    def __init__(self, jaw_limits, side="left"):
        self.side = side
        self.limits = jaw_limits
        self.reset()

    def reset(self):
        self.anchor = None
        self.released = False
        self.generation = None

    def update(self, sample, now_ns, pose, jaw):
        if (sample is None or sample.side != self.side or not 0 <= now_ns - sample.sent_ns <= FRAME_NS
                or pose is None or jaw is None):
            self.reset()
            return None
        if sample.generation != self.generation:
            self.reset()
            self.generation = sample.generation
        if not sample.grip:
            self.released = True
            self.anchor = None
            return None
        if not self.released:
            return None
        if self.anchor is None:
            self.anchor = sample, pose.copy()
        start, tcp = self.anchor
        p = tcp[:3] + BASIS @ (sample.position - start.position)
        delta = (sample.rotation * start.rotation.inv()).as_matrix()
        rotation = Rotation.from_matrix(BASIS @ delta @ BASIS.T) * Rotation.from_quat(tcp[[4, 5, 6, 3]])
        q = rotation.as_quat()[[3, 0, 1, 2]]
        if np.dot(q, tcp[3:7]) < 0:
            q = -q
        closed, opened = self.limits
        opening = np.interp(sample.trigger, (0., 1.), (opened, closed))
        return np.r_[p, q, opening]
