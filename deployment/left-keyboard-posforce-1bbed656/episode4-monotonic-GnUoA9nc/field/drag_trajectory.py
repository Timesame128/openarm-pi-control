"""Measured single-arm demonstrations and finite reverse/forward replay plans."""
from pathlib import Path

import numpy as np


class DragTrajectory:
    def __init__(self, offsets):
        self.offsets = np.asarray(offsets, dtype=float).copy()
        if self.offsets.shape != (8,) or not np.isfinite(self.offsets).all():
            raise ValueError("Expected eight joint offsets")
        self.times = []
        self.positions = []
        self.jaw_targets = []

    def append(self, stamp, qpos, jaw_target):
        q = np.asarray(qpos, dtype=float)
        if (type(stamp) is not int or stamp <= 0 or q.shape != (8,)
                or not np.isfinite(q).all() or not np.isfinite(jaw_target)):
            raise ValueError("Invalid measured drag sample")
        if self.times and stamp <= self.times[-1]:
            if stamp == self.times[-1] and np.array_equal(q, self.positions[-1]):
                return False
            raise ValueError("Drag sample timestamp regressed or changed in place")
        self.times.append(stamp)
        self.positions.append(q.copy())
        self.jaw_targets.append(float(jaw_target))
        return True

    def save(self, path, *, complete=True):
        if len(self.times) < 2:
            raise ValueError("Record at least two measured samples before saving")
        # Exclusive creation protects earlier demonstrations from another save.
        path = Path(path)
        with path.open("xb") as output:
            try:
                np.savez(output, time_ns=np.asarray(self.times, dtype=np.int64),
                                    qpos=np.asarray(self.positions, dtype=np.float64),
                                    jaw_target=np.asarray(self.jaw_targets, dtype=np.float64),
                                    joint_offsets=self.offsets, complete=np.bool_(complete), version=np.int64(1))
            except BaseException:
                output.close()
                path.unlink()
                raise

    @classmethod
    def load(cls, path, offsets):
        with np.load(path, allow_pickle=False) as data:
            if int(data["version"]) != 1 or not bool(data["complete"]):
                raise ValueError("Expected a completed version-1 drag demonstration")
            if not np.array_equal(data["joint_offsets"], offsets):
                raise ValueError("Demonstration and replay use different joint offsets")
            result = cls(offsets)
            times, qpos, jaw = data["time_ns"], data["qpos"], data["jaw_target"]
            if len(times) < 2 or qpos.shape != (len(times), 8) or jaw.shape != times.shape:
                raise ValueError("Invalid drag trajectory arrays")
            for t, q, g in zip(times, qpos, jaw):
                result.append(int(t), q, float(g))
            return result


class ReplayPlan:
    """Return along the taught joint path, then play it forward once."""
    def __init__(self, trajectory, current, vmax, acceleration, limits, *,
                 pause_at_start=False, start_at_beginning=False):
        q = np.asarray(trajectory.positions).copy()
        q[:, 7] = trajectory.jaw_targets
        current = np.asarray(current, dtype=float)
        vmax, acceleration = np.asarray(vmax), np.asarray(acceleration)
        if (len(q) < 2 or current.shape != (8,) or vmax.shape != (8,) or acceleration.shape != (8,)
                or not np.isfinite([current, vmax, acceleration]).all()
                or np.any(vmax <= 0) or np.any(acceleration <= 0)):
            raise ValueError("Invalid replay inputs")
        if (np.any(q < limits[:, 0]) or np.any(q > limits[:, 1])
                or np.any(current < limits[:, 0]) or np.any(current > limits[:, 1])):
            raise ValueError("Replay position outside calibrated bounds")
        t = (np.asarray(trajectory.times, dtype=np.int64) - trajectory.times[0]) / 1e9
        if start_at_beginning:
            first_waypoint = 1
            self.positions = np.vstack((current, q))
            self.times = np.r_[0., 2. + t]
        else:
            first_waypoint = len(q)
            self.positions = np.vstack((current, q[::-1], q[1:]))
            self.times = np.r_[0., 2. + t[-1] - t[::-1], 2. + t[-1] + t[1:]]
        base_duration = self.times[-1]
        travel = np.diff(self.positions, axis=0)
        # Preserve every waypoint and recorded dwell. Only slow the intervals
        # that need it, instead of applying the worst sample to the whole run.
        dt = np.maximum(np.diff(self.times), np.max(np.abs(travel)/vmax, axis=1))
        for _ in range(200):
            velocity = travel/dt[:, None]
            change = np.diff(np.vstack((np.zeros(8), velocity, np.zeros(8))), axis=0)
            window = np.r_[dt[0], (dt[:-1]+dt[1:])/2., dt[-1]]
            ratio = np.max(np.abs(change)/window[:, None]/acceleration, axis=1)
            # Slow both neighbours of an excessive velocity change. Recheck
            # after each pass because their other neighbours may also change.
            if pause_at_start:
                adjacent = slice(first_waypoint-1, first_waypoint+1)
                turnaround = np.max(np.abs(velocity[adjacent])/dt[adjacent,None]/acceleration, axis=1)
                if max(np.max(ratio), np.max(turnaround)) <= 1.+1e-10:
                    break
            elif np.max(ratio) <= 1.+1e-10:
                break
            scale = np.sqrt(np.maximum(1., ratio))
            interval_scale = np.maximum(scale[:-1], scale[1:])
            if pause_at_start:
                interval_scale[adjacent] = np.maximum(interval_scale[adjacent], np.sqrt(turnaround))
            dt *= interval_scale
        else:
            raise ValueError("Replay timing did not satisfy the existing acceleration bounds")
        dt *= 1.+1e-10
        self.times = np.r_[0., np.cumsum(dt)]
        self.return_duration = float(self.times[first_waypoint])
        self.duration = float(self.times[-1])
        self.time_scale = self.duration/float(base_duration)  # Aggregate duration ratio, not a uniform scale.

    def sample(self, elapsed):
        if not np.isfinite(elapsed) or elapsed < 0:
            raise ValueError("Invalid replay time")
        return np.array([np.interp(elapsed, self.times, self.positions[:, i]) for i in range(8)])
