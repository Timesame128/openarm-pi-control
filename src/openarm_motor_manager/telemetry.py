"""Read-only VR telemetry. Count complete fresh groups and successful writes separately."""
from collections import deque
import time

from . import errors


class Rates:
    """Sliding one-second counts, independent of the display's refresh interval."""

    def __init__(self):
        self._times = {f"{group}_{kind}": deque() for group in ("arm", "jaw")
                       for kind in ("feedback", "control")}
        self._last = {}

    def _window(self, name, now):
        window = self._times[name]
        while window and window[0] <= now - 1_000_000_000:
            window.popleft()
        return window

    def sent(self, group):
        now = time.monotonic_ns()
        self._window(group + "_control", now).append(now)

    def received(self, group, receipts):
        previous = self._last.get(group)
        if previous is not None and any(t <= p for t, p in zip(receipts, previous)):
            return
        self._last[group] = receipts
        now = time.monotonic_ns()
        self._window(group + "_feedback", now).append(now)

    def read(self):
        now = time.monotonic_ns()
        return {key: len(self._window(key, now)) for key in self._times}


def fault_status(phase, error, stale, hold_reason):
    """Report the owner's action. A stopped dispatch does not confirm physical disable."""
    if error is not None or phase in ("aborted", "stop_unconfirmed"):
        if isinstance(error, (errors.CANError, errors.ConnectionError)):
            kind = "communication"
        elif isinstance(error, (errors.TorqueLimitError, errors.PositionLimitError, errors.VelocityLimitError)):
            kind = "load"
        elif isinstance(error, (errors.ConfigurationError, errors.MotorCalibrationError)):
            kind = "configuration"
        elif isinstance(error, errors.MotorError):
            kind = "feedback"
        else:
            kind = "control"
        return dict(level="stop", kind=kind, detail=str(error) if error else phase,
                    joints=error.joints if error else ())
    if phase == "active":
        if stale:
            return dict(level="hold", kind="feedback", detail="等待新鲜电机反馈", joints=stale)
        reasons = {"input": "手柄输入中断", "control": "逆解不可用", "feedback": "等待新鲜反馈"}
        if hold_reason in reasons:
            return dict(level="hold", kind=hold_reason, detail=reasons[hold_reason], joints=())
    return dict(level="normal", kind="none", detail="", joints=())


def snapshot(arm):
    """No SDK access. The caller publishes at the existing 10 Hz observation tick."""
    driver = arm.session.arm
    motors = []
    if driver is not None and driver.sample is not None:
        for m in arm.get_all_status().values():
            motors.append(dict(joint=m.joint, position=m.position, velocity=m.velocity,
                               torque=m.torque, error_code=int(m.error_code),
                               receipt_ns=int(m.receipt_ns), fresh=bool(m.fresh)))
    stale = [m["joint"] for m in motors if not m["fresh"]]
    reason = getattr(driver, "hold_reason", "idle")
    until = getattr(driver, "vr_jaw_until", 0)
    if until and time.monotonic_ns() >= until:
        reason = "input"
    state = getattr(driver, "jaw_state", "idle") if arm.phase == "active" else "idle"
    if 8 in stale:
        state = "stale"
    return dict(time_ns=time.time_ns(), phase=arm.phase, motors=motors,
                hz=driver.rates.read() if driver is not None else {},
                jaw=dict(state=state, goal=getattr(driver, "jaw_goal", None),
                         reference=getattr(driver, "jaw_reference", None)),
                fault=fault_status(arm.phase, arm.last_error, stale, reason))
