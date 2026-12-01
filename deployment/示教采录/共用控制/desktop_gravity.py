"""Use the desktop gravity bridge with feedback and dispatch owned by the left follower."""
import time

import mujoco
import numpy as np

from dora_openarm.gravity_driver import GravityHandover
from dora_openarm.left_reply_audit import NativeReplyAudit, SafetyFault, UnsentCommandExpired


def _eight(values, name):
    q = np.asarray(values, dtype=float)
    if q.shape != (8,) or not np.isfinite(q).all():
        raise SafetyFault(f"Invalid eight-axis {name}")
    return q.copy()


class DesktopLeftGravity(GravityHandover):
    num_mit_motors = 8
    gripper_posforce = False
    RETURN_TICK_S = .020  # Collection dataflow timer.
    HANDOVER_MAX_EST_VEL_DEG_S = None  # Left keyboard collection records the estimate for diagnostics.
    STARTUP_SETTLE_SOURCE = "16-bit MIT position intervals"
    # All seven configured MIT encoders map [0, 65535] to [-12.5, 12.5] rad.
    # Include a float32 ULP of the full span for rounding in the SDK decoder.
    POSITION_HALF_BIN_RAD = 12.5 / 65535 + float(np.spacing(np.float32(25.0)))

    def __init__(self, model_path, *, scale, dispatch):
        self._initialize_gravity("left_arm", model_path, scale, False)
        self._dispatch = dispatch
        self._sent = 0
        self._failure = None
        self.last_sample_ns = None
        self._receipt_ns = None
        self._previous_receipt_ns = None
        self.latest_state = None
        self.last_command = None
        self.last_physical_target = None
        self._return_overlay_limits = None
        self._settle_reachable = None

    def _startup_speed_deg_s(self, qpos, dt_s):
        """Minimum speed needed to reach this reading from the prior feasible interval."""
        half = self.POSITION_HALF_BIN_RAD
        lower, upper = qpos[:7] - half, qpos[:7] + half
        if dt_s > NativeReplyAudit.MAX_AGE_NS / 1e9:
            self._settle_reachable = (lower, upper)
            return float("inf")  # An unobserved gap cannot count towards the hold.

        if self._settle_reachable is None:
            prev = self._startup_settle_prev_qpos[:7]
            self._settle_reachable = (prev - half, prev + half)
        old_lower, old_upper = self._settle_reachable
        distance = max(0.0, float(np.max(lower - old_upper)), float(np.max(old_lower - upper)))
        speed = float(np.rad2deg(distance / dt_s))
        if speed > self.STARTUP_SETTLE_VEL_DEG_S:
            self._settle_reachable = (lower, upper)
        else:
            # Keep only positions reachable through every sample in this hold.
            step = np.deg2rad(self.STARTUP_SETTLE_VEL_DEG_S) * dt_s
            self._settle_reachable = (np.maximum(lower, old_lower - step),
                                      np.minimum(upper, old_upper + step))
        return speed

    def _handover_velocity_deg_s(self, previous_qpos, actual_qpos, dt_s):
        # Each axis has its own two kernel RX timestamps; the earliest reply in
        # a batch may come from a different motor on the following tick.
        dt_ns = self._receipt_ns[:7] - self._previous_receipt_ns[:7]
        axis = int(np.argmax(dt_ns))
        if dt_ns[axis] > NativeReplyAudit.MAX_AGE_NS:
            self._abort_real_handover(f"Gravity handover J{axis + 1} receipt interval too long: "
                                      f"dt_ns={dt_ns[axis]}")
            return None
        return np.rad2deg((actual_qpos[:7] - previous_qpos[:7]) / (dt_ns * 1e-9))

    def initial_pose_check(self, qpos, kps, torque_limits):
        """Evaluate the captured posture before enable without advancing live model state."""
        q = _eight(qpos, "preflight position")
        gains = _eight(kps, "preflight Kp")
        limits = _eight(torque_limits, "field torque limits")
        if self.gravity_scale > self.HANDOVER_VALIDATION_MAX_SCALE:
            raise SafetyFault("Desktop gravity scale exceeds the handover validation limit")
        if np.any(gains[:7] <= 0) or np.any(limits < 0):
            raise SafetyFault("Invalid field Kp or torque limits")
        gravity = self._gravity_at_pose(q, mujoco.MjData(self._gravity_model))
        ff = self._scaled_gravity(gravity)
        try:
            self._handover_target(q, gains, ff)
        except ValueError as exc:
            raise SafetyFault(str(exc)) from exc
        ff = np.r_[ff, 0.0]
        exceeded = np.flatnonzero(np.abs(ff) > limits)
        if exceeded.size:
            axis = exceeded[0]
            raise SafetyFault(f"J{axis + 1} gravity {ff[axis]:+.3f} Nm exceeds "
                              f"field feedforward limit {limits[axis]:.3f} Nm")
        return ff

    def start(self, captured_qpos, kps):
        if self.last_command is not None:
            raise SafetyFault("Desktop gravity already started for this session")
        captured = _eight(captured_qpos, "captured position")
        self.kps = _eight(kps, "Kp")
        if np.any(self.kps[:7] <= 0):
            raise SafetyFault("Desktop gravity requires positive Kp on J1–J7")
        self.last_command = captured.copy()  # Already dispatched by the native startup.
        self.last_physical_target = captured
        self._arm_startup_settle()

    @property
    def ready(self):
        return self._handover_complete and self._failure is None

    @property
    def physical_anchor(self):
        """Physical origin used for the desktop delta-to-motor mapping."""
        if not self.ready:
            raise SafetyFault("Desktop gravity handover is incomplete")
        anchor = getattr(self, "_post_motion_ref_actual", None)
        return (self.latest_state["qpos"] if anchor is None else anchor).copy()

    def _check_sample_age(self, stamp):
        age_ns = time.time_ns() - stamp
        if not 0 <= age_ns <= NativeReplyAudit.MAX_AGE_NS:
            raise SafetyFault("Desktop gravity requires current eight-axis feedback")
        return age_ns

    def observe(self, qpos, receipt_ns, qvel, *, arm_only=False):
        """Advance handover exactly once per feedback sample. Return whether it sent."""
        if self.last_command is None or self._failure is not None:
            raise SafetyFault(self._failure or "Desktop gravity has not started")
        q = _eight(qpos, "feedback")
        velocity = _eight(qvel, "velocity feedback")
        stamps = np.asarray(receipt_ns)
        if stamps.shape != (8,) or not np.issubdtype(stamps.dtype, np.signedinteger):
            raise SafetyFault("Gravity requires eight integer kernel receipt timestamps")
        count = 7 if arm_only else 8
        if arm_only and not self.ready:
            raise SafetyFault("Seven-axis observation requires completed gravity handover")
        current = stamps[:count]
        now_ns = time.time_ns()
        stamp = int(current.min())
        age_ns = now_ns - stamp
        if int(current.max()) > now_ns or age_ns > NativeReplyAudit.MAX_AGE_NS:
            raise SafetyFault("Desktop gravity feedback expired")
        if self._receipt_ns is not None:
            previous = self._receipt_ns[:count]
            unchanged = current == previous
            if (np.any(current < previous)
                    or not np.array_equal(q[:count][unchanged], self.latest_state["qpos"][:count][unchanged])
                    or not np.array_equal(velocity[:count][unchanged], self.latest_state["qvel"][:count][unchanged])):
                raise SafetyFault("Desktop gravity axis receipt regressed or changed in place")
            if unchanged.all():
                return False
            if unchanged.any() and not self.ready:
                raise SafetyFault("Incomplete gravity handover sample")
        self._previous_receipt_ns = self._receipt_ns
        self._receipt_ns = stamps.astype(np.int64, copy=True)
        self.last_sample_ns = stamp
        self.latest_state = {"qpos": q, "qvel": velocity}
        sent = self._sent
        self._observe_gravity(q, refresh=True, source_monotonic_s=time.monotonic() - age_ns / 1e9,
                              send_hold=False)
        if not (self.ready or self._startup_settle_active or self._handover_active):
            self._failure = self._failure or "Desktop gravity startup settle timed out"
            raise SafetyFault(self._failure)
        return self._sent != sent

    def command(self, physical_target):
        """Commit an operator/return/hold target only after the native owner accepts it."""
        overlay_limits = self._return_overlay_limits
        self._return_overlay_limits = None
        if not self.ready:
            return False
        self._check_sample_age(self.last_sample_ns)
        q = _eight(physical_target, "physical target")
        # The desktop mapper replaces its trim and feedforward attributes
        # while building a packet. Discard those tentative updates on expiry.
        # The model's shared MjData is scratch space recomputed from feedback.
        before_mapping = self.__dict__.copy()
        try:
            accepted = self._send_post_handover_position(q, overlay_step_limits=overlay_limits)
        except UnsentCommandExpired:
            self.__dict__.clear()
            self.__dict__.update(before_mapping)
            raise
        if not accepted:
            return False
        self.last_physical_target = q
        return True

    @classmethod
    def _return_budgets(cls, native_step, elapsed_s):
        if not np.isfinite([native_step, elapsed_s]).all() or min(native_step, elapsed_s) < 0:
            raise SafetyFault("Invalid native return step or elapsed time")
        dt = min(elapsed_s, cls.RETURN_TICK_S)
        dynamic = np.deg2rad(cls.POSITION_CORRECTION_SLEW_DEG_S * dt)
        # Release and adaptation are mutually exclusive in the desktop J4 bridge.
        trim = np.deg2rad(max(cls.J4_TRIM_RELEASE_DEG_S * dt,
                              cls.J4_TRIM_STEP_DEG * dt / cls.RETURN_TICK_S))
        # If the native per-packet budget is smaller, even a stationary physical
        # target must still fit. The solver applies the same two caps at dispatch.
        dynamic = min(dynamic, native_step)
        trim = min(trim, native_step - dynamic)
        physical = np.full(7, native_step - dynamic)
        physical[3] -= trim
        return physical, (dynamic, trim)

    def return_step_budget(self, native_step, elapsed_s):
        """Divide the next native packet between physical travel and gravity correction."""
        physical, self._return_overlay_limits = self._return_budgets(native_step, elapsed_s)
        # The desktop map adds physical and gravity deltas to absolute joint
        # angles. Reserve their floating-point addition error at the native limit.
        magnitude = np.maximum(1., np.abs(self.last_command[:7]) + np.abs(self.last_physical_target[:7]))
        return np.maximum(0., physical - 8 * np.spacing(magnitude))

    @classmethod
    def nominal_return_speed(cls, native_step, period_s):
        """Nominal physical radians/second per joint for the existing return deadline."""
        if period_s <= 0:
            raise SafetyFault("Return timer period must be positive")
        physical, _ = cls._return_budgets(native_step, period_s)
        return physical / period_s

    def _dispatch_real_handover(self, target_pos, torque_ff):
        mapped = _eight(target_pos, "mapped target")
        arm_ff = np.asarray(torque_ff, dtype=float)
        if arm_ff.shape != (7,) or not np.isfinite(arm_ff).all():
            raise SafetyFault("Invalid desktop arm gravity feedforward")
        accepted = self._dispatch(mapped.copy(), np.r_[arm_ff, 0.0])
        if accepted is not None and not accepted:
            return False
        self.last_command = mapped
        self._sent += 1
        return True

    def _abort_real_handover(self, reason):
        self._failure = str(reason)
        super()._abort_real_handover(reason)
