"""Left DM4310 jaw control. The wire request and measured torque have separate limits."""

import math
import operator
import time


LEFT_REQUEST_LIMIT_NM = 0.20
LEFT_FEEDBACK_LIMIT_NM = 0.35
MAX_FEEDBACK_AGE_NS = 100_000_000
MIT_LEVELS = 4095


class JawContact:
    """A closing load holds the last reference until an explicit opening request."""

    def __init__(self, threshold):
        self.threshold = threshold
        self.first_stamp = None
        self.latched = False

    def hold(self, goal, reference, measured, torque, stamp):
        if self.threshold is None:
            return False
        # Require an opening command beyond a single encoder bin to release the latch.
        if goal > reference + 25. / 65535:
            self.first_stamp = None
            self.latched = False
        if self.latched:
            return True
        if not (goal < reference and measured >= reference and torque <= -self.threshold):
            self.first_stamp = None
            return False
        # Freeze on the first detection. Never count a repeated SDK sample twice.
        if self.first_stamp is None:
            self.first_stamp = stamp
        elif stamp > self.first_stamp:
            self.latched = True
        return True


class GripperTorqueError(ValueError):
    code = "torque"
    joints = (8,)


def check_gripper_feedback(measured_torque_nm, *, limit_nm=None):
    limit = LEFT_FEEDBACK_LIMIT_NM if limit_nm is None else limit_nm
    if not math.isfinite(measured_torque_nm) or abs(measured_torque_nm) > limit:
        raise GripperTorqueError(f"Left J8 measured torque outside ±{limit:.2f} Nm: {measured_torque_nm:+.4f} Nm")


def _check_age(feedback_ns, now_ns):
    now = time.time_ns() if now_ns is None else operator.index(now_ns)
    age = now - operator.index(feedback_ns)
    if not 0 <= age <= MAX_FEEDBACK_AGE_NS:
        raise ValueError(f"Left J8 feedback age {age} ns outside control window")


def gripper_command(sdk, motor, *, target_raw_rad, measured_raw_rad, velocity_rad_s,
                    measured_torque_nm, feedback_ns, kp, kd, now_ns=None,
                    torque_limit_nm=LEFT_REQUEST_LIMIT_NM):
    """Return (SDK MITParam, decoded wire torque in Nm) from the latest raw feedback.

    The host computes position and damping effort. Both firmware gain codes are
    zero, so displacement after sampling cannot add motor-side PD effort. Actual
    torque is monitored independently through the motor's measured feedback.
    """
    _check_age(feedback_ns, now_ns)
    check_gripper_feedback(measured_torque_nm)
    values = (target_raw_rad, measured_raw_rad, velocity_rad_s, kp, kd, torque_limit_nm)
    if not all(map(math.isfinite, values)) or min(kp, kd) < 0 or torque_limit_nm <= 0:
        raise ValueError("Invalid left J8 controller input or torque budget")
    if motor.get_motor_type() != sdk.MotorType.DM4310 or motor.get_send_can_id() != 8:
        raise ValueError("Left J8 requires DM4310 motor ID 8")
    max_torque = float(sdk.Motor.get_limit_param(motor.get_motor_type()).tMax)
    if not math.isfinite(max_torque) or max_torque <= 0:
        raise ValueError("Invalid SDK DM4310 torque encoding range")
    limit = min(LEFT_REQUEST_LIMIT_NM, torque_limit_nm, max_torque)
    effort = kp * (target_raw_rad - measured_raw_rad) - kd * velocity_rad_s
    if not math.isfinite(effort):
        raise ValueError("Invalid left J8 feedback controller effort")
    effort = max(-limit, min(limit, effort))

    # Choose the nearest *legal wire code* including at saturation and at zero.
    # Symmetric 12-bit MIT torque encoding has no exact zero code.
    quantum = 2 * max_torque / MIT_LEVELS
    low = math.ceil((max_torque - limit) / quantum)
    high = math.floor((max_torque + limit) / quantum)
    if low > high:
        raise ValueError("Left J8 torque budget contains no representable MIT torque")
    code = max(low, min(high, round((effort + max_torque) / quantum)))
    # The native SDK truncates. Use an interior point, then verify its actual packet.
    sdk_torque = max_torque if code == MIT_LEVELS else (code + 0.25) * quantum - max_torque
    param = sdk.MITParam(0.0, 0.0, target_raw_rad, 0.0, sdk_torque)
    packet = sdk.CanPacketEncoder.create_mit_control_command(motor, param)
    data = bytes(packet.data)
    if packet.send_can_id != 8 or len(data) != 8:
        raise ValueError("Invalid left J8 encoded MIT packet")
    kp_code = ((data[3] & 15) << 8) | data[4]
    kd_code = (data[5] << 4) | (data[6] >> 4)
    wire_code = ((data[6] & 15) << 8) | data[7]
    wire_torque = wire_code * quantum - max_torque
    if kp_code or kd_code or wire_code != code or abs(wire_torque) > limit:
        raise ValueError("Left J8 encoded MIT gains or torque outside approved command")
    _check_age(feedback_ns, now_ns)
    return param, wire_torque
