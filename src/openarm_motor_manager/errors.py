"""Hardware-independent error types shared by OpenArm control clients.

Classification describes a failure. It never retries a command or changes motor state.
"""
from __future__ import annotations

import builtins
import errno
from numbers import Integral


def _joint_numbers(joint, joints):
    numbers = tuple(joints) if joint is None else (joint, *joints)
    for number in numbers:
        if isinstance(number, bool) or not isinstance(number, Integral) or not 1 <= number <= 8:
            raise ValueError("joint must be an integer from 1 to 8 or None")
    return tuple(dict.fromkeys(map(int, numbers)))


class OpenArmError(Exception):
    """A control failure, optionally attributed to one arm and one motor."""

    def __init__(self, message: str, *, side: str | None = None, joint: int | None = None,
                 joints: tuple[int, ...] = ()):
        super().__init__(message)
        self.message = message
        self.side = side
        self.joints = _joint_numbers(joint, joints)
        self.joint = self.joints[0] if self.joints else None
        self.original_type = type(self).__name__
        self.original_message = message


class CANError(OpenArmError):
    """CAN bus or protocol failure."""


class CANInitializationError(CANError):
    """The CAN interface could not be opened or configured."""


class CANTimeoutError(CANError):
    """The bus operation exceeded its deadline."""


class CANTransmissionError(CANError):
    """One or more CAN frames could not be sent."""


class MotorError(OpenArmError):
    """Motor state or feedback failure."""


class MotorNotEnabledError(MotorError):
    """A motor that should be enabled is disabled."""


class MotorFaultError(MotorError):
    """The drive reported a fault."""


class MotorTimeoutError(MotorError):
    """Expected motor feedback did not arrive in time."""


class MotorCalibrationError(MotorError):
    """The motor's calibration is missing or invalid."""


class ConfigurationError(OpenArmError):
    """Controller configuration or startup prerequisites are invalid."""


class InvalidMotorIDError(ConfigurationError):
    """A motor ID is invalid for the selected arm."""


class InvalidModeError(ConfigurationError):
    """The requested or reported drive mode is invalid."""


class InvalidParameterError(ConfigurationError):
    """A parameter has an invalid type or value."""


class ConfigFileError(ConfigurationError):
    """The configuration file is missing or cannot be read."""


class LimitExceededError(OpenArmError):
    """A command or measurement exceeded a configured limit."""


class PositionLimitError(LimitExceededError):
    """A position is outside the allowed range."""


class VelocityLimitError(LimitExceededError):
    """A velocity exceeds its limit."""


class TorqueLimitError(LimitExceededError):
    """A torque exceeds its limit."""


class KpLimitError(LimitExceededError):
    """A proportional gain is outside the allowed range."""


class KdLimitError(LimitExceededError):
    """A derivative gain is outside the allowed range."""


class ConnectionError(OpenArmError):
    """The connection to the controller failed."""


class ConnectionLostError(ConnectionError):
    """An existing connection was lost."""


_FAULT_TYPES = {
    "can": CANError,
    "can_initialization": CANInitializationError,
    "can_timeout": CANTimeoutError,
    "transmission": CANTransmissionError,
    "disabled": MotorNotEnabledError,
    "motor_fault": MotorFaultError,
    "timeout": MotorTimeoutError,
    "calibration": MotorCalibrationError,
    "motor_id": InvalidMotorIDError,
    "mode": InvalidModeError,
    "invalid_parameter": InvalidParameterError,
    "position": PositionLimitError,
    "velocity": VelocityLimitError,
    "torque": TorqueLimitError,
    "kp": KpLimitError,
    "kd": KdLimitError,
    "connection": ConnectionLostError,
}


def _error_type(exc: Exception) -> type[OpenArmError]:
    code = getattr(exc, "code", None)
    if isinstance(code, str) and code in _FAULT_TYPES:
        return _FAULT_TYPES[code]
    # These exceptions live in optional Dora and policy modules. Importing those
    # modules here would also load native drivers in offline clients.
    if type(exc).__name__ == "FieldPreflightError":
        return ConfigurationError
    if type(exc).__name__ == "PartialFakeSend":
        return CANTransmissionError
    if isinstance(exc, FileNotFoundError):
        return ConfigFileError
    if isinstance(exc, TimeoutError):
        return CANTimeoutError
    if isinstance(exc, builtins.ConnectionError):
        return ConnectionLostError
    if isinstance(exc, OSError):
        if exc.errno in (errno.ENODEV, errno.ENXIO, errno.EAFNOSUPPORT, errno.EPROTONOSUPPORT):
            return CANInitializationError
        if exc.errno in (errno.ENETDOWN, errno.ENETRESET, errno.ENETUNREACH, errno.ENOTCONN):
            return ConnectionLostError
        if exc.errno in (errno.ENOBUFS, errno.EMSGSIZE):
            return CANTransmissionError
        return CANError
    if type(exc) in (TypeError, ValueError):
        return InvalidParameterError
    return OpenArmError


def classify_error(exc: Exception, *, side: str | None = None, joint: int | None = None,
                   joints: tuple[int, ...] = ()) -> OpenArmError:
    """Preserve explicit categories and attach missing context at the API boundary."""
    context = _joint_numbers(joint, joints)
    if isinstance(exc, OpenArmError):
        if exc.side is None:
            exc.side = side
        if not exc.joints and context:
            exc.joints = context
            exc.joint = context[0]
        return exc

    cause = exc.__cause__
    source = exc
    if isinstance(cause, OpenArmError):
        kind = type(cause)
        source = cause
        if cause.side is not None:
            side = cause.side
    else:
        kind = _error_type(exc)
        if kind is OpenArmError and isinstance(cause, Exception):
            source = cause
            kind = _error_type(cause)
    axes = getattr(source, "joints", ()) or getattr(exc, "joints", ()) or context
    result = kind(str(exc), side=side, joints=axes)
    result.original_type = type(exc).__name__
    result.__cause__ = exc
    return result
