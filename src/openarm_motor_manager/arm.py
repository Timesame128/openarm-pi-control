"""Commands and checked state for a single existing control session."""
from dataclasses import dataclass
from pathlib import Path
import time

import yaml

from . import errors
from .utils.teleop_limits import config_path, left_target_limits


@dataclass(frozen=True)
class MotorStatus:
    side: str
    joint: int
    position: float
    velocity: float
    torque: float
    t_mos: int
    t_rotor: int
    error_code: int
    receipt_ns: int
    age_ns: int
    fresh: bool
    phase: str
    failure: str | None


class Arm:
    """Bind a configured arm to its session. With no session only configuration is available."""

    def __init__(self, side, session=None, *, config=None):
        if side not in ("left", "right"):
            raise errors.InvalidParameterError(f"Invalid arm side: {side}")
        self.side = side
        self.path = Path(config) if config is not None else config_path(side)
        self.session = session
        self.last_error = None
        try:
            data = yaml.safe_load(self.path.read_text(encoding="utf-8"))
            self.interface = data["can_interface"][side + "_arm"]
            settings = data[side + "_safe"]
            if not isinstance(self.interface, str) or not self.interface or not isinstance(settings, dict):
                raise ValueError("Invalid CAN interface or arm settings")
        except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as exc:
            raise errors.ConfigFileError(f"{self.path}: {exc}", side=side) from exc
        self._data = data
        self.calibrated = settings.get("calibration_verified") is True
        if side == "right" and self.calibrated:
            reference = settings.get("calibration_reference")
            self.calibrated = (isinstance(reference, str) and bool(reference.strip()) and
                               (self.path.parent / reference).is_file())
        self.hardware_enabled = settings.get("hardware_enabled") is True
        if session is not None and (session.side != side or session.interface != self.interface):
            raise errors.ConfigurationError("Session side or CAN interface mismatch", side=side)
        if session is not None and side == "right":
            self._require_session()

    @property
    def phase(self):
        if self.session is not None and self.session.arm is not None:
            return self.session.arm.phase
        return "aborted" if self.last_error else "idle"

    def _require_session(self):
        if not self.calibrated:
            raise errors.MotorCalibrationError("Independent calibration required", side=self.side)
        if not self.hardware_enabled:
            raise errors.ConfigurationError("Arm disabled in site configuration", side=self.side)
        if self.session is None:
            raise errors.ConnectionLostError("No control session bound", side=self.side)

    def _check_joint(self, joint):
        if type(joint) is not int or not 1 <= joint <= 8:
            raise errors.InvalidMotorIDError(f"Expected joint 1..8, got {joint!r}", side=self.side)

    def get_motor_config(self, joint):
        self._check_joint(joint)
        try:
            motors = self._data["motor_config"]
            return {"type": motors["types"][joint-1], "send_id": motors["send_ids"][joint-1],
                    "recv_id": motors["recv_ids"][joint-1]}
        except (IndexError, KeyError, TypeError) as exc:
            raise errors.ConfigFileError("Missing motor configuration", side=self.side, joint=joint) from exc

    def get_motor_limits(self, joint):
        self._check_joint(joint)
        try:
            limits = (left_target_limits(self._data) if self.side == "left"
                      else self._data["joint_limits"]["right_arm"])
            return tuple(float(x) for x in limits[joint-1])
        except (ValueError, TypeError, IndexError, KeyError) as exc:
            raise errors.ConfigFileError("Missing or invalid limits", side=self.side, joint=joint) from exc

    def get_all_status(self):
        """Read the owner's last checked samples. Never poll the SDK or renew a timestamp."""
        if self.session is None or self.session.arm is None:
            raise errors.ConnectionLostError("No motor feedback available", side=self.side)
        driver = self.session.arm
        groups = ((driver.verified_arm, driver.verified_jaw)
                  if driver.phase == "active" and hasattr(driver, "verified_arm") else None)
        now = time.time_ns()
        result = {}
        for index in range(8):
            sample = groups[1 if index == 7 else 0] if groups is not None else driver.sample
            if sample is None:
                raise errors.MotorTimeoutError("No verified feedback", side=self.side, joint=index+1)
            reading, stamp = sample.values[index], sample.receipt_ns[index]
            age = now - stamp
            fresh = (not driver.failure and 0 <= age <= driver.feedback_age_ns)
            result[index+1] = MotorStatus(
                self.side, index+1, float(reading.position - driver.joint_offsets[index]),
                float(reading.velocity), float(reading.torque), reading.t_mos, reading.t_rotor,
                reading.error_code, stamp, age, fresh, driver.phase, driver.failure)
        return result

    def get_status(self, joint):
        self._check_joint(joint)
        return self.get_all_status()[joint]

    def show_motor_status(self):
        print("side joint  rad      rad/s     Nm     MOS/rotor °C  code  age(ms)  phase")
        for m in self.get_all_status().values():
            print(f"{m.side:5} J{m.joint} {m.position:8.4f} {m.velocity:8.4f} {m.torque:7.3f} "
                  f"{m.t_mos:5}/{m.t_rotor:<5} {m.error_code:5} {m.age_ns / 1e6:8.2f}  "
                  f"{m.phase}{'' if m.fresh else ' STALE'}")

    def handle(self, event, value=None, metadata=None):
        """Route one Dora event, preserving the session's abort latch and original acknowledgments."""
        if self.session is None:
            raise errors.ConnectionLostError("No control session bound", side=self.side)
        result = self.session.handle(event, value, metadata)
        if self.session.last_error is not None and self.last_error is None:
            self.last_error = errors.classify_error(self.session.last_error, side=self.side)
        return result

    def _command(self, event, value, metadata=None):
        self._require_session()
        if self.last_error:
            raise self.last_error
        result = self.handle(event, value, metadata)
        if self.last_error:
            raise self.last_error
        if self.phase in ("aborted", "stop_unconfirmed"):
            raise errors.MotorFaultError(self.session.arm.failure or self.phase, side=self.side)
        return result

    def enable_all(self):
        self._command("command", "start")
        if self.phase not in ("ready", "active"):
            raise errors.MotorNotEnabledError(self.phase, side=self.side)
        return self.phase

    def move_joints_mit(self, positions, **metadata):
        """Submit the seven-arm reference with its original epoch, sequence and timestamps."""
        if self.phase != "active":
            raise errors.MotorNotEnabledError(self.phase, side=self.side)
        return self._command("move_position", positions, metadata) is True

    def set_gripper(self, opening, **metadata):
        if self.phase != "active":
            raise errors.MotorNotEnabledError(self.phase, side=self.side, joint=8)
        return self._command("jaw_target", opening, metadata) is True

    def finish_return(self, *, start_epoch):
        if self.phase not in ("ready", "active") or not start_epoch or start_epoch != self.session.arm.epoch:
            raise errors.InvalidParameterError("Return requires the current session epoch", side=self.side)
        self._command("finish_return", True, {"start_epoch": start_epoch})
        return self.phase

    def disable_all(self, *, start_epoch, externally_supported):
        self._command("command", "disable_supported",
                      {"start_epoch": start_epoch, "externally_supported": externally_supported})
        if self.phase != "disabled":
            raise errors.MotorFaultError("Supported disable not confirmed", side=self.side)
        return self.phase

    def close(self):
        if self.session is not None and not self.session.cleanup():
            raise errors.MotorFaultError("STOP_UNCONFIRMED", side=self.side)
        return True


class LeftArm(Arm):
    def __init__(self, session=None, *, config=None):
        super().__init__("left", session, config=config)


class RightArm(Arm):
    def __init__(self, session=None, *, config=None):
        super().__init__("right", session, config=config)
