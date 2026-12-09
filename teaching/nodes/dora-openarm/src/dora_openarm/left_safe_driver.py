"""Explicit native left-only profile, reusing SingleArmDriver checks/encoding.

No fixed-home start/stop path, mode write, automatic restart, or unconditional
disable exists here. Physical commissioning is NOT established by these files.
The shipped profile has hardware_enabled=false and no support plan.
"""
from dataclasses import dataclass
import os
from pathlib import Path
import time
import uuid

import numpy as np
import openarm_can as oa
from openarm_driver.driver import SingleArmDriver

from .left_reply_audit import NativeReplyAudit, SafetyFault, UnsentCommandExpired

CAN1_LOCK = Path("/home/timesame/openarm-pi-control/runtime/state/can1-control.lock")
MOTOR_TYPES = ["DM8009", "DM8009", "DM4340", "DM4340",
               "DM4310", "DM4310", "DM4310", "DM4310"]
# Rated gearbox output torque in OpenArm's motor specifications.
RATED_TORQUE_NM = {"DM8009": 20.0, "DM4340": 9.0, "DM4310": 3.0}
NATIVE_LIMITS = np.array([[-2., 1.3963], [-2., .17453], [-1.5708, 1.5708],
                          [0., 2.4435], [-1.5708, 1.5708], [-.7854, .7854],
                          [-1.5708, 1.5708], [-.4, 1.0472]])
MAX_STEP = .001
MAX_SPEED = .05
MAX_EXCURSION = .05
MAX_TRACKING_ERROR = .02
MAX_MEASURED_SPEED = .10
CONTROL_TO_QUERY_GAP_S = .005
RETURN_TOLERANCE = .002
RETURN_TIMEOUT = 3.0


class Can1Lease:
    """Cooperative single-writer lease at the existing physical can1 lock."""

    def __init__(self):
        self.file = None

    def acquire(self):
        if os.name != "posix":
            raise SafetyFault("Live can1 ownership requires Linux flock")
        import fcntl
        # Do not create an alternative directory/lock if the canonical one is absent.
        if not CAN1_LOCK.parent.is_dir():
            raise SafetyFault(f"Canonical lock directory missing: {CAN1_LOCK.parent}")
        self.file = CAN1_LOCK.open("a+")
        try:
            fcntl.flock(self.file.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError as exc:
            self.file.close()
            self.file = None
            raise SafetyFault("can1 already has a writer") from exc

    def release(self):
        if self.file is not None:
            self.file.close()
            self.file = None


@dataclass(frozen=True)
class SupportPlan:
    """Externally qualified loaded-pose support values, never guessed defaults."""

    seed_kps: tuple
    seed_kds: tuple
    seed_torques: tuple
    hold_kps: tuple
    hold_kds: tuple
    hold_torques: tuple
    torque_limits: tuple
    ramp_steps: int
    calibration_reference: str
    loaded_support_reference: str
    fault_handoff_reference: str
    gripper_feedback_limit_nm: float | None = None
    gripper_contact_torque_nm: float | None = None

    def validate(self, config):
        for name in ("seed_kps", "seed_kds", "seed_torques", "hold_kps",
                     "hold_kds", "hold_torques", "torque_limits"):
            x = np.asarray(getattr(self, name), dtype=float)
            if x.shape != (8,) or not np.all(np.isfinite(x)):
                raise SafetyFault(f"Support plan {name} must contain eight finite values")
        if (type(self.ramp_steps) is not int or not 2 <= self.ramp_steps <= 100
                or not all(isinstance(s, str) and s.strip() for s in
                           (self.calibration_reference, self.loaded_support_reference,
                            self.fault_handoff_reference))):
            raise SafetyFault("Reviewed calibration, loaded support and fault handoff required")
        for name, ceiling in (("kps", config.get_default_kps()),
                              ("kds", config.get_default_kds())):
            for stage in ("seed", "hold"):
                values = np.asarray(getattr(self, stage + "_" + name))
                if np.any(values <= 0) or np.any(values > ceiling):
                    raise SafetyFault("Support gains must not exceed native configured gains")
        caps = np.asarray(self.torque_limits)
        motor_caps = np.array([oa.Motor.get_limit_param(getattr(oa.MotorType, t)).tMax
                               for t in MOTOR_TYPES])
        if np.any(caps < 0) or np.any(caps > motor_caps):
            raise SafetyFault("Support torque limits exceed native motor envelope", code="torque",
                              joints=(np.flatnonzero((caps < 0) | (caps > motor_caps)) + 1).tolist())
        for axis, (requested, motor_type) in enumerate(zip(caps, MOTOR_TYPES), start=1):
            rated = RATED_TORQUE_NM[motor_type]
            if requested > rated:
                raise SafetyFault(f"J{axis} request limit {requested:g} Nm exceeds {motor_type} rating {rated:g} Nm",
                                  code="torque", joint=axis)
        limit = self.gripper_feedback_limit_nm
        if limit is not None and (not isinstance(limit, (int, float)) or isinstance(limit, bool)
                                  or not 0 < limit <= motor_caps[7]):
            raise SafetyFault("Invalid gripper torque feedback limit in support plan", code="invalid_parameter", joint=8)
        contact = self.gripper_contact_torque_nm
        if contact is not None and (not isinstance(contact, (int, float)) or isinstance(contact, bool)
                                    or limit is None or not 0 < contact < limit):
            raise SafetyFault("Gripper contact threshold must be below its feedback limit", code="invalid_parameter", joint=8)
        for torques in (self.seed_torques, self.hold_torques):
            if np.any(np.abs(torques) > caps):
                raise SafetyFault("Support torque exceeds reviewed plan", code="torque",
                                  joints=(np.flatnonzero(np.abs(torques) > caps) + 1).tolist())


class NativeLeftDriver(SingleArmDriver):
    """Narrow lifecycle/freshness overrides on the classmate's native driver."""

    def __init__(self, config, *, hardware_authorized=False, support_plan=None,
                 openarm_factory=None, audit_factory=None, lease=None,
                 offline_test=False, sleep=time.sleep):
        self.phase = "idle"
        self.epoch = ""
        self.command_seq = 0
        self.failure = None
        self.enable_attempted = False
        self.start_attempted = False
        self._expected_enabled = False
        self._sleep = sleep
        self.audit = None
        self.openarm = None
        self.lease = lease or Can1Lease()
        self._leased = False
        self.sample = None
        self.mode_sample = None
        self.start_qpos = None
        self.captured_sample_time_ns = 0
        self._support_torques = np.zeros(8)
        if offline_test:
            if openarm_factory is None or audit_factory is None or lease is None:
                raise SafetyFault("Offline tests require injected SDK, audit and lease")
        elif not hardware_authorized:
            raise SafetyFault("Live native left profile is not authorized; no CAN was opened")
        self._validate_config(config)
        if not isinstance(support_plan, SupportPlan):
            raise SafetyFault("Missing commissioned loaded-pose support/abort plan; no CAN opened")
        support_plan.validate(config)
        self.plan = support_plan
        try:
            self.lease.acquire()
            self._leased = True
            # The passive receiver is established before SDK queries.
            self.audit = (audit_factory or NativeReplyAudit)(oa, MOTOR_TYPES)
            self.audit.expected_modes = self.expected_modes
            if self.expected_modes[7] == 4:
                # Registering the gripper component writes RID10. Query disabled
                # status first using the SDK registration that sends no mode writes.
                probe = (openarm_factory or oa.OpenArm)("can1", True)
                probe.init_arm_motors([getattr(oa.MotorType, m) for m in MOTOR_TYPES],
                                      config.get_send_ids(), config.get_recv_ids())
                probe.set_callback_mode_all(oa.CallbackMode.STATE)
                before = self.audit.collect("state", probe.refresh_all)
                self.audit.check_age(before)
                if tuple(v.error_code for v in before.values) != (0,) * 8:
                    raise SafetyFault("All eight axes must be disabled before J8 mode setup", code="motor_fault",
                                      joints=tuple(i for i, v in enumerate(before.values, 1) if v.error_code != 0))
                del probe
            super().__init__("left_arm", config, can_interface="can1",
                             openarm_factory=openarm_factory, initialize_feedback=False)
            self.last_command = None
            self.last_command_time_s = time.monotonic()
        except BaseException:
            self._release_unenabled()
            raise

    expected_modes = (1,) * 8

    @classmethod
    def _validate_config(cls, config):
        if (config.get_can_interface("left_arm") != "can1"
                or config.get_gripper_posforce() != (cls.expected_modes[7] == 4)
                or config.get_motor_types() != MOTOR_TYPES
                or config.get_send_ids() != list(range(1, 9))
                or config.get_recv_ids() != list(range(0x11, 0x19))):
            raise SafetyFault("Incorrect can1, gripper mode or native motor IDs/types")
        limits = np.asarray(config.get_joint_limits("left_arm"))
        offsets = np.asarray(config.get_joint_offsets("left_arm"))
        if (limits.shape != (8, 2) or not np.all(np.isfinite(limits))
                or np.any(limits[:, 0] < NATIVE_LIMITS[:, 0])
                or np.any(limits[:, 1] > NATIVE_LIMITS[:, 1])
                or np.any(limits[:, 0] >= limits[:, 1])
                or offsets.shape != (8,) or not np.all(np.isfinite(offsets))):
            raise SafetyFault("Invalid or widened native limits / offsets", code="calibration")
        if config.get_start_config()["moves"] or config.get_stop_config()["moves"]:
            raise SafetyFault("Fixed start/stop trajectories must be empty")

    def _check_bus(self):
        self.openarm.recv_all(0)
        if not self.openarm.is_link_running():
            raise SafetyFault("can1 carrier is down", code="connection")
        bus = self.openarm.get_bus_status()
        for name in ("bus_off", "error_passive", "error_warning", "ack_error",
                     "tx_overflow", "rx_overflow", "tx_timeout", "restarted",
                     "write_net_down", "write_no_buffer", "write_other"):
            if getattr(bus, name).count:
                code = {"bus_off": "connection", "write_net_down": "connection",
                        "ack_error": "transmission", "tx_overflow": "transmission",
                        "write_no_buffer": "transmission", "write_other": "transmission",
                        "tx_timeout": "can_timeout"}.get(name, "can")
                raise SafetyFault(f"Native CAN fault: {name}", code=code)

    def _read_modes(self):
        self.openarm.set_callback_mode_all(oa.CallbackMode.PARAM)
        try:
            self.mode_sample = self.audit.collect(
                "mode", lambda: self.openarm.query_param_all(10))
        finally:
            self.openarm.set_callback_mode_all(oa.CallbackMode.STATE)
        if tuple(self.mode_sample.values) != self.expected_modes:
            raise SafetyFault(f"Expected RID10 modes {self.expected_modes}, received {self.mode_sample.values}",
                              code="mode", joints=tuple(i for i, (actual, expected) in
                                  enumerate(zip(self.mode_sample.values, self.expected_modes), 1) if actual != expected))

    def _read_motor_states(self):
        self.sample = self.audit.collect("state", self.openarm.refresh_all)
        expected = 1 if self._expected_enabled else 0
        values = self.sample.values
        codes = [v.error_code for v in values]
        if codes != [expected] * 8:
            raise SafetyFault(
                f"Fresh eight-axis enabled/disabled status mismatch during {self.phase}: "
                f"expected {expected}, received {codes} (J1-J7, gripper)",
                code="disabled" if expected == 1 and all(c in (0, 1) for c in codes) else "motor_fault",
                joints=tuple(i for i, c in enumerate(codes, 1) if c != expected))
        return values

    def set_latest_state(self, timeout_us=300):
        """Ignore SDK cached ages; consume a verified fresh eight-axis batch."""
        values = self._read_motor_states()
        q = np.array([v.position for v in values]) - self.joint_offsets
        v = np.array([v.velocity for v in values])
        tau = np.array([v.torque for v in values])
        limits = self.config.get_joint_limits("left_arm")
        if (not np.all(np.isfinite([q, v, tau]))
                or np.any(q < limits[:, 0]) or np.any(q > limits[:, 1])
                or np.any(np.abs(v) > MAX_MEASURED_SPEED)):
            bad_position = ~np.isfinite(q) | (q < limits[:, 0]) | (q > limits[:, 1])
            bad_velocity = ~np.isfinite(v) | (np.abs(v) > MAX_MEASURED_SPEED)
            code = "position" if bad_position.any() else "velocity" if bad_velocity.any() else "torque"
            raise SafetyFault("Feedback outside native position/velocity envelope", code=code,
                              joints=(np.flatnonzero(bad_position | bad_velocity | ~np.isfinite(tau)) + 1).tolist())
        self.latest_state = {
            "qpos": q, "qvel": v, "qtorque": tau,
            "tmos": np.array([x.t_mos for x in values]),
            "trotor": np.array([x.t_rotor for x in values]),
        }
        self._check_bus()
        self.audit.check_age(self.sample)
        if self.start_qpos is not None and abs(q[7] - self.start_qpos[7]) > RETURN_TOLERANCE:
            raise SafetyFault("Captured gripper opening changed", code="position", joint=8)
        if self.last_command is not None and np.any(
                np.abs(q[:7] - self.last_command[:7]) > MAX_TRACKING_ERROR):
            raise SafetyFault("Measured arm no longer follows the bounded target", code="position",
                              joints=(np.flatnonzero(np.abs(q[:7] - self.last_command[:7]) > MAX_TRACKING_ERROR) + 1).tolist())

    def fetch_state(self, refresh=True):
        """Always gate reads on genuine fresh responses, even for refresh=False."""
        if self.phase in ("aborted", "stop_unconfirmed", "closed"):
            raise SafetyFault("Session is terminal")
        try:
            self.set_latest_state()
            return self.latest_state
        except BaseException as exc:
            self.abort(str(exc))
            raise

    def get_health(self):
        """Publish verified statuses, not stale SDK cache values."""
        return ["ENABLED" if self._expected_enabled else "DISABLED"] * 8, {}

    def _command_torques(self):
        return self._support_torques

    def _support(self, fraction):
        p = self.plan
        self.kps = np.asarray(p.seed_kps) + fraction * (
            np.asarray(p.hold_kps) - p.seed_kps)
        self.kds = np.asarray(p.seed_kds) + fraction * (
            np.asarray(p.hold_kds) - p.seed_kds)
        self._support_torques = np.asarray(p.seed_torques) + fraction * (
            np.asarray(p.hold_torques) - p.seed_torques)

    def _dispatch(self, q):
        self.audit.check_age(self.sample)
        # Original native checker, MITParam encoding, offsets and sender.
        if super().send_position(q) is False:
            raise SafetyFault(self.safety_stop_reason or "Native checker rejected command")

    def start(self):
        """Capture disabled current pose, preload support, then enable once."""
        if self.start_attempted or self.phase != "idle":
            raise SafetyFault("Start is single-use; restart/replay is forbidden")
        self.start_attempted = True
        self.phase = "preflight"
        try:
            self._read_modes()
            self.set_latest_state()
            self.audit.check_age(self.mode_sample)
            self.start_qpos = self.latest_state["qpos"].copy()
            self.captured_sample_time_ns = self.sample.sample_time_ns
            self.last_command = self.start_qpos.copy()
            self.last_command_time_s = time.monotonic()
            self._support(0.0)
            self._dispatch(self.start_qpos)  # disabled current-pose preload
            self.audit.check_age(self.mode_sample)
            if np.max(np.abs(self.latest_state["qpos"] - self.start_qpos)) > RETURN_TOLERANCE:
                raise SafetyFault("Pose changed between capture and enable", code="position",
                                  joints=(np.flatnonzero(np.abs(self.latest_state["qpos"] - self.start_qpos)
                                                         > RETURN_TOLERANCE) + 1).tolist())
            self.enable_attempted = True  # exceptions here have uncertain physical outcome
            self._expected_enabled = True
            self.phase = "enabling"
            self.openarm.enable_all()
            # Use the left-arm control-to-query interval before the audit drains
            # pending replies and issues its own eight-axis state request.
            self._sleep(CONTROL_TO_QUERY_GAP_S)
            self.audit.check_age(self.sample)
            self.set_latest_state()
            self.phase = "ramping"
            for step in range(1, self.plan.ramp_steps + 1):
                self._sleep(.02)
                self.set_latest_state()
                self._support(step / self.plan.ramp_steps)
                self._dispatch(self.start_qpos)
            self.started = True
            self.epoch = uuid.uuid4().hex
            self.phase = "active"
            self.active_deadline = time.monotonic() + 10.0
            self.command_watchdog_at = time.monotonic()
            return True
        except BaseException as exc:
            self.abort(str(exc))
            if not self.enable_attempted:
                self._release_unenabled()
            raise

    def _validate_target(self, position, elapsed):
        q = np.asarray(position, dtype=float)
        if q.shape != (8,) or not np.all(np.isfinite(q)):
            raise SafetyFault("Target must contain eight finite positions", code="invalid_parameter")
        limits = self.config.get_joint_limits("left_arm")
        if np.any(q < limits[:, 0]) or np.any(q > limits[:, 1]):
            raise SafetyFault("Target exceeds native absolute limits", code="position",
                              joints=(np.flatnonzero((q < limits[:, 0]) | (q > limits[:, 1])) + 1).tolist())
        if abs(q[7] - self.start_qpos[7]) > 1e-6:
            raise SafetyFault("Gripper command differs from captured opening", code="position", joint=8)
        if np.any(np.abs(q[:7] - self.start_qpos[:7]) > MAX_EXCURSION):
            raise SafetyFault("Target exceeds 0.05 rad captured-pose envelope", code="position",
                              joints=(np.flatnonzero(np.abs(q[:7] - self.start_qpos[:7]) > MAX_EXCURSION) + 1).tolist())
        max_step = min(MAX_STEP, MAX_SPEED * min(max(elapsed, 0), .04))
        if np.any(np.abs(q[:7] - self.last_command[:7]) > max_step + 1e-8):
            raise SafetyFault("Target exceeds joint increment / speed bound", code="velocity",
                              joints=(np.flatnonzero(np.abs(q[:7] - self.last_command[:7]) > max_step + 1e-8) + 1).tolist())
        return q

    drop_expired_commands = False

    def _check_active_heartbeat(self):
        if time.monotonic() - self.command_watchdog_at > .2:
            raise SafetyFault("Active command heartbeat missing for 200 ms", code="timeout")

    def send_position(self, position, *, start_epoch=None, command_seq=None,
                      command_time_ns=None, sample_time_ns=None):
        """Reject stale sessions/replays and gate native MIT sends on fresh axes."""
        if self.phase in ("returning", "finished"):
            # A producer can have queued a packet before receiving the terminal
            # session notification. Check identity/shape, then drop unchanged.
            q = np.asarray(position, dtype=float)
            if (start_epoch != self.epoch or type(command_seq) is not int
                    or command_seq <= 0 or q.shape != (8,)
                    or not np.all(np.isfinite(q))
                    or type(command_time_ns) is not int or type(sample_time_ns) is not int
                    or sample_time_ns > command_time_ns):
                raise SafetyFault("Malformed or wrong-session queued command")
            return False
        if self.phase != "active":
            raise SafetyFault("New motion only allowed in the active session")
        try:
            if time.monotonic() >= self.active_deadline:
                self.finish_return(self.epoch)
                return False
            if (not isinstance(start_epoch, str) or start_epoch != self.epoch
                    or type(command_seq) is not int or command_seq <= self.command_seq):
                raise SafetyFault("Missing/stale epoch or replayed command sequence")
            now_ns = time.time_ns()
            if type(command_time_ns) is not int or type(sample_time_ns) is not int:
                raise SafetyFault(f"Expected integer command and observation timestamps, got "
                                  f"{type(command_time_ns).__name__} and {type(sample_time_ns).__name__}")
            command_age_ns = now_ns - command_time_ns
            observation_age_ns = now_ns - sample_time_ns
            if (command_age_ns < 0 or (command_age_ns > 100_000_000 and not self.drop_expired_commands)
                    or not 0 <= observation_age_ns <= 200_000_000
                    or sample_time_ns > command_time_ns):
                raise SafetyFault(f"Invalid command/observation timing at seq {command_seq}: "
                                  f"command_age_ns={command_age_ns}, observation_age_ns={observation_age_ns}, "
                                  f"observation_after_command={sample_time_ns > command_time_ns}",
                                  code="timeout" if command_age_ns > 100_000_000 or observation_age_ns > 200_000_000
                                  else "invalid_parameter")
            q = self._validate_target(position, time.monotonic() - self.last_command_time_s)
            self.set_latest_state()
            # Both deadlines still refer to the smoother's original timestamps.
            after_feedback_ns = time.time_ns()
            command_age_ns = after_feedback_ns - command_time_ns
            observation_age_ns = after_feedback_ns - sample_time_ns
            command_invalid = not 0 <= command_age_ns <= 100_000_000
            observation_invalid = not 0 <= observation_age_ns <= 200_000_000
            if after_feedback_ns < now_ns:
                raise SafetyFault("Clock moved backwards while validating command")
            if command_invalid or observation_invalid:
                fault = (UnsentCommandExpired if self.drop_expired_commands and command_age_ns > 100_000_000
                         and not observation_invalid else SafetyFault)
                raise fault(
                    f"Invalid timing after fresh hardware feedback at seq {command_seq}: "
                    f"command_age_ns={command_age_ns}, observation_age_ns={observation_age_ns}, "
                    f"command_invalid={command_invalid}, observation_invalid={observation_invalid}, "
                    f"validation_and_feedback_ns={after_feedback_ns - now_ns}")
            if not self._dispatch_active(q, command_time_ns, sample_time_ns):
                return False
            self.command_seq = command_seq
            self.command_watchdog_at = (self.last_command_dispatch_time_s if self.drop_expired_commands
                                        else time.monotonic())
            return True
        except UnsentCommandExpired as exc:
            # Only collection can report this result. Consume the sequence but
            # never refresh the heartbeat or advance the accepted position.
            try:
                self.audit.check_age(self.sample)
                self._check_active_heartbeat()
                if time.monotonic() >= self.active_deadline:
                    self.finish_return(self.epoch)
                    return False
            except SafetyFault as fault:
                self.abort(str(fault))
                raise
            self.command_seq = command_seq
            print(f"Dropped unsent command {command_seq}: {exc}", flush=True)
            return False
        except BaseException as exc:
            self.abort(str(exc))
            raise

    def _dispatch_active(self, q, command_time_ns, sample_time_ns):
        self._dispatch(q)
        return True

    def finish_return(self, start_epoch):
        """Normal finish returns to captured start; it does not disable motors."""
        if not isinstance(start_epoch, str) or start_epoch != self.epoch or not self.epoch:
            raise SafetyFault("Finish must address the one active session")
        if self.phase in ("returning", "finished"):
            return False  # timeout and Escape can race; never restart return
        if self.phase != "active":
            raise SafetyFault("Finish must address the one active session")
        self.phase = "returning"
        self.return_deadline = time.monotonic() + RETURN_TIMEOUT

    def tick(self):
        """Bounded single return/hold step; caller must schedule frequent ticks."""
        if self.phase not in ("active", "returning", "finished"):
            return
        try:
            if self.phase == "active" and time.monotonic() >= self.active_deadline:
                self.finish_return(self.epoch)
            if self.phase == "active":
                self.fetch_state(refresh=False)
                # Smoother is the sole active MIT dispatch cadence. A timer HOLD
                # here would overwrite native rate-limit time just before a
                # queued smoother update and spuriously reject a valid move.
                self._check_active_heartbeat()
                return
            self.set_latest_state()
            target = self.last_command.copy()
            if self.phase == "returning":
                if time.monotonic() >= self.return_deadline:
                    raise SafetyFault("Captured-pose return deadline exceeded", code="timeout")
                dt = min(max(time.monotonic() - self.last_command_time_s, 0.), .04)
                delta = min(MAX_STEP, MAX_SPEED * dt)
                target[:7] += np.clip(self.start_qpos[:7] - target[:7], -delta, delta)
            target = self._validate_target(target, time.monotonic() - self.last_command_time_s)
            self._dispatch(target)
            if (self.phase == "returning"
                    and np.max(np.abs(self.last_command - self.start_qpos)) <= 1e-8
                    and np.max(np.abs(self.latest_state["qpos"] - self.start_qpos))
                    <= RETURN_TOLERANCE):
                self.phase = "finished"  # holding; lease intentionally retained
        except BaseException as exc:
            self.abort(str(exc))
            raise

    def abort(self, reason="Operator abort"):
        """Latch a fault. No blind return, disable, retry or extra motor packet."""
        self.failure = self.failure or str(reason)
        self.phase = "stop_unconfirmed" if self.enable_attempted else "aborted"
        self.started = False
        self._safety_stop_reason = self.failure
        return self.phase

    def stop(self):
        """Stop means abort, never the legacy fixed stop trajectory."""
        return self.abort("Stop requested; external load-safe handoff required")

    def _release_unenabled(self):
        if self.enable_attempted:
            raise SafetyFault("Cannot release writer while enabled state is possible")
        if self.audit is not None:
            self.audit.close()
            self.audit = None
        self.openarm = None
        if self._leased:
            self.lease.release()
            self._leased = False

    def close(self):
        """Cleanup is bounded and cannot report unknown physical state as safe."""
        if self.enable_attempted:
            self.abort("Cleanup while motor state may be enabled")
            return False  # keep lease while process lives; operator intervention required
        self._release_unenabled()
        return True

    def confirm_external_disabled_handoff(self):
        """Only after external load support: fresh DISABLED proof releases lease."""
        if self.phase not in ("finished", "stop_unconfirmed"):
            raise SafetyFault("No completed/aborted session awaiting handoff")
        self._expected_enabled = False
        try:
            self.set_latest_state()
        except BaseException:
            self._expected_enabled = True
            raise
        self.enable_attempted = False
        self._release_unenabled()
        self.phase = "closed"
