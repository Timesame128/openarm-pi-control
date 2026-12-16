"""Left teleoperation on the existing single-owner native MIT driver."""
import os
import time

import numpy as np
import yaml
import openarm_can as oa
from dora_openarm.left_reply_audit import SafetyFault, UnsentCommandExpired
from dora_openarm.left_safe_driver import (
    CONTROL_TO_QUERY_GAP_S, MAX_MEASURED_SPEED, MAX_STEP, MAX_TRACKING_ERROR, NativeLeftDriver, SupportPlan,
)
from dora_openarm.left_safe_node import NativeLeftSession
import openarm_driver
from openarm_driver.base_safety import CompositeChecker
from openarm_driver.safety import JointDeltaPosChecker, JointPosChecker, JointVelocityChecker
from teleop_limits import JAW_SPEED, config_path, session_limits, target_limits
from gripper_mit import LEFT_REQUEST_LIMIT_NM, check_gripper_feedback, gripper_command

from openarm_description import BIMANUAL_XML as GRAVITY_MODEL
from openarm_motor_manager import LeftArm, Robot
from openarm_motor_manager.telemetry import snapshot


class _ActiveWindowEnded(Exception):
    """Unwind gravity mapping without committing an operator target after timeout."""


class TeleopDriver(NativeLeftDriver):
    drop_expired_commands = True
    drop_expired_observations = False

    def __init__(self, config, *, duration, limits, support_plan, **kwargs):
        if duration is not None and (not np.isfinite(duration) or duration <= 0):
            raise SafetyFault("Invalid teleoperation session duration")
        if not isinstance(support_plan, SupportPlan):
            raise SafetyFault("Missing field support plan")
        support_plan.validate(config)
        if (any(np.any(np.asarray(t) != 0) for t in (support_plan.seed_torques, support_plan.hold_torques))
                or support_plan.torque_limits[7] <= 0
                or not np.array_equal(support_plan.hold_kps[:7], config.get_default_kps()[:7])
                or not np.array_equal(support_plan.hold_kds[:7], config.get_default_kds()[:7])):
            raise SafetyFault("Keyboard gravity requires reviewed zero-FF startup, desktop arm gains and a jaw budget")
        self.duration = duration
        self.limits = limits
        self.physical_target = None
        self._jaw_direction = 0
        self._jaw_goal = None
        self._jaw_kp = None
        self._jaw_gain_time = None
        self.return_qpos = None
        self.motor_target = None
        self._active_timing = None
        # Use the desktop driver's checked command profile on the seven arm joints.
        # J8 belongs to the separate left MIT controller.
        desktop = openarm_driver.Config("openarm_cell_higher_pd_zero_offset")
        stop_move, = desktop.get_stop_config()["moves"]
        self.return_period = 1. / stop_move["hz"]
        self.return_frame_count = int(stop_move["hz"] * stop_move["duration"])
        self._motor_speed = np.r_[desktop.get_joint_velocity_limits()[:7],
                                  config.get_joint_velocity_limits()[7]]
        self._motor_step = np.r_[desktop.get_joint_delta_position_limits()[:7],
                                 config.get_joint_delta_position_limits()[7]]
        self._teaching_checker = CompositeChecker([
            JointPosChecker(config.get_joint_limits("left_arm")),
            JointDeltaPosChecker(self._motor_step),
            JointVelocityChecker(self._motor_speed),
        ])
        self.finish_during_handover = False
        self.gravity_started = False
        self.disable_attempted = False
        from desktop_gravity import DesktopLeftGravity
        self.gravity = DesktopLeftGravity(GRAVITY_MODEL, scale=.65, dispatch=self._send_motor_target)
        self.gripper_motor = oa.Motor(oa.MotorType.DM4310, 8, 24)
        super().__init__(config, support_plan=support_plan, **kwargs)

    def start(self):
        try:
            super().start()
            self.return_qpos = self.start_qpos.copy()
            self.gravity.start(self.start_qpos.copy(), self.kps.copy())
            self.gravity_started = True
            self.phase = "ready"  # Enabled and holding; accept keys only after handover.
            self.last_ready_tick = time.monotonic()
            return True
        except BaseException as exc:
            self.abort(str(exc))
            raise

    def _build_mit_params(self, target):
        if self.motor_target is None or not np.array_equal(target, self.motor_target):
            raise SafetyFault("Native checker changed the gravity-mapped motor target")
        params = super()._build_mit_params(target)
        if self.gripper_posforce:
            self.audit.check_age(self.sample)
            return params  # Arm MIT only; the SDK sends J8 via set_position.
        jaw = self.sample.values[7]
        kp, kd = self.kps[7], self.kds[7]
        if self.phase == "active" and self.physical_target is not None:
            moving = abs(target[7] - self.physical_target[7]) > 1e-7
            if moving or self._jaw_direction:
                # Adapt the empty-jaw trial's travel and settle gains to the
                # torque-limited host PD. Increase stiffness only at 10/s.
                now = time.monotonic()
                dt = 0. if self._jaw_gain_time is None else min(.1, max(0., now-self._jaw_gain_time))
                previous = kp if self._jaw_kp is None else self._jaw_kp
                kp = min(15. if moving else 30., previous + 10.*dt)
                kd = .1
                self._jaw_kp, self._jaw_gain_time = kp, now
        jaw_param, _ = gripper_command(
            oa, self.gripper_motor, target_raw_rad=target[7] + self.joint_offsets[7],
            measured_raw_rad=jaw.position, velocity_rad_s=jaw.velocity, measured_torque_nm=jaw.torque,
            feedback_ns=self.sample.receipt_ns[7], kp=kp, kd=kd,
            torque_limit_nm=min(LEFT_REQUEST_LIMIT_NM, self.plan.torque_limits[7]))
        params[7:] = [jaw_param]
        self.audit.check_age(self.sample)
        if self._active_timing is not None:
            self._check_active_time()
        return params

    def _check_active_time(self):
        if time.monotonic() >= self.active_deadline:
            raise _ActiveWindowEnded
        self._check_active_heartbeat()
        _, command_ns, sample_ns = self._active_timing
        now = time.time_ns()
        command_age_ns = now - command_ns
        observation_age_ns = now - sample_ns
        command_invalid = not 0 <= command_age_ns <= 100_000_000
        observation_invalid = not 0 <= observation_age_ns <= 200_000_000
        if command_invalid or observation_invalid:
            expired_source = (self.drop_expired_observations and observation_age_ns > 200_000_000
                              and command_age_ns >= 0 and sample_ns <= command_ns)
            fault = (UnsentCommandExpired if expired_source or
                     (command_age_ns > 100_000_000 and not observation_invalid) else SafetyFault)
            raise fault(
                f"Invalid timing before packet dispatch: command_age_ns={command_age_ns}, "
                f"observation_age_ns={observation_age_ns}, command_invalid={command_invalid}, "
                f"observation_invalid={observation_invalid}")

    def _dispatch_active(self, physical, command_time_ns, sample_time_ns):
        jaw_interval = abs(physical[7] - self.physical_target[7]) / JAW_SPEED
        self._active_timing = (jaw_interval, command_time_ns, sample_time_ns)
        try:
            self._dispatch(physical)
            return True
        except _ActiveWindowEnded:
            self.finish_return(self.epoch)
            return False
        finally:
            self._active_timing = None

    def _send_motor_target(self, mapped, feedforward):
        mapped = np.asarray(mapped, dtype=float)
        ff = np.asarray(feedforward, dtype=float)
        if (mapped.shape != (8,) or ff.shape != (8,) or not np.isfinite([mapped, ff]).all()
                or ff[7] != 0 or np.any(np.abs(ff) > self.plan.torque_limits)):
            raise SafetyFault("Invalid gravity output or field feedforward limit exceeded")
        if self._active_timing is not None:
            interval = self._active_timing[0]
            # Only the left MIT jaw needs its own timing here. The desktop checker
            # evaluates J1–J7 using the actual elapsed time at dispatch.
            due = float(np.nextafter(self.last_command_time_s + interval, np.inf)) if interval else self.last_command_time_s
            if due >= self.active_deadline:
                raise _ActiveWindowEnded
            delay = due - time.monotonic()
            if delay > 0:
                self._sleep(delay)
            self._check_active_time()
            if time.monotonic() < due:
                raise SafetyFault("Active packet interval has not elapsed")
        previous = self._support_torques, self.motor_target, self._jaw_kp, self._jaw_gain_time
        self._support_torques = ff.copy()
        self.motor_target = mapped.copy()
        try:
            super()._dispatch(mapped)
        except (UnsentCommandExpired, _ActiveWindowEnded):
            self._support_torques, self.motor_target, self._jaw_kp, self._jaw_gain_time = previous
            raise
        self.last_command_time_s = self.last_command_dispatch_time_s
        return True

    def _dispatch(self, physical):
        if self.gravity_started:
            self.gravity.observe(self.latest_state["qpos"], self.sample.receipt_ns, self.latest_state["qvel"])
            if not self.gravity.command(physical):
                raise SafetyFault("Desktop gravity rejected the physical position target")
        else:
            self._send_motor_target(physical, self._support_torques)
        if self.phase == "active" and self.physical_target is not None:
            delta = physical[7] - self.physical_target[7]
            if delta != 0:
                self._jaw_direction = np.sign(delta)
        self.physical_target = np.asarray(physical).copy()

    def set_latest_state(self, timeout_us=300, *, refresh=False):
        if self._expected_enabled and self.phase in ("active", "returning", "finished"):
            sample = None
            if not refresh:
                self.openarm.recv_all(timeout_us)
                sample = self.audit.sdk_state(tuple(self._iter_motors()), self.sample)
            if sample is None:
                # collect() has already decoded eight distinct post-query frames
                # with the SDK and retained their kernel timestamps in self.sample.
                # A second socket may be at a different point in the CAN stream.
                values = self._read_motor_states()
            else:
                self.sample = sample
                values = sample.values
        else:
            values = self._read_motor_states()
        state = self._state_from_motor_values(
            (x.position, x.velocity, x.torque, x.t_mos, x.t_rotor) for x in values
        )
        q, v, tau = state["qpos"], state["qvel"], state["qtorque"]
        limits = self.config.get_joint_limits("left_arm")
        for field in ("qpos", "qvel", "qtorque"):
            invalid = np.flatnonzero(~np.isfinite(state[field]))
            if invalid.size:
                raise SafetyFault(f"J{invalid[0] + 1} non-finite {field} feedback",
                                  code="motor_fault", joints=tuple(invalid + 1))
        outside = np.flatnonzero((q < limits[:, 0]) | (q > limits[:, 1]))
        if outside.size:
            i = outside[0]
            raise SafetyFault(f"J{i + 1} measured position {q[i]:.6f} rad outside "
                              f"[{limits[i, 0]:.6f}, {limits[i, 1]:.6f}]",
                              code="position", joints=tuple(outside + 1))
        # The desktop arm reads qvel as feedback and limits the commanded motion.
        # Apply that same feedback policy during return and returned-pose hold.
        # Startup and the MIT jaw have their own commissioning checks.
        first = 7 if self.phase in ("active", "returning", "finished") else 0
        speed_limits = np.full(8, MAX_MEASURED_SPEED)
        if self.phase == "active" and self.physical_target is not None:
            # Qualified empty-jaw close/open trace 20261026T110231Z_c13871.
            # Only use its directional peaks while tracking a displaced J8 target.
            reference = self.physical_target[7]
            # H can return to the original opening, so use the actual change of
            # dispatched jaw reference as the opening/closing intent.
            direction = self._jaw_direction
            # A moving encoder can cross an intermediate smoothing sample
            # while the requested stroke still has distance left to travel.
            goal = self._jaw_goal
            tracking_target = goal if goal is not None and direction * (goal - reference) > 0 else reference
            jaw_error = tracking_target - q[7]
            if direction * jaw_error > 25. / 65535 and direction * v[7] > 0:
                speed_limits[7] = .374 if direction < 0 else .213
        fast = np.flatnonzero(np.abs(v[first:]) > speed_limits[first:])
        if fast.size:
            i = first + fast[0]
            raise SafetyFault(f"J{i + 1} measured velocity {v[i]:.6f} rad/s exceeds "
                              f"{speed_limits[i]:.6f} rad/s during {self.phase}",
                              code="velocity", joints=tuple(first + fast + 1))
        self.latest_state = state
        self._check_bus()
        self.audit.check_age(self.sample)
        check_gripper_feedback(tau[7], limit_nm=self.plan.gripper_feedback_limit_nm)
        if self.physical_target is not None:
            self._check_tracking(q, self.physical_target)
        if self.start_qpos is None and (np.any(q < self.limits[:, 0]) or np.any(q > self.limits[:, 1])):
            raise SafetyFault("Starting pose outside the configured teleoperation limits")
        if self.phase == "preflight" and self.start_qpos is None:
            self.gravity.initial_pose_check(q, self.plan.hold_kps, self.plan.torque_limits)

    def fetch_state(self, refresh=True):
        # The 50 Hz active timer and 10 Hz publisher share the last verified
        # eight-axis sample within one tick.
        if not refresh and self.phase == "active" and self.sample is not None:
            now_ns = time.time_ns()
            if 0 <= now_ns - self.sample.sample_time_ns < 20_000_000:
                self._check_bus()
                self.audit.check_age(self.sample)
                return self.latest_state
        if refresh and self.phase in ("active", "returning", "finished"):
            try:
                self.set_latest_state(refresh=True)
                return self.latest_state
            except Exception as exc:
                self.abort(str(exc))
                raise
        return super().fetch_state(refresh=refresh)

    def _check_tracking(self, measured, target):
        error = measured[:7] - target[:7]
        axis = int(np.argmax(np.abs(error)))
        if abs(error[axis]) > MAX_TRACKING_ERROR:
            raise SafetyFault(f"J{axis + 1} tracking error {error[axis]:+.6f} rad exceeds "
                              f"{MAX_TRACKING_ERROR:.6f} rad during {self.phase}",
                              code="position", joint=axis + 1)

    def _validate_target(self, position, elapsed):
        q = np.asarray(position, dtype=float)
        if q.shape != (8,) or not np.isfinite(q).all():
            raise SafetyFault("Invalid left teleoperation target")
        # Tolerate float32 wire rounding at an exact bound, then send its exact value.
        outside = (q < self.limits[:, 0] - 1.e-7) | (q > self.limits[:, 1] + 1.e-7)
        if np.any(outside):
            raise SafetyFault("Left teleoperation target outside calibrated limits",
                              code="position", joints=tuple(np.flatnonzero(outside) + 1))
        q = np.clip(q, self.limits[:, 0], self.limits[:, 1])
        # The desktop checker constrains J1–J7 at motor dispatch.
        if abs(q[7] - self.physical_target[7]) > min(MAX_STEP, JAW_SPEED * .04) + 1e-7:
            raise SafetyFault("Left MIT jaw per-packet increment exceeded")
        return q

    def finish_return(self, start_epoch):
        if self.phase == "ready" and start_epoch and start_epoch == self.epoch:
            self.finish_during_handover = True
            return True
        if super().finish_return(start_epoch) is False:
            return False
        end = self.return_qpos.copy()
        end[7] = self.physical_target[7]
        end = self._validate_target(end, 0.)
        # The desktop stop interpolates from the last sent motor position to the
        # endpoint in direct PD. Blend out the existing feedforward on those
        # same frames so the first frame keeps the previous supporting effort.
        begin = np.stack((self.last_command, self.physical_target, self._support_torques))
        finish = np.stack((end, end, np.zeros(8)))
        self._return_frames = enumerate(self._interpolate(
            np.stack((begin, finish)), num_steps=self.return_frame_count), start=1)
        self._next_return_frame = time.monotonic()
        self.return_deadline += self.return_frame_count * self.return_period
        return True

    def tick(self):
        if self.phase == "ready":
            now = time.monotonic()
            if now - self.last_ready_tick > .2:
                raise SafetyFault("Gravity startup heartbeat missing for 200 ms")
            self.last_ready_tick = now
            self.set_latest_state()
            sent = self.gravity.observe(self.latest_state["qpos"], self.sample.receipt_ns, self.latest_state["qvel"])
            if not sent and not self.gravity.ready:
                self._send_motor_target(self.start_qpos, np.zeros(8))
            if self.gravity.ready:
                # Gravity's hard envelope is centered on the settled handover pose.
                # Retain the disabled capture separately for the return.
                self.start_qpos = self.gravity.physical_anchor
                self.captured_sample_time_ns = self.gravity.last_sample_ns
                self.physical_target = self.start_qpos.copy()
                self.limits = session_limits(self.limits, self.start_qpos, margin_deg=.5)
                self.safety_checker = self._teaching_checker
                self.phase = "active"
                self.active_deadline = (np.inf if self.duration is None
                                        else time.monotonic() + self.duration)
                self.command_watchdog_at = time.monotonic()
                if self.finish_during_handover:
                    self.finish_return(self.epoch)
            return
        if self.phase == "active" and time.monotonic() >= self.active_deadline:
            self.finish_return(self.epoch)
        if self.phase not in ("returning", "finished"):
            return super().tick()
        try:
            self.set_latest_state()
            if self.phase == "finished":
                self._send_motor_target(self.last_command, self._support_torques)
                return
            now = time.monotonic()
            if now >= self.return_deadline:
                raise SafetyFault("Left-arm return deadline exceeded before the final command")
            if now < self._next_return_frame:
                return
            frame, (motor, physical, ff) = next(self._return_frames)
            self._validate_target(physical, now - self.last_command_time_s)
            self._send_motor_target(motor, ff)
            self.physical_target = physical.copy()
            self._next_return_frame += self.return_period
            if self._next_return_frame <= now:  # Skip missed timer slots, never burst to catch up.
                self._next_return_frame = now + self.return_period
            if frame == self.return_frame_count:
                self._check_tracking(self.latest_state["qpos"], physical)
                self.phase = "finished"
        except BaseException as exc:
            self.abort(str(exc))
            raise

    def disable_supported(self, epoch, supported):
        if (self.phase != "finished" or not epoch or epoch != self.epoch
                or supported is not True or self.disable_attempted):
            raise SafetyFault("Supported disable requires the returned session and operator support")
        self.set_latest_state()
        self.disable_attempted = True
        self.openarm.disable_all()
        returned_ns = time.time_ns()
        self._expected_enabled = False
        # Use the native control-to-query separation for disable as for enable.
        self._sleep(CONTROL_TO_QUERY_GAP_S)
        self.set_latest_state()
        if min(self.sample.receipt_ns) <= returned_ns:
            raise SafetyFault("Disable requires eight new receipts after the disable call")
        self.enable_attempted = False
        self._release_unenabled()
        self.phase = "disabled"


class CollectionSession(NativeLeftSession):
    def finished_detail(self):
        error = np.rad2deg(self.arm.latest_state["qpos"][:7] - self.arm.return_qpos[:7])
        readings = "  ".join(f"J{i} {x:+.3f}°" for i, x in enumerate(error, start=1))
        return f"回程末帧已发送，正在保持。末帧后实测偏差（实测角减起点角）：{readings}"

    def handle(self, event_id, value=None, metadata=None):
        if event_id == "move_position" and self.arm is not None and self.arm.phase == "active":
            arm = self.arm
            previous_seq = arm.command_seq
            result = super().handle(event_id, value, metadata)
            if arm.phase == "active" and arm.command_seq > previous_seq:
                if result:
                    goal = metadata.get("jaw_goal")
                    arm._jaw_goal = (goal if isinstance(goal, (int, float)) and
                                     arm.limits[7, 0] <= goal <= arm.limits[7, 1] else None)
                ack = {key: metadata[key] for key in ("start_epoch", "command_seq", "command_time_ns",
                                                       "sample_time_ns", "target_seq") if key in metadata}
                ack["accepted"] = result
                payload = {"qpos": arm.physical_target.copy()}
                if not result:
                    ack["feedback_time_ns"] = arm.sample.sample_time_ns
                    payload["measured_qpos"] = arm.latest_state["qpos"].copy()
                self.emit("dispatch_ack", payload, ack)
            return result
        if event_id == "finish_return":
            phase = self.arm.phase if self.arm is not None else "idle"
            print(f"Return received epoch={(metadata or {}).get('start_epoch')} phase={phase}", flush=True)
        if self.arm is not None and self.arm.phase == "disabled":
            return
        if event_id != "command" or value != "disable_supported":
            return super().handle(event_id, value, metadata)
        if self.arm is None or self.arm.phase != "finished":
            return
        metadata = metadata or {}
        if metadata.get("start_epoch") != self.arm.epoch or metadata.get("externally_supported") is not True:
            return
        try:
            self.arm.disable_supported(metadata["start_epoch"], True)
        except Exception as exc:
            self.last_error = self.last_error or exc
            self.arm.abort(str(exc))
        self.session()

    def cleanup(self):
        if self.arm is not None and self.arm.phase == "disabled":
            return True
        return super().cleanup()


class FieldPreflightError(SafetyFault):
    """Field configuration was rejected before hardware construction."""


def read_field_plan(*, dataset=None, prompt=None):
    """Read the current field configuration without acquiring a CAN driver."""
    profile = config_path()
    config = openarm_driver.Config(str(profile))
    config._config["gripper_posforce"] = True
    config.vr_empty_confirmed = False
    settings = config._config["left_safe"]
    plan_data = config._config.get("vr_support_plan")
    missing = []
    if os.environ.get("OPENARM_LEFT_HARDWARE_AUTHORIZED") != "1":
        missing.append("本次硬件运行授权")
    if settings.get("hardware_enabled") is not True:
        missing.append("已启用的左臂现场配置")
    if settings.get("calibration_verified") is not True:
        missing.append("左臂标定核验")
    if not isinstance(plan_data, dict):
        missing.append("左臂承载配置")
    else:
        # Use the exact plan shown to the operator, only for this confirmed empty-gripper task.
        empty = config._config.get("vr_empty_defaults")
        if dataset is None:
            dataset = os.environ.get("OPENARM_VR_DATASET")
        if prompt is None:
            prompt = os.environ.get("OPENARM_VR_PROMPT")
        if (isinstance(empty, dict) and os.environ.get("OPENARM_LEFT_HARDWARE_AUTHORIZED") == "1"
                and os.environ.get("OPENARM_VR_EMPTY_CONFIRMED") == yaml.safe_dump(empty, allow_unicode=True)
                and dataset == empty["dataset"] and prompt == empty["prompt"]
                and plan_data.get("loaded_support_reference") is None
                and plan_data.get("fault_handoff_reference") is None):
            plan_data = dict(plan_data, loaded_support_reference=empty["support"],
                             fault_handoff_reference=empty["handoff"])
            config.vr_empty_confirmed = True
        for key, label in (
                ("calibration_reference", "左臂标定记录"),
                ("loaded_support_reference", "覆盖本次示教行程的左臂承载配置核验记录"),
                ("fault_handoff_reference", "本次带载故障及停用交接核验记录")):
            ref = plan_data.get(key)
            if not isinstance(ref, str) or not ref.strip():
                missing.append(label)
    if missing:
        raise FieldPreflightError("使能前检查未通过，缺少" + "、".join(missing))
    calibration = (profile.parent / plan_data["calibration_reference"]).resolve()
    return config, SupportPlan(**dict(plan_data, calibration_reference=str(calibration)))


def open_field_driver():
    """Open the hardware driver only after an explicit start with a reviewed plan."""
    config, plan = read_field_plan()
    settings = config._config["left_safe"]
    from split_control import SplitTeleopDriver
    driver = SplitTeleopDriver(config, duration=settings["active_duration_s"], limits=target_limits(),
                               hardware_authorized=True, support_plan=plan)
    driver.vr_mode = True
    driver.vr_empty_confirmed = config.vr_empty_confirmed
    return driver


def main():
    import dora
    import json
    import pyarrow as pa
    from dora_openarm.main import build_qpos_output, build_state_output, extract_values
    node = dora.Node()

    def emit(kind, value, metadata):
        if kind == "session":
            print(f"Left session {value['phase']}: {value.get('detail') or ''}", flush=True)
            array = pa.array([value], type=pa.struct([
                ("start_epoch", pa.string()), ("phase", pa.string()),
                ("detail", pa.string()), ("captured_qpos", pa.list_(pa.float64())),
                ("captured_sample_time_ns", pa.int64())]))
        elif kind == "jaw_position":
            array = pa.array([float(value)])
        elif kind in ("dispatch_ack", "action"):
            array = pa.array([value], type=pa.struct([
                ("qpos", pa.list_(pa.float32())), ("measured_qpos", pa.list_(pa.float32()))]))
        elif kind in ("position", "arm_position", "smoother_position"):
            array = build_qpos_output(value["qpos"])
        else:
            array = build_state_output(value, (["ENABLED"] * 8, {}))
        node.send_output(kind, array, metadata)

    from split_control import SplitSession
    robot = Robot(left=LeftArm(SplitSession(open_field_driver, emit)))
    monitor_failed = False
    try:
        for event in node:
            if event["type"] != "INPUT":
                continue
            key = event["id"]
            value = event.get("value")
            if key in ("command", "finish_return"):
                value = value[0].as_py()
            elif key == "jaw_target":
                value = value[0].as_py()
            elif key == "move_position":
                value = extract_values(value, "qpos")
            previous = robot.left.last_error
            robot.left.handle(key, value, event.get("metadata"))
            error = robot.left.last_error
            if error is not None and previous is None:
                print(f"left {type(error).__name__} joints={error.joints}: {error}", flush=True)
            if key == "request_position":
                # Snapshot only cached state after the ordinary observation request.
                try:
                    frame = json.dumps(snapshot(robot.left), ensure_ascii=False, allow_nan=False)
                    node.send_output("telemetry", pa.array([frame]))
                    monitor_failed = False
                except Exception as exc:
                    if not monitor_failed:
                        print(f"VR monitor unavailable: {exc}", flush=True)
                    monitor_failed = True
    finally:
        if not robot.shutdown().ok:
            print("STOP_UNCONFIRMED: no disable/return on exit; physical load-safe "
                  "support or emergency-stop intervention is required.", flush=True)


if __name__ == "__main__":
    import sys
    if sys.argv[1:] != ["--vr"]:
        raise SystemExit("旧遥操已停用。请使用 teaching/vr.sh。")
    main()
