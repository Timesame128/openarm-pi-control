"""Single-owner MIT hand guiding and measured-trajectory replay."""
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import math
from pathlib import Path
import time

import numpy as np
import openarm_can as oa

from dora_openarm.left_reply_audit import Sample, SafetyFault
from dora_openarm.left_safe_driver import CONTROL_TO_QUERY_GAP_S, MAX_STEP, RETURN_TOLERANCE
from dora_openarm_smoother.main import DT, MAX_ACC_DEG_S2, MAX_VEL_DEG_S
from drag_trajectory import DragTrajectory, ReplayPlan
from joint_reference import next_joint_reference
from split_control import ARM, JAW, SplitTeleopDriver
from teleop_limits import JAW_ACCEL, JAW_SPEED


def bounded_torque_param(sdk, motor, torque, budget, *, kp=0., kd=0., position=0.):
    """Budget the feedforward field; optional PD runs inside the motor, never on the host."""
    maximum = float(sdk.Motor.get_limit_param(motor.get_motor_type()).tMax)
    if (not np.isfinite([torque, budget, maximum, kp, kd, position]).all()
            or not 0 < budget <= maximum or not 0 <= kp <= 500 or not 0 <= kd <= 5):
        raise SafetyFault("Invalid hand-guiding torque request")
    quantum = 2 * maximum / 4095
    low = math.ceil((maximum-budget) / quantum)
    high = math.floor((maximum+budget) / quantum)
    code = max(low, min(high, round((np.clip(torque, -budget, budget)+maximum) / quantum)))
    if low > high:
        raise SafetyFault("Torque budget has no representable wire value")
    encoded = maximum if code == 4095 else (code+.25)*quantum-maximum
    param = sdk.MITParam(float(kp), float(kd), float(position), 0., float(encoded))
    packet = sdk.CanPacketEncoder.create_mit_control_command(motor, param)
    data = bytes(packet.data)
    if len(data) != 8:
        raise SafetyFault("Invalid hand-guiding packet length")
    wire_code = ((data[6] & 15) << 8) | data[7]
    kp_code = ((data[3] & 15) << 8) | data[4]
    kd_code = (data[5] << 4) | (data[6] >> 4)
    gains_invalid = (abs(kp_code*500/4095-kp) > 500/4095+1e-9
                     or abs(kd_code*5/4095-kd) > 5/4095+1e-9
                     or (kp == 0 and kp_code != 0) or (kd == 0 and kd_code != 0))
    if (packet.send_can_id != motor.get_send_can_id()
            or gains_invalid
            or wire_code != code or abs(wire_code*quantum-maximum) > budget):
        raise SafetyFault("Hand-guiding wire torque/gains verification failed")
    return param


class DragDriver(SplitTeleopDriver):
    CONTROL_PHASES = ("softening", "drag", "stiffening", "replay", "return_hold", "at_start", "hold")
    TRANSITION_S = 2.
    ENCODER_STEP_RAD = 25. / 65535 + 2 * np.spacing(np.float32(25.))

    def __init__(self, *args, replay_path=None, pause_at_start=False, start_at_beginning=False, **kwargs):
        self.drag_limits = np.asarray(kwargs["limits"], dtype=float).copy()
        self.recording = False
        self.trajectory = None
        self.trajectory_path = Path(replay_path) if replay_path is not None else None
        self.last_sample_written = 0
        self.jaw_contact_torque = None
        self._last_jaw_contact_receipt = 0
        self.replay = None
        self.pause_at_start = pause_at_start
        self.start_at_beginning = start_at_beginning
        self.replay_offset = 0.
        self.return_samples = deque(maxlen=10)
        self.pending_replay = None
        self.replay_note = ""
        super().__init__(*args, **kwargs)

    def _gravity(self, qpos):
        # Direct, unscaled model gravity. The keyboard's 0.65 feedforward is
        # completed by its position spring; hand guiding releases that spring.
        result = self.gravity._gravity_at_pose(qpos, self.gravity._gravity_data)
        if np.shape(result) != (7,) or not np.isfinite(result).all():
            raise SafetyFault("Invalid hand-guiding model gravity")
        return np.asarray(result)

    def _send_motor_target(self, mapped, feedforward):
        if self.phase == "preflight":
            self._gravity(self.latest_state["qpos"])
        return super()._send_motor_target(mapped, feedforward)

    def _check_tracking(self, measured, target):
        if self.phase not in ("softening", "drag"):
            super()._check_tracking(measured, target)

    def _feedback(self):
        arm, jaw = self.group_state(ARM), self.group_state(JAW)
        if arm is None or jaw is None:
            return False
        a, j = arm[0], jaw[0]
        self.sample = Sample(a.values[:7]+j.values[7:], a.receipt_ns[:7]+j.receipt_ns[7:])
        self.audit.check_age(self.sample)
        self.latest_state = self._state_from_motor_values(
            (v.position, v.velocity, v.torque, v.t_mos, v.t_rotor) for v in self.sample.values)
        return True

    def _send_reference(self, reference, kp, kd, gravity):
        reference = np.asarray(reference, dtype=float)
        kp, kd, gravity = (np.asarray(x, dtype=float) for x in (kp, kd, gravity))
        limits = self.config.get_joint_limits("left_arm")
        if (reference.shape != (8,) or any(x.shape != (7,) for x in (kp, kd, gravity))
                or not np.isfinite(reference).all()
                or not all(np.isfinite(x).all() for x in (kp, kd, gravity))
                or np.any(reference < limits[:, 0])
                or np.any(reference > limits[:, 1])
                or np.any(kp < 0) or np.any(kp > self.kps[:7])
                or np.any(kd < 0) or np.any(kd > self.kds[:7])):
            raise SafetyFault("Invalid drag/replay motor reference or gains")
        self.audit.check_age(self.sample)
        self._check_bus()
        # Do not close a velocity/position loop across the 20 ms CAN/Dora cycle.
        # Drag has zero gains. Transitions/replay use the keyboard's motor-side PD.
        torque_limits = np.asarray(self.plan.torque_limits[:7])
        params = [bounded_torque_param(oa, motor, float(tau), float(cap),
                    kp=float(p), kd=float(d), position=float(q+offset) if p else 0.)
                  for motor, tau, cap, p, d, q, offset in zip(
                    self.openarm.get_arm().get_motors(), gravity, torque_limits,
                    kp, kd, reference[:7], self.joint_offsets[:7])]
        self.audit.check_age(self.sample)
        self.last_command_dispatch_timestamp_ns = time.time_ns()
        self.openarm.get_arm().mit_control_all(params)
        self._send_gripper_position(float(reference[7]))
        self._check_bus()
        self.last_command = self.physical_target = np.asarray(reference).copy()
        self._support_torques = np.r_[np.clip(gravity, -torque_limits, torque_limits), 0.]
        self.last_command_dispatch_time_s = self.last_sent_at = time.monotonic()

    def tick(self):
        if self.phase not in self.CONTROL_PHASES:
            super().tick()
            if self.phase == "active":
                self.phase = "softening"
                self.transition_at = self.last_sent_at = time.monotonic()
                self.reference = self.last_command.copy()
                self.initial_ff = self._support_torques[:7].copy()
                self._gravity(self.latest_state["qpos"])
            return
        now = time.monotonic()
        if now-self.last_sent_at > .2:
            raise SafetyFault("Drag/replay control heartbeat missing for 200 ms")
        if now >= self.active_deadline:
            raise SafetyFault("Drag session active duration ended")
        # Dora may deliver ticks close together after a scheduling delay.
        # Leave the existing control/query gap in both directions.
        self.group_feedback.query_at = max(self.group_feedback.query_at,
                                           self.last_sent_at + CONTROL_TO_QUERY_GAP_S)
        if not self._feedback():
            return
        if time.monotonic() < self.group_feedback.last_query_at + CONTROL_TO_QUERY_GAP_S:
            return
        state = self.latest_state
        gravity = self._gravity(state["qpos"])
        kp = self.kps[:7].copy()
        kd = self.kds[:7].copy()
        elapsed = None
        if self.phase == "softening":
            fraction = min(1., (now-self.transition_at)/self.TRANSITION_S)
            kp *= 1.-fraction
            kd *= 1.-fraction
            gravity = (1.-fraction)*self.initial_ff + fraction*gravity
            if fraction == 1.:
                self.phase = "drag"
        elif self.phase == "drag":
            kp.fill(0.)
            kd.fill(0.)
            self._check_jaw_contact(state)
            command = np.r_[state["qpos"][:7], self.jaw_reference]
            target = np.r_[state["qpos"][:7], self.jaw_goal]
            self.reference, speed = next_joint_reference(command, target, state["qpos"],
                np.r_[np.zeros(7), self.jaw_velocity], np.r_[np.ones(7), JAW_SPEED],
                np.r_[np.ones(7), JAW_ACCEL], DT)
            self.jaw_velocity = speed[7]
        elif self.phase == "stiffening":
            fraction = min(1., (now-self.transition_at)/self.TRANSITION_S)
            kp *= fraction
            kd *= fraction
            if fraction == 1.:
                self.phase = "replay"
                self.replay_started = now
        if self.phase == "replay":
            sample = self._replay_sample_for_tick(now)
            if sample is None:
                return
            elapsed, end, self.reference = sample
        self.jaw_reference = float(self.reference[7])
        self._send_reference(self.reference, kp, kd, gravity)
        if self.phase == "drag" and self.pending_replay is not None and self.pending_replay.done():
            self._accept_replay_plan()
        if self.phase == "replay":
            self.replay_times.append(self.last_command_dispatch_timestamp_ns)
            self.replay_feedback_times.append(self.sample.sample_time_ns)
            self.replay_targets.append(self.reference.copy())
            self.replay_measured.append(state["qpos"].copy())
            if elapsed >= end:
                if end < self.replay.duration:
                    self.return_samples.clear()
                    self.phase = "return_hold"
                else:
                    self._save_replay(True)
                    self.phase = "hold"
        elif self.phase == "return_hold":
            stamp = self.sample.sample_time_ns
            if not self.return_samples or stamp > self.return_samples[-1][0]:
                self.return_samples.append((stamp, state["qpos"].copy()))
            if len(self.return_samples) == self.return_samples.maxlen:
                span = np.ptp(np.stack([qpos for _, qpos in self.return_samples]), axis=0)
                if np.all(span <= self.ENCODER_STEP_RAD):
                    self.phase = "at_start"
        if self.recording and self.sample.sample_time_ns > self.last_sample_written:
            stamp = int(self.sample.sample_time_ns)
            self.trajectory.append(stamp, state["qpos"], self.jaw_reference)
            self.last_sample_written = stamp

    def _replay_sample_for_tick(self, now):
        end = self.replay.return_duration if self.pause_at_start and self.replay_offset == 0. else self.replay.duration
        elapsed = min(self.replay_offset + now-self.replay_started, end)
        reference = self.replay.sample(elapsed)
        # A 30 ms threshold tolerates timer jitter between nominal 20 and 40 ms slots.
        if elapsed < end and self.replay.time_scale >= 2. and now-self.last_sent_at < 1.5*DT:
            following = self.replay.sample(min(elapsed + DT, end))
            if np.max(np.abs(np.stack((reference, following)) - self.physical_target)) <= MAX_STEP + 1e-9:
                return None
        return elapsed, end, reference

    def _check_jaw_contact(self, state):
        receipt = self.sample.receipt_ns[7]
        if receipt <= self._last_jaw_contact_receipt:
            return
        self._last_jaw_contact_receipt = receipt
        threshold = self.plan.gripper_contact_torque_nm
        if threshold is None or self.jaw_contact_torque is not None or self._jaw_direction >= 0:
            return

        torque = float(state["qtorque"][7])
        jaw_angle = state["qpos"][7]
        encoder_step = 25. / 65535
        if jaw_angle > max(self.jaw_goal, self.drag_limits[7, 0]) + encoder_step and torque <= -threshold:
            self.jaw_contact_torque = torque
            self.jaw_goal = self.jaw_reference
            self.jaw_velocity = 0.

    def jaw_key(self, close):
        if self.phase != "drag" or self.pending_replay is not None:
            return
        if close and self.jaw_contact_torque is not None:
            return
        if not close:
            self.jaw_contact_torque = None
        old = self.jaw_goal
        self.jaw_goal = float(np.clip(old+(-.05 if close else .05), *self.drag_limits[7]))
        if self.jaw_goal != old:
            self._jaw_direction = np.sign(self.jaw_goal-old)
            self._last_jaw_contact_receipt = self.sample.receipt_ns[7]

    def begin_record(self, directory):
        if self.phase != "drag" or self.recording or self.pending_replay is not None:
            raise ValueError("Begin recording in the ready drag mode")
        self.trajectory = DragTrajectory(self.joint_offsets)
        self.trajectory_path = Path(directory)/"drag_trajectory.npz"
        self.last_sample_written = 0
        self.recording = True

    def finish_record(self, *, complete=True):
        if not self.recording:
            raise ValueError("No drag recording is active")
        self.trajectory.save(self.trajectory_path, complete=complete)
        self.recording = False

    def start_replay(self):
        if self.phase != "drag" or self.recording or self.trajectory_path is None:
            raise ValueError("Save a drag demonstration before replay")
        if self.pending_replay is not None:
            return
        current = np.r_[self.latest_state["qpos"][:7], self.jaw_reference]
        # Loading and retiming a recorded episode must not interrupt the 20 ms dispatch loop.
        worker = ThreadPoolExecutor(max_workers=1)
        self.pending_replay = worker.submit(self._prepare_replay, self.trajectory_path, current)
        worker.shutdown(wait=False)
        self.replay_note = "正在计算逐段重放时间，请保持左臂在当前姿态。"

    def _prepare_replay(self, path, current):
        trajectory = DragTrajectory.load(path, self.joint_offsets)
        vmax = np.r_[np.full(7, np.deg2rad(MAX_VEL_DEG_S)), JAW_SPEED]
        accel = np.r_[np.full(7, np.deg2rad(MAX_ACC_DEG_S2)), JAW_ACCEL]
        return ReplayPlan(trajectory, current, vmax, accel, self.drag_limits,
                          pause_at_start=self.pause_at_start, start_at_beginning=self.start_at_beginning)

    def _accept_replay_plan(self):
        future, self.pending_replay = self.pending_replay, None
        try:
            replay = future.result()
        except (OSError, ValueError) as exc:
            self.replay_note = f"重放准备失败：{exc}"
            return
        if np.any(np.abs(self.reference - replay.positions[0]) > RETURN_TOLERANCE):
            self.replay_note = "计算期间左臂姿态已变化，请保持当前姿态后再按 P。"
            return
        self.replay = replay
        self.replay_offset = 0.
        self.reference = replay.positions[0].copy()
        self.replay_note = ""
        self.transition_at = time.monotonic()
        self.phase = "stiffening"
        self.replay_times, self.replay_targets, self.replay_measured = [], [], []
        self.replay_feedback_times = []
        print(f"Replay return={self.replay.return_duration:.3f}s total={self.replay.duration:.3f}s "
              f"duration_ratio={self.replay.time_scale:.3f}", flush=True)

    def continue_replay(self):
        if self.phase == "at_start":
            self.replay_offset = self.replay.return_duration
            self.replay_started = time.monotonic()
            self.phase = "replay"

    def resume_drag(self):
        if self.phase != "hold":
            return
        self.reference = self.physical_target.copy()
        if self.jaw_contact_torque is not None:
            self.jaw_goal = float(self.reference[7])
        self.initial_ff = self._support_torques[:7].copy()
        self.transition_at = time.monotonic()
        self.phase = "softening"

    def _save_replay(self, complete):
        if not self.replay_times:
            return
        import uuid
        path = self.trajectory_path.with_name(f"replay-{uuid.uuid4().hex[:8]}.npz")
        with path.open("xb") as output:
            np.savez(output, time_ns=self.replay_times, target=self.replay_targets,
                     feedback_time_ns=self.replay_feedback_times,
                     measured=self.replay_measured, complete=np.bool_(complete))
        self.replay_times = []

    def stop_replay(self):
        if self.pending_replay is not None:
            self.pending_replay.cancel()
            self.pending_replay = None
            self.replay_note = ""
        if self.phase not in ("stiffening", "replay", "return_hold", "at_start"):
            return
        self._save_replay(False)
        self.reference = self.physical_target.copy()
        self.phase = "hold"

    def disable_supported(self, epoch, supported):
        if self.recording or self.phase not in ("drag", "at_start", "hold") or supported is not True:
            raise SafetyFault("Finish recording/replay and support the arm before disable")
        self.stop_replay()
        self.phase = "finished"
        return super().disable_supported(epoch, supported)
