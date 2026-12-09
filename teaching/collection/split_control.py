"""Seven MIT joints and an independent POS_FORCE jaw on the single can1 owner."""
import time

import numpy as np
import openarm_can as oa
from dora_openarm.left_reply_audit import AxisState, Sample, SafetyFault, UnsentCommandExpired, NativeReplyAudit
from openarm_driver.driver import MAX_COMMAND_DT_S
from follower import CollectionSession, TeleopDriver
from gripper_mit import JawContact, LEFT_REQUEST_LIMIT_NM, check_gripper_feedback
from joint_reference import JAW_FULL_RATE_LEAD, JAW_LEAD, vr_empty_full_speed
from teleop_limits import (JAW_ACCEL, JAW_SPEED, VR_ARM_FULL_SPEED_DEG_S,
                           VR_FAST_PERCENT, VR_SLOW_PERCENT)
from openarm_motor_manager.telemetry import Rates

ARM = slice(0, 7)
JAW = slice(7, 8)
JAW_ACTIVE_BASE_SPEED_LIMIT_RAD_S = 0.20
FULL_SPEED = np.deg2rad(VR_ARM_FULL_SPEED_DEG_S)
EMPTY_FULL_SPEED = vr_empty_full_speed(FULL_SPEED, .020)
DQ_FIELDS = tuple(f"vr_dq{i}" for i in range(1, 8))


def reference_velocity(meta, step, *, empty=False):
    """Use only same-direction, finite velocity from the current smoothed reference."""
    percent = meta.get("vr_speed_percent")
    if percent not in (VR_SLOW_PERCENT, VR_FAST_PERCENT):
        return np.zeros(7)
    values = [meta.get(key) for key in DQ_FIELDS]
    if any(type(v) not in (float, int) for v in values):
        return np.zeros(7)
    velocity = np.asarray(values, dtype=float)
    if not np.isfinite(velocity).all():
        return np.zeros(7)
    cap = np.minimum((EMPTY_FULL_SPEED if empty else FULL_SPEED) * (percent / VR_FAST_PERCENT),
                     np.abs(step) / .020)
    return np.where(step * velocity > 0., np.clip(velocity, -cap, cap), 0.)


class GroupFeedback:
    """Keep the kernel receipt for each SDK reading; a query never blocks the other group."""
    def __init__(self, sample):
        self.values = list(sample.values)
        self.stamps = list(sample.receipt_ns)
        self.query_at = 0.

    def poll(self, owner, group):
        audit = owner.audit
        owner._check_bus()  # Includes SDK recv_all(0).
        for _ in range(64):
            frame = audit._receive()
            if frame is None:
                break
            axis, data, stamp = frame
            if stamp > audit.clock_ns():
                raise SafetyFault("Future CAN feedback timestamp")
            if stamp > self.stamps[axis]:
                state = audit._decode(axis, data, "state")
                if state.error_code != 1:
                    raise SafetyFault(f"J{axis+1} disabled during teaching", code="disabled", joint=axis+1)
                self.values[axis], self.stamps[axis] = state, stamp
        component = owner.openarm.get_arm() if group == ARM else owner.openarm.get_gripper()
        motors = component.get_motors()
        cached = [AxisState(m.get_position(), m.get_velocity(), m.get_torque(),
                            m.get_state_tmos(), m.get_state_trotor(), m.get_error_code()) for m in motors]
        sample = Sample(tuple(self.values), tuple(self.stamps))
        now = audit.clock_ns()
        if cached == self.values[group] and all(0 <= now-t <= audit.MAX_AGE_NS for t in self.stamps[group]):
            return sample
        if time.monotonic() >= self.query_at:
            owner.openarm.refresh_all()
            self.query_at = time.monotonic() + .02
        return None


class SplitTeleopDriver(TeleopDriver):
    feedback_age_ns = NativeReplyAudit.MAX_AGE_NS
    expected_modes = (1,) * 7 + (4,)
    drop_expired_observations = True
    vr_mode = False
    vr_empty_confirmed = False
    vr_jaw_until = vr_arm_until = vr_released_seq = 0

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.rates = Rates()
        self.jaw_state = self.hold_reason = "idle"
        self.contact = JawContact(self.plan.gripper_contact_torque_nm)
        self.command_dq = np.zeros(7)
        self.gripper_posforce_limits = np.asarray(self.gripper_posforce_limits, dtype=float).copy()
        request_limit = self.plan.torque_limits[7]
        if self.plan.gripper_feedback_limit_nm is None:
            request_limit = min(request_limit, LEFT_REQUEST_LIMIT_NM)
        self.gripper_posforce_limits[1] = min(self.gripper_posforce_limits[1], request_limit)

    def start(self):
        arm_ids = [m.get_send_can_id() for m in self.openarm.get_arm().get_motors()]
        jaw_ids = [m.get_send_can_id() for m in self.openarm.get_gripper().get_motors()]
        if arm_ids != list(range(1, 8)) or jaw_ids != [8]:
            raise SafetyFault(f"Unexpected SDK motor groups: arm={arm_ids}, jaw={jaw_ids}", code="motor_id")
        # Relative to the SDK's zero-speed code, a 12-bit velocity change can
        # round up by half a bin. Cache the actual motor ranges before enabling.
        self.velocity_half_bin = np.array([
            oa.Motor.get_limit_param(getattr(oa.MotorType, kind)).vMax / 4095.
            for kind in self.config.get_motor_types()[:7]])
        return super().start()

    def tick(self):
        if self.phase != "active":
            super().tick()
            if self.phase == "active":
                self.group_feedback = GroupFeedback(self.sample)
                self.verified_arm = self.verified_jaw = self.sample
                self.jaw_reference = self.jaw_goal = float(self.start_qpos[7])
                self.jaw_seq = 0
                self.jaw_velocity = 0.
                self.jaw_sent_at = time.monotonic()
            return
        if time.monotonic() >= self.active_deadline:
            self.finish_return(self.epoch)
            return
        self._check_active_heartbeat()
        if time.monotonic() - self.jaw_sent_at > .2:
            raise SafetyFault("J8 POS_FORCE dispatch heartbeat missing for 200 ms", code="timeout", joint=8)

    def group_state(self, group):
        sample = self.group_feedback.poll(self, group)
        if sample is None:
            return None
        state = self._state_from_motor_values(
            (v.position, v.velocity, v.torque, v.t_mos, v.t_rotor) for v in sample.values)
        q = state["qpos"][group]
        limits = self.config.get_joint_limits("left_arm")[group]
        if (not all(np.isfinite(state[k][group]).all() for k in ("qpos", "qvel", "qtorque"))
                or np.any(q < limits[:, 0]) or np.any(q > limits[:, 1])):
            details = []
            for field in ("qpos", "qvel", "qtorque"):
                values = state[field][group]
                for i in np.flatnonzero(~np.isfinite(values)):
                    details.append(f"J{group.start+i+1} non-finite {field}={values[i]}")
            for i in np.flatnonzero(np.isfinite(q) & ((q < limits[:, 0]) | (q > limits[:, 1]))):
                lower, upper = limits[i]
                details.append(f"J{group.start+i+1} qpos={float(q[i])} rad outside "
                               f"[{float(lower)}, {float(upper)}] rad")
            bad = (~np.isfinite(q) | ~np.isfinite(state["qvel"][group]) |
                   ~np.isfinite(state["qtorque"][group]) | (q < limits[:, 0]) | (q > limits[:, 1]))
            raise SafetyFault("Invalid group feedback: " + ", ".join(details),
                              code="position" if np.isfinite(q).all() and
                              np.any((q < limits[:, 0]) | (q > limits[:, 1])) else "motor_fault",
                              joints=tuple(group.start + int(i) + 1 for i in np.flatnonzero(bad)))
        if group == ARM:
            self._check_tracking(state["qpos"], self.physical_target)
        else:
            check_gripper_feedback(state["qtorque"][7], limit_nm=self.plan.gripper_feedback_limit_nm)
            v = state["qvel"][7]
            direction = self._jaw_direction
            limit = JAW_ACTIVE_BASE_SPEED_LIMIT_RAD_S
            if direction*v > 0 and direction*(self.jaw_goal-q[0]) > 25./65535:
                limit = .374 if direction < 0 else .213
            if abs(v) > limit:
                raise SafetyFault(f"J8 measured speed {v:.6f} outside {limit:.6f} rad/s",
                                  code="velocity", joint=8)
        if group == ARM:
            self.verified_arm = sample
        else:
            self.verified_jaw = sample
        self.rates.received("arm" if group == ARM else "jaw", sample.receipt_ns[group])
        return sample, state

    def send_position(self, position, *, start_epoch, command_seq, command_time_ns, sample_time_ns,
                      target_seq=0, vr_until_ns=0, vr_metadata=None):
        self.command_feedback = None
        if self.phase != "active":
            return False
        if start_epoch != self.epoch or type(command_seq) is not int or command_seq <= self.command_seq:
            raise SafetyFault("Invalid arm epoch or sequence")
        if (type(command_time_ns) is not int or type(sample_time_ns) is not int
                or sample_time_ns > command_time_ns):
            raise SafetyFault("Invalid arm timestamps")
        self.command_seq = command_seq
        feedback = self.group_state(ARM)
        if feedback is None:
            return False
        self.command_feedback = feedback
        self.sample, self.latest_state = feedback
        target = np.asarray(position, dtype=float).copy()
        if target.shape != (7,):
            raise SafetyFault("Arm control requires seven joint angles")
        if self.vr_mode:
            self.vr_arm_until = 0
            if (type(vr_until_ns) is int and time.monotonic_ns() < vr_until_ns
                    and type(target_seq) is int and target_seq > self.vr_released_seq):
                self.vr_arm_until = vr_until_ns
            else:
                target = self.physical_target[:7].copy()
        target = self._validate_target(np.r_[target, self.jaw_reference], 0.)
        if self.vr_mode and self.vr_arm_until and vr_metadata:
            self.command_dq = reference_velocity(vr_metadata, target[:7] - self.physical_target[:7],
                                                 empty=self.vr_empty_confirmed)
        self._active_timing = (0., command_time_ns, sample_time_ns)
        try:
            if time.monotonic() >= self.active_deadline:
                self.finish_return(self.epoch)
                return False
            self._check_active_time()
            self.gravity.observe(self.latest_state["qpos"], self.sample.receipt_ns,
                                 self.latest_state["qvel"], arm_only=True)
            # The desktop model has a jaw slot; arm mapping uses its handover value.
            model_target = np.r_[target[:7], self.start_qpos[7]]
            if not self.gravity.command(model_target):
                raise SafetyFault("Gravity mapper rejected arm target")
            self.physical_target[:7] = target[:7]
            self.command_watchdog_at = self.last_command_dispatch_time_s
            return True
        except UnsentCommandExpired as exc:
            print(f"Dropped unsent arm reference {command_seq}: {exc}", flush=True)
            return False
        finally:
            self.command_dq.fill(0.)
            self._active_timing = None

    def _send_motor_target(self, mapped, feedforward):
        if self.phase != "active":
            return super()._send_motor_target(mapped, feedforward)
        target = np.r_[mapped[:7], self.last_command[7]]
        ff = np.asarray(feedforward)
        if ff.shape != (8,) or not np.isfinite(ff).all() or np.any(np.abs(ff) > self.plan.torque_limits):
            raise SafetyFault("Invalid arm feedforward", code="torque")
        elapsed = time.monotonic() - self.last_command_time_s
        checked = self.safety_checker.check(target, driver=self, dt_s=min(elapsed, MAX_COMMAND_DT_S))
        if not checked.is_safe:
            raise SafetyFault(checked.message)
        # Bound the extra Kd*dq term by the remaining effort after gravity and PD.
        # A trim correction from the gravity mapper must not reverse the feedforward.
        dq = self.command_dq
        if np.any(dq):
            q = self.latest_state["qpos"][:7]
            v = self.latest_state["qvel"][:7]
            kd = self.kds[:7]
            effort = ff[:7] + self.kps[:7] * (target[:7] - q) - kd * v
            margin = np.asarray(self.plan.torque_limits[:7]) - np.maximum(np.abs(ff[:7]), np.abs(effort))
            cap = np.divide(np.maximum(margin, 0.), kd, out=np.zeros(7), where=kd > 0)
            cap = np.maximum(0., cap - self.velocity_half_bin)
            dq = np.where(dq * (target[:7] - self.last_command[:7]) > 0, np.clip(dq, -cap, cap), 0.)
        params = [oa.MITParam(self.kps[i], self.kds[i], target[i]+self.joint_offsets[i], float(dq[i]), ff[i])
                  for i in range(7)]
        self._check_active_time()
        if time.time_ns()-min(self.sample.receipt_ns[:7]) > self.audit.MAX_AGE_NS:
            raise UnsentCommandExpired("Arm feedback expired before dispatch")
        if self.vr_arm_until and time.monotonic_ns() >= self.vr_arm_until:
            raise UnsentCommandExpired("VR sample expired before arm dispatch")
        self.openarm.get_arm().mit_control_all(params)
        self.rates.sent("arm")
        self.last_command[:7] = target[:7]
        self._support_torques = ff.copy()
        self.last_command_time_s = self.last_command_dispatch_time_s = time.monotonic()
        self.last_command_dispatch_timestamp_ns = time.time_ns()
        return True

    def set_jaw_target(self, target, meta):
        seq = meta.get("command_seq")
        if meta.get("start_epoch") != self.epoch or type(seq) is not int or seq <= self.jaw_seq:
            return
        if self.vr_mode and meta.get("vr_hold") is True:
            self.vr_released_seq = self.jaw_seq = seq
            self.vr_jaw_until = 0
            self.hold_reason = meta.get("vr_hold_reason", "idle")
            self.jaw_goal, self.jaw_velocity = self.jaw_reference, 0.
            return
        stamp = meta.get("command_time_ns")
        if type(stamp) is not int or not 0 <= time.time_ns()-stamp <= 100_000_000:
            return
        if not self.limits[7, 0] <= target <= self.limits[7, 1]:
            raise SafetyFault("Jaw target outside calibrated limits", code="position", joint=8)
        if self.vr_mode:
            until = meta.get("vr_until_ns")
            if type(until) is not int or time.monotonic_ns() >= until:
                return
            self.vr_jaw_until = until
            self.hold_reason = "idle"
        self.jaw_goal, self.jaw_seq = target, seq

    def jaw_tick(self):
        if time.monotonic()-self.jaw_sent_at > .2:
            raise SafetyFault("J8 POS_FORCE dispatch heartbeat missing for 200 ms", code="timeout", joint=8)
        if time.monotonic() >= self.active_deadline:
            self.finish_return(self.epoch)
            return
        feedback = self.group_state(JAW)
        if feedback is None:
            self.jaw_state = "stale"
            return
        sample, state = feedback
        dt = min(.020, time.monotonic()-self.jaw_sent_at)
        if self.vr_mode and time.monotonic_ns() >= self.vr_jaw_until:
            self.jaw_goal, self.jaw_velocity = self.jaw_reference, 0.
        contact = self.contact.hold(self.jaw_goal, self.jaw_reference, state["qpos"][7],
                                    state["qtorque"][7], sample.receipt_ns[7])
        error = 0. if contact else self.jaw_goal-self.jaw_reference
        if contact:
            self.jaw_velocity = 0.
        self.jaw_state = ("contact" if self.contact.latched else "closing" if error < 0
                          else "opening" if error > 0 else "holding")
        direction = np.sign(error)
        headroom = max(0., JAW_LEAD-direction*(self.jaw_reference-state["qpos"][7]))
        rate = np.clip(headroom/(JAW_LEAD-JAW_FULL_RATE_LEAD), .05, 1.)
        travel = min(abs(error), headroom)
        desired = direction*min(JAW_SPEED*rate, np.sqrt(2*JAW_ACCEL*travel))
        speed = self.jaw_velocity + np.clip(desired-self.jaw_velocity, -JAW_ACCEL*dt, JAW_ACCEL*dt)
        delta = direction*min(travel, max(0., direction*speed*dt))
        ref = self.jaw_reference+delta
        self._send_gripper_position(ref)
        self.rates.sent("jaw")
        self.jaw_sent_at = time.monotonic()
        self.jaw_reference = self.last_command[7] = self.physical_target[7] = ref
        self.jaw_velocity = speed if abs(delta) < travel else 0.
        if delta:
            self._jaw_direction = direction
        return state["qpos"][7], sample.receipt_ns[7]


class SplitSession(CollectionSession):
    side = "left"
    interface = "can1"

    def __init__(self, factory, emit):
        def publish(kind, value, meta):
            if kind == "session" and value["phase"] == "active":
                meta = dict(meta, vr_empty_confirmed=getattr(self.arm, "vr_empty_confirmed", False) is True)
            emit(kind, value, meta)
        super().__init__(factory, publish)
        self.last_smoother_sample_ns = 0

    def publish_smoother_feedback(self, feedback=None):
        if self.arm is None or self.arm.phase != "active":
            return
        if feedback is None:
            feedback = self.arm.group_state(ARM)
        if feedback is None:
            return
        sample, state = feedback
        stamp = min(sample.receipt_ns[:7])
        if (stamp > self.last_smoother_sample_ns
                and 0 <= time.time_ns() - stamp <= self.arm.audit.MAX_AGE_NS):
            # Same desktop wire shape; this channel's timestamp covers J1–J7.
            self.emit("smoother_position", state, {"start_epoch": self.arm.epoch,
                                                 "sample_time_ns": stamp})
            self.last_smoother_sample_ns = stamp

    def handle(self, event_id, value=None, metadata=None):
        arm = self.arm
        if arm is None or arm.phase != "active":
            if event_id in ("jaw_tick", "jaw_target", "move_position"):
                return
            result = super().handle(event_id, value, metadata)
            self.publish_smoother_feedback()
            return result
        meta = metadata or {}
        accepted = None
        try:
            if event_id == "jaw_target":
                previous = arm.jaw_seq
                arm.set_jaw_target(value, meta)
                accepted = arm.jaw_seq > previous
            elif event_id == "jaw_tick":
                result = arm.jaw_tick()
                if result is not None:
                    q, stamp = result
                    self.emit("jaw_position", q, {"start_epoch": arm.epoch, "sample_time_ns": stamp,
                                                  "jaw_reference": float(arm.jaw_reference)})
                    if arm.jaw_seq:
                        self.action(arm.jaw_seq)
            elif event_id == "request_position":
                feedback = arm.group_state(ARM)
                if feedback is not None:
                    sample, state = feedback
                    stamp = min(sample.receipt_ns[:7])
                    m = {"start_epoch": arm.epoch, "sample_time_ns": stamp}
                    self.emit("arm_position", state, m)
                    jaw = arm.group_state(JAW)
                    if jaw is not None:
                        jaw_sample, jaw_state = jaw
                        oldest = min(stamp, jaw_sample.receipt_ns[7])
                        if 0 <= time.time_ns()-oldest <= arm.audit.MAX_AGE_NS:
                            observed = np.r_[state["qpos"][:7], jaw_state["qpos"][7]]
                            self.emit("position", {"qpos": observed}, dict(m, observation_timestamp=oldest,
                                                                          sample_time_ns=oldest))
            elif event_id == "move_position":
                result = arm.send_position(value, vr_metadata=meta, **{k: meta.get(k) for k in
                    ("start_epoch", "command_seq", "command_time_ns", "sample_time_ns",
                     "target_seq", "vr_until_ns")})
                # The wire ACK also covers a safe hold after a release. Report motion separately.
                accepted = result and (not arm.vr_mode or arm.vr_arm_until > 0)
                if arm.phase == "active":
                    feedback = arm.command_feedback
                    payload = {"qpos": arm.physical_target[:7].copy()}
                    ack = dict(meta, accepted=result)
                    if feedback is not None:
                        sample, state = feedback
                        stamp = min(sample.receipt_ns[:7])
                        if 0 <= time.time_ns() - stamp <= arm.audit.MAX_AGE_NS:
                            payload["measured_qpos"] = state["qpos"][:7].copy()
                            ack["feedback_time_ns"] = stamp
                        self.publish_smoother_feedback(feedback)
                    self.emit("dispatch_ack", payload, ack)
                    if result and meta.get("target_seq"):
                        self.action(meta["target_seq"])
            else:
                result = super().handle(event_id, value, meta)
                self.publish_smoother_feedback()
                return result
            if event_id != "move_position":
                self.publish_smoother_feedback()
            self.session()
            return accepted
        except Exception as exc:
            self.last_error = self.last_error or exc
            arm.abort(str(exc))
            self.session()

    def action(self, target_seq):
        self.emit("action", {"qpos": self.arm.physical_target.copy()}, {"accepted": True,
                  "start_epoch": self.arm.epoch, "target_seq": target_seq, "command_time_ns": time.time_ns()})
