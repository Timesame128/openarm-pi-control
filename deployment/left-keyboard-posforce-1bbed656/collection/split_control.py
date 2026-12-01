"""Independent seven-joint and MIT jaw teaching loops on the single can1 owner."""
import time

import numpy as np
import openarm_can as oa
from dora_openarm.left_reply_audit import AxisState, Sample, SafetyFault, UnsentCommandExpired
from openarm_driver.driver import MAX_COMMAND_DT_S
from follower import CollectionSession, TeleopDriver
from gripper_mit import LEFT_REQUEST_LIMIT_NM, check_gripper_feedback
from joint_reference import JAW_FULL_RATE_LEAD, JAW_LEAD
from teleop_limits import JAW_ACCEL, JAW_SPEED

ARM = slice(0, 7)
JAW = slice(7, 8)
JAW_ACTIVE_BASE_SPEED_LIMIT_RAD_S = 0.20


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
                    raise SafetyFault(f"J{axis+1} disabled during teaching")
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
    expected_modes = (1,) * 7 + (4,)
    drop_expired_observations = True

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.gripper_posforce_limits = np.asarray(self.gripper_posforce_limits, dtype=float).copy()
        request_limit = self.plan.torque_limits[7]
        if self.plan.gripper_feedback_limit_nm is None:
            request_limit = min(request_limit, LEFT_REQUEST_LIMIT_NM)
        self.gripper_posforce_limits[1] = min(self.gripper_posforce_limits[1], request_limit)

    def start(self):
        arm_ids = [m.get_send_can_id() for m in self.openarm.get_arm().get_motors()]
        jaw_ids = [m.get_send_can_id() for m in self.openarm.get_gripper().get_motors()]
        if arm_ids != list(range(1, 8)) or jaw_ids != [8]:
            raise SafetyFault(f"Unexpected SDK motor groups: arm={arm_ids}, jaw={jaw_ids}")
        return super().start()

    def tick(self):
        if self.phase != "active":
            super().tick()
            if self.phase == "active":
                self.group_feedback = GroupFeedback(self.sample)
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
            raise SafetyFault("J8 POS_FORCE dispatch heartbeat missing for 200 ms")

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
            raise SafetyFault("Invalid group feedback: " + ", ".join(details))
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
                raise SafetyFault(f"J8 measured speed {v:.6f} outside {limit:.6f} rad/s")
        return sample, state

    def send_position(self, position, *, start_epoch, command_seq, command_time_ns, sample_time_ns):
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
        target = self._validate_target(np.r_[target, self.jaw_reference], 0.)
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
            self._active_timing = None

    def _send_motor_target(self, mapped, feedforward):
        if self.phase != "active":
            return super()._send_motor_target(mapped, feedforward)
        target = np.r_[mapped[:7], self.last_command[7]]
        ff = np.asarray(feedforward)
        if ff.shape != (8,) or not np.isfinite(ff).all() or np.any(np.abs(ff) > self.plan.torque_limits):
            raise SafetyFault("Invalid arm feedforward")
        elapsed = time.monotonic() - self.last_command_time_s
        checked = self.safety_checker.check(target, driver=self, dt_s=min(elapsed, MAX_COMMAND_DT_S))
        if not checked.is_safe:
            raise SafetyFault(checked.message)
        params = [oa.MITParam(self.kps[i], self.kds[i], target[i]+self.joint_offsets[i], 0, ff[i])
                  for i in range(7)]
        self._check_active_time()
        if time.time_ns()-min(self.sample.receipt_ns[:7]) > self.audit.MAX_AGE_NS:
            raise UnsentCommandExpired("Arm feedback expired before dispatch")
        self.openarm.get_arm().mit_control_all(params)
        self.last_command[:7] = target[:7]
        self._support_torques = ff.copy()
        self.last_command_time_s = self.last_command_dispatch_time_s = time.monotonic()
        self.last_command_dispatch_timestamp_ns = time.time_ns()
        return True

    def set_jaw_target(self, target, meta):
        seq = meta.get("command_seq")
        if meta.get("start_epoch") != self.epoch or type(seq) is not int or seq <= self.jaw_seq:
            return
        stamp = meta.get("command_time_ns")
        if type(stamp) is not int or not 0 <= time.time_ns()-stamp <= 100_000_000:
            return
        if not self.limits[7, 0] <= target <= self.limits[7, 1]:
            raise SafetyFault("Jaw target outside calibrated limits")
        self.jaw_goal, self.jaw_seq = target, seq

    def jaw_tick(self):
        if time.monotonic()-self.jaw_sent_at > .2:
            raise SafetyFault("J8 POS_FORCE dispatch heartbeat missing for 200 ms")
        if time.monotonic() >= self.active_deadline:
            self.finish_return(self.epoch)
            return
        feedback = self.group_state(JAW)
        if feedback is None:
            return
        sample, state = feedback
        dt = min(.020, time.monotonic()-self.jaw_sent_at)
        error = self.jaw_goal-self.jaw_reference
        direction = np.sign(error)
        headroom = max(0., JAW_LEAD-direction*(self.jaw_reference-state["qpos"][7]))
        rate = np.clip(headroom/(JAW_LEAD-JAW_FULL_RATE_LEAD), .05, 1.)
        travel = min(abs(error), headroom)
        desired = direction*min(JAW_SPEED*rate, np.sqrt(2*JAW_ACCEL*travel))
        speed = self.jaw_velocity + np.clip(desired-self.jaw_velocity, -JAW_ACCEL*dt, JAW_ACCEL*dt)
        delta = direction*min(travel, max(0., direction*speed*dt))
        ref = self.jaw_reference+delta
        self._send_gripper_position(ref)
        self.jaw_sent_at = time.monotonic()
        self.jaw_reference = self.last_command[7] = self.physical_target[7] = ref
        self.jaw_velocity = speed if abs(delta) < travel else 0.
        if delta:
            self._jaw_direction = direction
        return state["qpos"][7], sample.receipt_ns[7]


class SplitSession(CollectionSession):
    def __init__(self, factory, emit):
        super().__init__(factory, emit)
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
        try:
            if event_id == "jaw_target":
                arm.set_jaw_target(value, meta)
            elif event_id == "jaw_tick":
                result = arm.jaw_tick()
                if result is not None:
                    q, stamp = result
                    self.emit("jaw_position", q, {"start_epoch": arm.epoch, "sample_time_ns": stamp})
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
                result = arm.send_position(value, **{k: meta.get(k) for k in
                    ("start_epoch", "command_seq", "command_time_ns", "sample_time_ns")})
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
        except Exception as exc:
            arm.abort(str(exc))
            self.session()

    def action(self, target_seq):
        self.emit("action", {"qpos": self.arm.physical_target.copy()}, {"accepted": True,
                  "start_epoch": self.arm.epoch, "target_seq": target_seq, "command_time_ns": time.time_ns()})
