"""唯一运行所有者；假设备默认，真实后端必须另有有效具体硬件授权。"""
import copy
from collections import deque
import math
import time
import uuid

import numpy as np
from openarm_control.policy.limits import POLICY_MAX_AGE_NS

from openarm_control.simulation.runtime_fake import FakeLeftDevice,PartialFakeSend,ProcessWatchdog
from openarm_control.runtime.runtime_services import FeedbackMailbox,OwnerLease
from openarm_control.servo.encode_only import GeometryStop


class RuntimeOwner:
    def __init__(self,*,device,clock,lease_path,recorder,core_factory,preflight_review):
        self.native=False
        if type(device) is not FakeLeftDevice:
            from openarm_control.hardware.native_can import NativeLeftDevice
            if type(device) is not NativeLeftDevice:raise ValueError('Only explicit fake transport or approved native adapter is supported')
            device.require_live();self.native=True
        self.device=device;self.clock=clock;self.recorder=recorder;self.core_factory=core_factory
        self.review=preflight_review;self.lease=OwnerLease(lease_path);self.epoch=uuid.uuid4().hex
        self.session=('runtime_native_' if self.native else 'runtime_fake_')+self.epoch;self.phase='NEW';self.fault=None;self.core=None
        self.watchdog=device.create_watchdog() if self.native else ProcessWatchdog(device.bus)
        self.mailbox=FeedbackMailbox();self.generation=0
        self.enable_may_have_occurred=False;self.disabled_confirmed=False;self.closed=False
        self.last_tick=None;self.frames=0;self.sequence=0;self.record_error=None;self.safety=deque(maxlen=128)
        self.last_control_dispatch_started_ns=None
        self.pending_return=False;self.return_reference=None;self.return_completed=False
        self.user_stop_requested=None
        self.clock_origin=None
        self.last_sample=None;self.last_feedback=None;self.uncertain_dispatch_records=0
        self.provider=None
        self.recent_feedback=deque(maxlen=10)
        self.geometry_stop=None
    def _note(self,kind,data):
        value=dict(phase=self.phase,session=self.session,**data)
        self.safety.append(dict(kind=kind,**value))
        try:self.recorder.emit(kind,self.clock.wall_ns(),value)
        except Exception as exc:self.record_error=repr(exc)
    def _phase(self,next_phase):
        previous=self.phase;self.phase=next_phase
        if self.last_feedback is not None:
            self.last_feedback=dict(self.last_feedback,phase=next_phase,generation=self.generation)
            self.mailbox.publish(self.last_feedback)
        self._note('lifecycle_transition',dict(previous=previous,next=next_phase))
    def _records_healthy(self):
        self.recorder.health()
        if self.record_error is not None:raise RuntimeError('A lifecycle record was lost: '+self.record_error)
    def _snapshot(self):
        state=self.device.snapshot(self.epoch);now=self.clock.wall_ns();stamp=state['timestamp_ns']
        if state['interface']!='can1' or not 0<=now-stamp<=100_000_000:
            raise ValueError('Feedback expired or wrong interface')
        axes=state['axis_timestamp_ns']
        if len(axes)!=8 or any(type(t) is not int or not 0<=now-t<=100_000_000 for t in axes):
            raise ValueError('Incomplete/expired axis feedback')
        for name in ('qpos_rad','qvel_rad_s','qtorque_nm'):
            a=np.asarray(state[name],float)
            if a.shape!=(8,) or not np.isfinite(a).all():raise ValueError('Invalid eight-axis feedback')
        state.update(owner='openarm_left_runtime',session=self.session,generation=self.generation,phase=self.phase)
        self.last_feedback=state;self.mailbox.publish(state)
        self.recent_feedback.append(copy.deepcopy(state))
        return state
    def start(self):
        if self.phase!='NEW' or self.fault is not None:raise RuntimeError('Runtime owner cannot restart')
        try:
            self.lease.acquire();self._phase('LOCKED');self.device.attach(self.epoch,self.lease)
            self._records_healthy();state=self._snapshot();self._phase('PREFLIGHT')
            if self.device.modes!=[1]*8:raise ValueError('Existing MIT modes required; never rewrite modes')
            if state['motor_status_codes']!=[0]*8:raise ValueError('Starting motors are already enabled')
            review=self.review(state)
            scope='reviewed_native_start' if self.native else 'fake_only'
            if not review.get('passed') or review.get('scope')!=scope:raise ValueError('Missing explicit startup review')
            if self.native and (review.get('plan_sha256')!=self.device.permit.plan_sha256
                    or review.get('scene_sha256')!=self.device.permit.scene_sha256):raise ValueError('Native startup review identity changed')
            self.watchdog.start();self._phase('WATCHDOG_READY')
            if self.native:self.device.begin_disabled_handshake(self.epoch)
            state=self._snapshot()
            if state['motor_status_codes']!=[0]*8:raise ValueError('Disabled startup handshake changed')
            row=dict(timestamp_ns=self.clock.wall_ns(),feedback=state)
            self.clock_origin=(self.clock.wall_ns(),self.clock.monotonic_ns())
            self.core=self.core_factory(row)
            runtime_scope=getattr(self.core,'runtime_scope',None)
            if self.native and runtime_scope is not None:
                if self.device.permit.plan_sha256!=self.core.plan['plan_sha256']:
                    raise PermissionError('Native permit names the base plan instead of the new runtime plan')
                runtime_scope.require_native_binding(self.device.permit.authorization,self.device.permit.scene_sha256)
            home=np.asarray(self.core.plan['home_raw'])
            if np.max(np.abs(home-np.asarray(state['qpos_rad'])))>.003:raise ValueError('Starting disabled pose changed')
            preload=self.core.preload(state)
            self._dispatch(preload,state,preload=True)
            self._phase('PRELOADED');self.watchdog.beat();self._records_healthy()
            self.enable_may_have_occurred=True;self._phase('ENABLING');self.device.enable(self.epoch)
            # A new enabled owner has a positive observation generation. Never
            # promote an existing readonly observation to this new generation.
            self.generation+=1
            state=self._snapshot()
            if state['motor_status_codes']!=[1]*8:raise ValueError('Enabled handshake incomplete')
            self.last_tick=self.clock.monotonic_ns();self._phase('RAMPING')
            return state
        except Exception as exc:
            self.fault=repr(exc);self._note('runtime_fault',dict(error=self.fault));self.stop();raise
    def _gate(self,state,began,sample=None):
        self.watchdog.health();self._records_healthy()
        if not 0<=self.clock.monotonic_ns()-began<=100_000_000:
            raise ValueError('Control/encoding/transmission exceeded original100ms')
        # Packet interval uses the previous send boundary, not the previous
        # cycle's start (which includes its already-completed planning cost).
        previous_dispatch=getattr(self,'last_control_dispatch_started_ns',None)
        if previous_dispatch is not None and self.clock.monotonic_ns()-previous_dispatch>100_000_000:
            raise ValueError('Actual packet interval exceeded original100ms')
        now=self.clock.wall_ns()
        if self.clock_origin is not None:
            wall0,mono0=self.clock_origin
            if abs((now-wall0)-(self.clock.monotonic_ns()-mono0))>5_000_000:
                raise ValueError('Wall/monotonic clock mapping jumped; never advance gain ramp on clock correction')
        if not 0<=now-state['timestamp_ns']<=100_000_000:raise ValueError('Feedback expired before packet dispatch')
        if sample is not None:
            if now>sample.get('valid_until_ns',sample['sampled_ns']+50_000_000):raise ValueError('Reference expired before packet dispatch')
            if sample['source_kind']=='action_shadow' and not 0<=now-sample['observation_ns']<=POLICY_MAX_AGE_NS:
                raise ValueError('Policy source expired before packet dispatch')
    def _dispatch(self,packets,state,*,preload=False,sample=None,encoded=None,cycle_began=None):
        # 意图与结果共预留两个位置。队列已满时尚未发任何本次packet。
        token=self.recorder.reserve(2);self.sequence+=1;key=f'{self.epoch}:{self.sequence}'
        began=self.clock.monotonic_ns() if cycle_began is None else cycle_began;receipt=None;prepared=False
        try:
            token.put('dispatch_prepared',self.clock.wall_ns(),dict(command_id=key,session=self.session,
                policy_age_at_dispatch_ns=self.clock.wall_ns()-sample['observation_ns'] if sample and sample.get('observation_ns') is not None else None,
                prediction_receipt_to_dispatch_ns=self.clock.wall_ns()-sample['received_ns'] if sample and sample.get('received_ns') is not None else None,
                phase=self.phase,feedback=state,sample=sample,encoded=encoded,packets=packets,
                control_monotonic_started_ns=began,dispatch_monotonic_started_ns=self.clock.monotonic_ns(),
                transport=self.device.mode,actual_can_frames=0,hardware_control=self.native),key=key)
            prepared=True
            self._gate(state,began,sample)
            burst_started=self.clock.monotonic_ns()
            # The preceding gate checks start-to-start spacing. Once this
            # burst begins, its duration belongs to the current cycle budget;
            # do not count its eight packets against the preceding start.
            self.last_control_dispatch_started_ns=burst_started
            receipt=self.device.send(self.epoch,packets,lambda:self._gate(state,began,sample),preload=preload)
            self._gate(state,began,sample)
            token.put('dispatch_result',self.clock.wall_ns(),dict(command_id=key,passed=True,
                finished_monotonic_ns=self.clock.monotonic_ns(),actual_burst_started_ns=burst_started,**receipt),parent_key=key)
            self.watchdog.beat()
            return receipt
        except Exception as exc:
            completed=exc.completed if isinstance(exc,PartialFakeSend) else (receipt.get('frames_submitted_to_socket',receipt.get('fake_frames_accepted',0)) if receipt else 0)
            if prepared:
                try:token.put('dispatch_result',self.clock.wall_ns(),dict(command_id=key,passed=False,error=repr(exc),
                    finished_monotonic_ns=self.clock.monotonic_ns(),
                    fake_frames_known_accepted=0 if self.native else completed,
                    actual_can_frames_known_submitted=completed if self.native else 0,no_retry=True,
                    hardware_acknowledged=False),parent_key=key)
                except Exception:self.uncertain_dispatch_records+=1
            raise
        finally:token.cancel()
    def hold_sample(self):
        now=self.clock.wall_ns()
        sample=dict(q=np.asarray(self.core.plan['home_raw'][:7]),velocity=np.zeros(7),
            source_kind='hold',session=self.session,sequence=None,row=None,observation_ns=None,
            published_ns=now,sampled_ns=now,valid_until_ns=now+50_000_000)
        if getattr(self.core,'runtime_scope',None) is not None:sample['scope_sha256']=self.core.runtime_scope.sha256
        return sample
    def request_return(self):
        if self.phase not in ('READY','RUNNING'):raise ValueError('Controlled return only from healthy ready/running state')
        self.pending_return=True
    def _monotonic_for_wall(self,wall):
        if self.clock_origin is None:raise ValueError('Missing clock mapping')
        return self.clock_origin[1]+wall-self.clock_origin[0]
    def _return_sample(self):
        wall=self.clock.wall_ns()
        return self.return_reference.sample(self._monotonic_for_wall(wall),wall)
    def request_stop(self,reason='user_stop'):self.user_stop_requested=reason
    def release_geometry_hold(self,*,session,externally_supported):
        if self.geometry_stop is None or self.phase!='GEOMETRY_HOLD' or session!=self.session or externally_supported is not True:
            raise ValueError('Release requires this stopped hold session and confirmed external support')
        self._note('geometry_hold_supported_release',dict(externally_supported=True))
        self.stop()

    def _begin_geometry_stop(self,error,state):
        from openarm_control.motion.scoped_references import ScopedBrakeHold,accepted_brake_seed
        if self.phase not in ('READY','RUNNING','BRAKING','RETURNING','RETURN_HOLD') or self.last_sample is None:
            raise ValueError('Geometry hold requires an accepted active reference')
        wall=self.clock.wall_ns();seed=accepted_brake_seed(self.last_sample,wall)
        reference=ScopedBrakeHold(self.core.runtime_scope,seed,state,self._monotonic_for_wall(wall))
        self.core.begin_geometry_stop()
        if self.native:self.device.begin_geometry_hold(self.epoch)
        if self.provider is not None:self.provider.close()
        self.pending_return=False;self.return_reference=None;self.geometry_stop=reference
        self.fault=repr(error)
        self._note('geometry_stop_latched',dict(error=self.fault,seed_q=seed['q'],seed_velocity=seed['velocity'],
            stopped_q=reference.stopped,brake_s=reference.brake_s,policy_resume_allowed=False))
        self._phase('GEOMETRY_BRAKING' if reference.brake_s else 'GEOMETRY_HOLD')

    def _geometry_stop_step(self,state,began):
        wall=self.clock.wall_ns();sample=self.geometry_stop.sample(self._monotonic_for_wall(wall),wall)
        if self.phase!=self.geometry_stop.phase:self._phase(self.geometry_stop.phase)
        state.update(phase=self.phase,generation=self.generation);self.mailbox.publish(state)
        self.recorder.emit('owner_feedback',self.clock.wall_ns(),dict(feedback=state,control_sample_ns=wall))
        encoded=self.core.encode(sample,dict(timestamp_ns=wall,feedback=state))
        self._gate(state,began,sample)
        self._dispatch(encoded['packets'],state,sample=sample,encoded=encoded,cycle_began=began)
        self.last_tick=began;self.last_sample=copy.deepcopy(sample);self.frames+=1
        return encoded
    def _return_arrived(self,state):
        if self.return_reference is None or not self.return_reference.complete:return False
        position_ok=np.max(np.abs(np.array(state['qpos_rad'][:7])-np.array(self.core.plan['home_raw'][:7])))<=.003
        stable=position_ok and getattr(self.core,'arrival_ok',lambda *args:True)(state,self.recent_feedback)
        if stable:return True
        # A scoped plan may reserve a FINITE extra settling window. It does
        # not relax arrival precision, ongoing tracking or progress guards.
        if not getattr(self.return_reference,'settle_deadline_reached',True):return False
        if not position_ok:raise ValueError('Returned reference is not measured arrival')
        raise ValueError('Scoped return lacks stable measured arrival')
    def step(self,provider=None,return_factory=None):
        if self.closed or (self.fault is not None and self.geometry_stop is None):raise RuntimeError('Runtime fault/close is latched')
        if self.user_stop_requested is not None:
            self._note('local_stop_request',dict(reason=self.user_stop_requested))
            if self.geometry_stop is None:self.stop();return None
            # Explicitly authorized geometry hold: normal signals stop task
            # motion; release torque only after external support confirmation.
            self.user_stop_requested=None
        try:
            now_mono=self.clock.monotonic_ns();gap=now_mono-self.last_tick
            if not 50_000_000<=gap<=100_000_000:raise ValueError('Control burst/gap; missed cycles are not caught up')
            if self.geometry_stop is None and self.clock_origin is not None and now_mono-self.clock_origin[1]>600_000_000_000:
                raise ValueError('Original600second runtime budget reached')
            if provider is not None and self.geometry_stop is None:
                if self.phase=='RAMPING':raise ValueError('Policy cannot enter during cold ramp')
                if self.provider is not None and provider is not self.provider:raise ValueError('Policy provider cannot be replaced within an owner')
                self.provider=provider
            provider=self.provider
            self.watchdog.health();self._records_healthy();state=self._snapshot()
            self._gate(state,now_mono)
            if self.geometry_stop is not None:return self._geometry_stop_step(state,now_mono)
            if self.phase=='RAMPING':sample=self.hold_sample()
            elif self.pending_return:
                if return_factory is None:raise ValueError('No reviewed controlled-return reference')
                handoff_wall=self.clock.wall_ns()
                seed=provider.peek(handoff_wall) if provider is not None else self.hold_sample()
                self.return_reference=return_factory(seed,state,self._monotonic_for_wall(handoff_wall))
                self.core.gripper.request_local_hold('controlled_return')
                if provider is not None:provider.close()
                self.generation+=1;self.pending_return=False;self._phase('BRAKING')
                sample=self._return_sample()
            elif self.phase in ('BRAKING','RETURNING','RETURN_HOLD'):
                sample=self._return_sample()
                self._phase(self.return_reference.phase) if self.phase!=self.return_reference.phase else None
            elif provider is None:sample=self.hold_sample()
            else:
                if self.phase=='READY':self._phase('RUNNING')
                sample=provider.sample(self.clock.wall_ns(),state)
            state.update(phase=self.phase,generation=self.generation)
            self.mailbox.publish(state)
            # Integrate at reference sampling time. Planning has elapsed on
            # RealClock; keep that time, while _gate checks actual dispatch
            # time/deadlines. Feedback kernel timestamps remain unchanged.
            row=dict(timestamp_ns=sample['sampled_ns'],feedback=state)
            self.recorder.emit('owner_feedback',self.clock.wall_ns(),dict(feedback=state,control_sample_ns=sample['sampled_ns']))
            encoded=self.core.encode(sample,row)
            # 编码后的新时钟再次审计，迟到不能凭旧的sampled_ns继续发送。
            self._gate(state,now_mono,sample)
            self._dispatch(encoded['packets'],state,sample=sample,encoded=encoded,cycle_began=now_mono)
            self.last_tick=now_mono;self.last_sample=copy.deepcopy(sample);self.frames+=1
            if self.phase=='RAMPING' and self.core.support_ready and encoded['age_s']>=8.1:
                ready=getattr(self.core,'startup_ready',lambda *args:True)(state,self.recent_feedback)
                if ready:self._phase('READY')
                elif getattr(self.core,'runtime_scope',None) is not None and encoded['age_s']>=12.:
                    raise ValueError('Scoped startup did not stabilize within12seconds')
            if self._return_arrived(state):
                self.return_completed=True;self.stop()
            return encoded
        except GeometryStop as exc:
            try:
                self._begin_geometry_stop(exc,state)
                return self._geometry_stop_step(state,now_mono)
            except Exception as failed_hold:
                self.fault=repr(failed_hold);self._note('geometry_hold_failed',dict(error=self.fault,trigger=repr(exc)))
                self.stop();raise
        except Exception as exc:
            self.fault=repr(exc);self._note('runtime_fault',dict(error=self.fault));self.stop();raise
    def stop(self):
        if self.closed:return
        self._phase('DISABLING')
        attached=self.device.epoch==self.epoch
        if attached and self.enable_may_have_occurred:
            for _ in range(3):
                try:self.device.disable(self.epoch)
                except Exception as exc:self.safety.append(dict(kind='disable_error',error=repr(exc)))
                time.sleep(.02)
        if attached:
            try:self.disabled_confirmed=self._snapshot()['motor_status_codes']==[0]*8
            except Exception as exc:
                self.disabled_confirmed=False;self._note('stop_feedback_error',dict(stage='before_watchdog_finish',error=repr(exc)))
        try:self.watchdog.finish(self.disabled_confirmed)
        except Exception as exc:self.safety.append(dict(kind='watchdog_close_error',error=repr(exc)))
        if attached and not self.disabled_confirmed:
            try:self.disabled_confirmed=self._snapshot()['motor_status_codes']==[0]*8
            except Exception as exc:self._note('stop_feedback_error',dict(stage='after_watchdog_finish',error=repr(exc)))
        self._phase('STOPPED' if self.disabled_confirmed else 'STOP_UNCONFIRMED')
        if self.last_feedback is not None:
            self.last_feedback=dict(self.last_feedback,phase=self.phase)
            self.mailbox.publish(self.last_feedback)
        self._note('owner_stop_result',dict(disabled_confirmed=self.disabled_confirmed,
            feedback=self.last_feedback,actual_can_frames=getattr(self.device,'actual_frames',0),hardware_control=self.native))
        try:self.recorder.close()
        except Exception as exc:self.record_error=repr(exc)
        if attached:self.device.close(self.epoch)
        # 不能确认停用时保留当前对象的租约；进程退出后新运行也仍须拒绝已使能初态。
        if self.disabled_confirmed or not self.enable_may_have_occurred:self.lease.release()
        self.closed=True
    def summary(self):
        return dict(phase=self.phase,session=self.session,fault=self.fault,
            geometry_stop_latched=self.geometry_stop is not None,
            geometry_hold_active=self.geometry_stop is not None and not self.closed,
            clock_origin=self.clock_origin,
            disabled_confirmed=self.disabled_confirmed,return_completed=self.return_completed,
            fake_control_vectors=self.frames,fake_frames=self.device.fake_frames,preload_fake_frames=self.device.preload_frames,
            actual_can_frames=getattr(self.device,'actual_frames',0),hardware_control=self.native,execution_eligible=False,
            watchdog_emergency_disables=self.device.bus.emergency_count.value,watchdog_trip_reason=self.device.bus.trip_reason.value,
            stop_fence_latched=bool(self.device.bus.fenced.value),record_error=self.record_error,
            watchdog_child_imported_sdk=bool(self.device.bus.worker_sdk_imported.value),
            uncertain_dispatch_records=self.uncertain_dispatch_records,
            cold_handoff=self.core.handoff if self.core else None,lease_retained=self.lease.file is not None,
            right_arm_read=False,right_arm_commanded=False,physical_tracking_qualified=False,
            actual_can_transport_integrated=self.native,safety_events=list(self.safety))
