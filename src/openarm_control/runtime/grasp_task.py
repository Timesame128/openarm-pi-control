"""One-owner pi approach, locally confirmed contact, release, then return.

Reuses the existing bottle-contact supervisor and persistent jaw controller.
The command/status file I/O stays on a background thread. No device is opened.
"""
import copy
from openarm_control.policy.limits import POLICY_MAX_AGE_NS
import importlib.util
import json
from pathlib import Path
import sys
import threading
from collections import deque
import numpy as np
from openarm_control.runtime.task_configuration import ARM_ARRIVAL_TOLERANCE_RAD


def contact_mapping(modules):
    from registered_calibration import RegisteredCalibration
    from openarm_control.runtime.runtime_scope import canonical
    mapping=RegisteredCalibration().mapping
    profile=modules['plan']['gripper_execution']
    if (canonical(mapping.data)!=profile['measured_profile_sha256']
            or mapping.closed!=profile['closed_rad'] or mapping.open!=profile['open_rad']):
        raise ValueError('Bottle contact differs from the bound measured jaw profile')
    return mapping


def contact_module(root):
    path=Path(root)/'pi_left_bottle_supported_v3_20261027_w5jsjod2/contact_control.py'
    name='pi05_existing_bottle_contact'
    if name not in sys.modules:
        spec=importlib.util.spec_from_file_location(name,path)
        module=importlib.util.module_from_spec(spec);sys.modules[name]=module;spec.loader.exec_module(module)
    module=sys.modules[name]
    if Path(module.__file__).resolve()!=path.resolve():raise ValueError('Unexpected contact supervisor')
    return module


class GraspChannel:
    def __init__(self,output):
        self.output=Path(output);self.status=None;self.alignment=None;self.lift_confirmation=None;self.approach_stop=False;self.error=None
        self.geometry_hold_release=None
        self.stop=threading.Event();self.thread=threading.Thread(target=self._run,name='grasp-status',daemon=True)
        self.thread.start()
    def publish(self,value):self.status=copy.deepcopy(value)
    def _run(self):
        previous=None
        try:
            while not self.stop.wait(.1):
                status=self.status
                if status is not None and status!=previous:
                    temp=self.output/'grasp_status.tmp';temp.write_text(json.dumps(status,indent=2,allow_nan=False))
                    temp.replace(self.output/'grasp_status.json');previous=status
                path=self.output/'geometry_hold_release.json'
                if path.exists():
                    try:self.geometry_hold_release=json.loads(path.read_text())
                    except (ValueError,OSError):pass
                path=self.output/'alignment.json'
                if self.alignment is None and path.exists():
                    self.alignment=json.loads(path.read_text())
                path=self.output/'lift_confirmation.json'
                if self.lift_confirmation is None and path.exists():self.lift_confirmation=json.loads(path.read_text())
                path=self.output/'approach_stop.json'
                if path.exists():self.approach_stop=json.loads(path.read_text()).get('requested') is True
        except Exception as exc:self.error=repr(exc)
    def close(self):
        self.stop.set();self.thread.join(1.)
        if self.thread.is_alive():raise RuntimeError('Grasp status thread did not stop')
        if self.status is not None:
            temp=self.output/'grasp_status.tmp';temp.write_text(json.dumps(self.status,indent=2,allow_nan=False))
            temp.replace(self.output/'grasp_status.json')
        if self.error:raise RuntimeError(self.error)


class ContactJaw:
    def __init__(self,driver,initial_reference,now_ns,session,generation,arm_reference):
        self.driver=driver;self.reference=float(initial_reference);self.velocity=0.
        self.start_ns=self.last_ns=now_ns;self.session=session;self.generation=generation
        self.arm_reference=np.asarray(arm_reference,float).copy()
        self.feedback=None;self.previous_nominal=0.;self.release_ns=None;self.release_ff=0.;self.last={}
    def set_feedback(self,state,previous_nominal):self.feedback=state;self.previous_nominal=previous_nominal
    def request_local_hold(self,reason):
        raise ValueError('Contact must release before requesting an arm return')
    def start_release(self,now_ns):
        self.release_ns=now_ns;self.release_ff=abs(self.last.get('feedforward_nm',0.))
    def step(self,sample,actual,velocity,*,previous_limited=False):
        now=sample['sampled_ns'];s=self.feedback;dt=(now-self.last_ns)/1e9
        if s is None or sample['session']!=self.session or s.get('generation')!=self.generation:
            raise ValueError('Contact owner/generation changed')
        if not 0<dt<=.1000000001:raise ValueError('Contact clock gap')
        arms_held=bool(np.max(np.abs(np.asarray(s['qpos_rad'])[:7]-self.arm_reference))<=.002
            and np.max(np.abs(np.asarray(sample['q'])-self.arm_reference))<=1e-9
            and np.max(np.abs(sample['velocity']))<=1e-9)
        decision=self.driver.step((now-self.start_ns)/1e9,actual,velocity,self.feedback['qtorque_nm'][7],
            self.previous_nominal,feedback_age_s=(now-s['timestamp_ns'])/1e9,
            motor_enabled=s['motor_status_codes']==[1]*8,arms_held=arms_held)
        target=float(decision['position_rad']);self.velocity=(target-self.reference)/dt;self.reference=target;self.last_ns=now
        ff=float(decision['feedforward_nm'])
        if self.release_ns is not None:ff=-max(0.,self.release_ff-.05*(now-self.release_ns)/1e9)
        self.last=dict(mode='supported_bottle_contact_v1',phase=decision['phase'],intent='close',
            reference_rad=self.reference,reference_velocity_rad_s=self.velocity,kp=decision['kp'],kd=decision['kd'],
            feedforward_nm=ff,qualified_endpoint_hold=False,endpoint_complete=False,
            contact_qualified=bool(decision['low_output_hold_qualified']),contact_decision=decision,
            release_in_progress=self.release_ns is not None)
        return dict(self.last)


class GraspTask:
    def __init__(self,modules,mapping,channel,*,contact=None):
        self.contact=contact if contact is not None else contact_module(modules['root'])
        self.mapping=mapping;self.channel=channel;self.phase='APPROACH';self.since=None
        self.arm_reference=None;self.evidence=None;self.empty_jaw=None;self.qualified_since=None
        self.contact_held=False;self.released=False;self.abort_reason=None;self.return_requested=False
    def _phase(self,phase,now):self.phase=phase;self.since=now
    def _open(self,owner,now,reason):
        core=owner.core
        if isinstance(core.gripper,ContactJaw):
            if core.gripper.release_ns is None:core.gripper.start_release(now)
            self._phase('RELEASE_FORCE',now);return
        jaw=core.gripper;jaw.request_local_hold(reason)
        self._phase('BRAKE_JAW_FOR_OPEN',now)
    def _quiet_arm(self,owner,provider):
        sample=owner.last_sample
        if sample is None or np.max(np.abs(sample['velocity']))>1e-9:return False
        recent=owner.recent_feedback
        if len(recent)<10:return False
        q=np.array([s['qpos_rad'][:7] for s in recent])
        return bool(np.max(np.ptp(q,axis=0))<=2*25/65535+1e-10)
    def _stable_arm(self,owner,provider):
        return bool(self._quiet_arm(owner,provider) and
            np.max(np.abs(np.asarray(owner.last_feedback['qpos_rad'][:7])-owner.last_sample['q']))<=ARM_ARRIVAL_TOLERANCE_RAD)
    def _close_intent(self,provider,owner,now):
        event=provider.last_policy_event
        return bool(event and event.get('session')==owner.session and event.get('generation')==owner.generation
            and event.get('tick_ns',0)>=self.since
            and 0<=now-event.get('observation_ns',0)<=POLICY_MAX_AGE_NS
            and len(event.get('original_action',[]))==7 and float(event['original_action'][6])>1e-6)
    def tick(self,owner,provider,now,policy_start,maximum_policy_s,input_error=None):
        if self.channel.error:raise RuntimeError(self.channel.error)
        if self.since is None:self.since=now
        core=owner.core;state=owner.last_feedback;jaw=core.gripper
        if input_error and self.abort_reason is None:
            self.abort_reason='Policy input failed: '+str(input_error);provider.arm_hold_requested=True
            self._open(owner,now,'grasp_input_failure')
        if self.phase=='APPROACH' and now-policy_start>=maximum_policy_s*1e9:
            provider.arm_hold_requested=True;self._phase('BRAKE_ARM',now)
        elif self.phase=='BRAKE_ARM':
            if self._stable_arm(owner,provider):
                self.arm_reference=np.asarray(owner.last_sample['q']).copy();self._phase('WAIT_ALIGNMENT',now)
            elif now-self.since>12e9:
                self.abort_reason='Arm did not settle for contact';self._open(owner,now,'contact_arm_not_stable')
        elif self.phase=='WAIT_ALIGNMENT':
            evidence=self.channel.alignment
            if evidence is not None:
                if evidence.get('approved') is False:
                    self.abort_reason='Operator rejected bottle alignment';self._open(owner,now,'alignment_rejected')
                else:
                    self.contact.verify_alignment(evidence,now,owner.session,owner.generation,.065,operator_max_age_s=90.)
                    if not self._stable_arm(owner,provider):raise ValueError('Arm moved before contact alignment admission')
                    self.evidence=copy.deepcopy(evidence)
                    jaw.begin_local_move(self.mapping.motor_for_aperture(.090),now,state['qpos_rad'][7],
                        'supported_bottle_preshape',gain_cap=15.)
                    self._phase('PRESHAPE',now)
            elif now-self.since>60e9:
                self.abort_reason='No local bottle alignment confirmation';self._open(owner,now,'alignment_timeout')
        elif self.phase=='PRESHAPE':
            if np.max(np.abs(np.asarray(state['qpos_rad'])[:7]-self.arm_reference))>.002:
                raise ValueError('Arm moved during bottle preshape')
            if jaw.last.get('local_move_complete'):
                jaw.request_local_hold('supported_bottle_preshape_completed')
                self._phase('WAIT_CLOSE_INTENT',now)
        elif self.phase=='WAIT_CLOSE_INTENT':
            if self._close_intent(provider,owner,now):
                if not self._stable_arm(owner,provider):raise ValueError('Arm moved before contact')
                driver=self.contact.BottleContact(self.mapping,jaw.reference,self.evidence,now,owner.session,owner.generation,
                    operator_alignment_valid_s=90.)
                self.empty_jaw=jaw
                core.gripper=ContactJaw(driver,jaw.reference,now,owner.session,owner.generation,self.arm_reference)
                self._phase('CONTACT',now)
            elif now-self.since>35e9:
                self.abort_reason='No fresh pi close intent';self._open(owner,now,'no_policy_close')
        elif self.phase=='CONTACT':
            if jaw.last.get('contact_qualified'):
                if self.qualified_since is None:self.qualified_since=now
                if now-self.qualified_since>=5e9:
                    self.contact_held=True;jaw.start_release(now);self._phase('RELEASE_FORCE',now)
            else:self.qualified_since=None
        elif self.phase=='RELEASE_FORCE':
            if jaw.release_ns is not None and now-jaw.release_ns>=(jaw.release_ff/.05+.10)*1e9:
                base=self.empty_jaw
                if base is None:raise RuntimeError('Missing original jaw controller')
                base.reference=jaw.reference;base.velocity=0.;base.last_ns=jaw.last_ns
                base.control.end_follow();base.control.arrival=None
                # Inherit the last actual contact sample and encoded gain,
                # rather than resuming the pre-contact gain clock.
                base.control.gain.previous_age=(jaw.last_ns-base.start_ns)/1e9
                base.control.gain.previous_kp=float(core.last_jaw_kp)
                core.gripper=base;base.begin_local_move(base.profile['open_rad'],now,state['qpos_rad'][7],
                    'supported_bottle_release',gain_cap=15.)
                self._phase('OPENING',now)
        elif self.phase=='BRAKE_JAW_FOR_OPEN':
            if abs(jaw.velocity)<1e-10:
                jaw.begin_local_move(jaw.profile['open_rad'],now,state['qpos_rad'][7],
                    'supported_bottle_abort_release',gain_cap=15.);self._phase('OPENING',now)
        elif self.phase=='OPENING' and jaw.last.get('local_move_complete'):
            self.released=True;self.return_requested=True;self._phase('RETURN',now)
        self.channel.publish(dict(phase=self.phase,session=owner.session,generation=owner.generation,
            observed_at_ns=state['timestamp_ns'],target_id='red_capped_empty_bottle',diameter_m=.065,
            arm_reference=self.arm_reference.tolist() if self.arm_reference is not None else None,
            alignment_needed=self.phase=='WAIT_ALIGNMENT',abort_reason=self.abort_reason,
            contact_hold_completed=self.contact_held,gripper_reopened=self.released))
        return self.return_requested
    def summary(self):
        return dict(phase=self.phase,contact_hold_completed=self.contact_held,gripper_reopened=self.released,
            local_alignment_confirmed=self.evidence is not None,abort_reason=self.abort_reason,
            completed=bool(self.contact_held and self.released and self.abort_reason is None),lift_executed=False)


class CarryJaw(ContactJaw):
    """Carry a verified empty bottle at the established contact reference.

    The stationary BottleContact supervisor is not called with a fabricated
    arms_held flag. This distinct handoff retains its actual contact anchor,
    gains, force, stroke, slip, feedback and encoded-output limits while the
    existing arm owner supervises the moving seven-axis reference.
    """
    def __init__(self,contact,now):
        if not contact.last.get('contact_qualified') or contact.driver.anchor is None:
            raise ValueError('Carry requires qualified physical contact')
        self.__dict__.update(contact.__dict__)
        self.last=copy.deepcopy(contact.last);self.samples=deque();self.carry_started_ns=now
        self.velocity=0.;self.release_ns=None;self.release_ff=0.
    def step(self,sample,actual,velocity,*,previous_limited=False):
        now=sample['sampled_ns'];s=self.feedback;p=self.driver.p
        if (s is None or sample['session']!=self.session or s.get('generation')!=self.generation
                or s.get('motor_status_codes')!=[1]*8):raise ValueError('Carry owner/status changed')
        if not 0<(now-self.last_ns)/1e9<=.1000000001:raise ValueError('Carry original100ms cycle protection')
        if not 0<=(now-s['timestamp_ns'])/1e9<=.1:raise ValueError('Carry feedback expired')
        torque=float(s['qtorque_nm'][7])
        if not np.isfinite([actual,velocity,torque,self.previous_nominal]).all():raise ValueError('Nonfinite carry feedback')
        if abs(torque)>p.feedback_stop_nm or abs(self.previous_nominal)>p.request_budget_nm+1e-9:
            raise ValueError('Carry original request/feedback budget exceeded')
        mapping=self.driver.mapping
        if abs(velocity)>.5 or not mapping.closed-.003<=actual<=mapping.open+.003:
            raise ValueError('Carry original velocity/stroke protection')
        width=mapping.aperture(float(np.clip(actual,mapping.closed,mapping.open)))
        if (not self.driver.width_low<=width<=self.driver.width_high
                or abs(width-mapping.aperture(self.driver.anchor))>p.maximum_compression_m):
            raise ValueError('Carry contact lost/compression outside original range')
        if abs(actual-self.reference)>.03:raise ValueError('Carry original jaw tracking protection')
        ff=-p.hold_feedforward_nm
        if self.release_ns is not None:ff=-max(0.,self.release_ff-p.feedforward_rate_nm_s*(now-self.release_ns)/1e9)
        self.samples.append((now,float(actual)))
        while self.samples and now-self.samples[0][0]>350_000_000:self.samples.popleft()
        stable=bool(len(self.samples)>=7 and now-self.samples[0][0]>=300_000_000
            and np.ptp([x[1] for x in self.samples])<=2*(25/65535)+1e-10
            and abs(velocity)<=.03 and -.10<=torque<=-.03)
        self.last_ns=now
        self.last=dict(mode='carried_empty_bottle_hold_v1',phase='carrying' if self.release_ns is None else 'releasing',
            intent='close',reference_rad=self.reference,reference_velocity_rad_s=0.,kp=p.kp,kd=p.kd,
            feedforward_nm=ff,qualified_endpoint_hold=False,endpoint_complete=False,
            contact_qualified=stable,release_in_progress=self.release_ns is not None,
            arm_motion_authorized=True,stationary_contact_supervisor_reused_as_moving=False)
        return dict(self.last)


class PickBottleTask(GraspTask):
    """Open, policy approach, verified close, policy lift, hold, set down.

    The lift goal is50mm and the steady hold is5seconds. Bottle clearance is
    confirmed on site; encoder FK alone does not declare a lifted object.
    Set-down reuses the owner's analytic return to the saved contact pose,
    retaining grip force until that pose has been reached and settled.
    """
    def __init__(self,modules,mapping,channel,model,registration,source,*,initial_arm_waypoints=None):
        super().__init__(modules,mapping,channel)
        self.model=model;self.registration=registration;self.source=source
        self.phase='PREOPEN';self.approach_start=None;self.lift_started=None
        self.contact_position=None;self.lift_height_m=0.;self.lift_hold_started=None
        self.lift_hold_completed=False;self.lift_verified=False;self.lift_reached=False
        self.initial_arm_waypoints=[np.asarray(q,float) for q in (initial_arm_waypoints or [])]
        self.workpose_index=0;self.workpose_completed=not self.initial_arm_waypoints
    def _position(self,state):
        return self.model.fk(self.registration.model_q(state['qpos_rad'][:7]))[:3,3].copy()
    def _usable_preshape(self,state):
        p=self.contact.Profile();width=self.mapping.aperture(state['qpos_rad'][7])
        return p.diameter_m+.008<=width<=p.diameter_m+.030
    def _approach(self,jaw,provider,now,owner):
        jaw.request_local_hold('bottle_pick_initial_preshape_completed')
        if not self.workpose_completed:
            provider.return_to_contact(self.initial_arm_waypoints[self.workpose_index],
                provider.initial_or_current_reference(now),owner.last_feedback,now)
            provider.arm_hold_requested=False;self._phase('WORKPOSE',now);return
        self.approach_start=now;provider.require_policy_after(now);provider.arm_hold_requested=False
        self._phase('APPROACH',now)
    def _setdown(self,owner,provider,now,reason=None):
        if reason and self.abort_reason is None:self.abort_reason=reason
        provider.return_to_contact(self.arm_reference,provider.peek(now),owner.last_feedback,now)
        provider.arm_hold_requested=False;self._phase('SETDOWN',now)
    def _lift_confirmed(self,owner,now):
        e=getattr(self.channel,'lift_confirmation',None)
        return bool(isinstance(e,dict) and e.get('approved') is True
            and e.get('session')==owner.session and e.get('generation')==owner.generation
            and e.get('source')=='operator_confirmed' and e.get('lifted_from_table') is True
            and e.get('held_steadily') is True and type(e.get('observed_at_ns')) is int
            and self.lift_started<=e['observed_at_ns']<=now
            and now-e['observed_at_ns']<=90_000_000_000)
    def tick(self,owner,provider,now,policy_start,maximum_policy_s,input_error=None):
        if self.channel.error:raise RuntimeError(self.channel.error)
        jaw=owner.core.gripper;state=owner.last_feedback
        carrying=self.phase in ('LIFT','BRAKE_LIFT','HOLD_LIFT','SETDOWN')
        if carrying and input_error and self.abort_reason is None:
            self._setdown(owner,provider,now,'Policy input failed while carrying: '+str(input_error))
        elif self.phase=='PREOPEN':
            provider.arm_hold_requested=True
            if self._usable_preshape(state):self._approach(jaw,provider,now,owner)
            else:
                jaw.begin_local_move(self.mapping.motor_for_aperture(.090),now,state['qpos_rad'][7],
                    'bottle_pick_initial_preshape',gain_cap=15.)
                self._phase('PREOPENING',now)
        elif self.phase=='PREOPENING':
            if input_error:
                return super().tick(owner,provider,now,policy_start,maximum_policy_s,input_error)
            if jaw.last.get('local_move_complete') and self._usable_preshape(state):self._approach(jaw,provider,now,owner)
            elif self._usable_preshape(state) and (jaw.last.get('hold_metrics') or {}).get('last_qualification',{}).get('passed'):
                # The existing arrival test may pass before the quintic clock
                # ends. Brake, then unload the small accepted position error
                # through the same rate-bounded local-move driver. No torque
                # increase, progress exemption or instantaneous q rebase.
                jaw.request_local_hold('bottle_pick_preshape_arrival_brake')
                self._phase('PREOPEN_CAPTURE_BRAKE',now)
        elif self.phase=='PREOPEN_CAPTURE_BRAKE':
            if abs(jaw.velocity)<1e-10:
                if not self._usable_preshape(state):raise ValueError('Accepted preshape lost before capture')
                jaw.begin_local_move(state['qpos_rad'][7],now,state['qpos_rad'][7],
                    'bottle_pick_preshape_unload',gain_cap=15.)
                self._phase('PREOPEN_CAPTURE',now)
        elif self.phase=='PREOPEN_CAPTURE':
            if jaw.last.get('local_move_complete') and self._usable_preshape(state):self._approach(jaw,provider,now,owner)
        elif self.phase=='WORKPOSE':
            if input_error:
                self.abort_reason='Policy input failed during working pose';self.return_requested=True;self._phase('RETURN',now)
            # This is positioning before fresh visual policy control. Retain
            # the completed analytic reference and measured quiet requirement;
            # contact alignment precision belongs to the later contact phase.
            elif provider.stage_return.complete and self._quiet_arm(owner,provider):
                self.workpose_index+=1
                if self.workpose_index<len(self.initial_arm_waypoints):
                    provider.return_to_contact(self.initial_arm_waypoints[self.workpose_index],provider.peek(now),state,now)
                else:
                    provider.finish_stage_return(now);self.workpose_completed=True
                    self._approach(jaw,provider,now,owner)
            elif provider.stage_return.settle_deadline_reached:raise ValueError('Working pose lacks measured quiet hold')
        elif self.phase=='APPROACH' and getattr(self.channel,'approach_stop',False):
            provider.arm_hold_requested=True;self._phase('BRAKE_ARM',now)
        elif self.phase=='WAIT_ALIGNMENT' and self.channel.alignment is not None and self.channel.alignment.get('approved') is not False:
            self.contact.verify_alignment(self.channel.alignment,now,owner.session,owner.generation,.065,operator_max_age_s=90.)
            if not self._stable_arm(owner,provider) or not self._usable_preshape(state):raise ValueError('Stable usable preshape required for contact')
            self.evidence=copy.deepcopy(self.channel.alignment);jaw.request_local_hold('bottle_pick_alignment_accepted')
            self._phase('WAIT_CLOSE_INTENT',now)
        elif self.phase=='CONTACT' and jaw.last.get('contact_qualified'):
            self.contact_held=True;self.contact_position=self._position(state)
            owner.core.gripper=CarryJaw(jaw,now);self.lift_started=now
            self.source.prompt='Lift the red plastic bottle off the table and hold it steadily.'
            provider.require_policy_after(now);provider.arm_hold_requested=False
            self._phase('LIFT',now)
        elif self.phase in ('LIFT','BRAKE_LIFT','HOLD_LIFT'):
            self.lift_height_m=float(self._position(state)[2]-self.contact_position[2])
            e=getattr(self.channel,'lift_confirmation',None)
            if isinstance(e,dict) and e.get('approved') is False:
                self._setdown(owner,provider,now,'Operator rejected lift/retention')
            elif now-self.lift_started>90_000_000_000:
                self._setdown(owner,provider,now,'Policy lift/confirmation timed out')
            elif self.phase=='LIFT' and self.lift_height_m>=.050:
                self.lift_reached=True;provider.arm_hold_requested=True;self._phase('BRAKE_LIFT',now)
            elif self.phase=='BRAKE_LIFT' and self._stable_arm(owner,provider):
                self._phase('HOLD_LIFT',now)
            elif self.phase=='HOLD_LIFT':
                good=self._stable_arm(owner,provider) and jaw.last.get('contact_qualified') and self.lift_height_m>0
                if good:
                    if self.lift_hold_started is None:self.lift_hold_started=now
                    self.lift_hold_completed=now-self.lift_hold_started>=5_000_000_000
                else:self.lift_hold_started=None;self.lift_hold_completed=False
                if self.lift_hold_completed and self._lift_confirmed(owner,now):
                    self.lift_verified=True;self._setdown(owner,provider,now)
        elif self.phase=='SETDOWN':
            if provider.stage_return.complete and self._stable_arm(owner,provider):
                jaw.start_release(now);self._phase('RELEASE_FORCE',now)
            elif provider.stage_return.settle_deadline_reached:
                raise ValueError('Bottle set-down has not reached stable contact pose')
        else:
            super().tick(owner,provider,now,self.approach_start or policy_start,maximum_policy_s,input_error)
        self.channel.publish(dict(phase=self.phase,session=owner.session,generation=owner.generation,
            observed_at_ns=state['timestamp_ns'],target_id='red_capped_empty_bottle',diameter_m=.065,
            arm_reference=self.arm_reference.tolist() if self.arm_reference is not None else None,
            alignment_needed=self.phase=='WAIT_ALIGNMENT',lift_confirmation_needed=self.phase=='HOLD_LIFT',
            lift_height_m=self.lift_height_m,lift_goal_m=.050,lift_hold_completed=self.lift_hold_completed,
            workpose_index=self.workpose_index,workpose_completed=self.workpose_completed,
            lift_verified=self.lift_verified,abort_reason=self.abort_reason,
            contact_hold_completed=self.contact_held,gripper_reopened=self.released))
        return self.return_requested
    def summary(self):
        value=super().summary()
        value.update(lift_executed=self.lift_reached,lift_verified=self.lift_verified,
            lift_hold_completed=self.lift_hold_completed,lift_height_m=self.lift_height_m,
            completed=bool(value['completed'] and self.lift_verified and self.lift_hold_completed))
        return value
