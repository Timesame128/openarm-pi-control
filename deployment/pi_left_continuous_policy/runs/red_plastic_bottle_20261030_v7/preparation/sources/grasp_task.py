"""One-owner pi approach, locally confirmed contact, release, then return.

Reuses the existing bottle-contact supervisor and persistent jaw controller.
The command/status file I/O stays on a background thread. No device is opened.
"""
import copy
import importlib.util
import json
from pathlib import Path
import sys
import threading
import numpy as np


def contact_mapping(modules):
    from registered_calibration import RegisteredCalibration
    from runtime_scope import canonical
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
        self.output=Path(output);self.status=None;self.alignment=None;self.error=None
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
                path=self.output/'alignment.json'
                if self.alignment is None and path.exists():
                    self.alignment=json.loads(path.read_text())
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
    def _stable_arm(self,owner,provider):
        sample=owner.last_sample
        if sample is None or np.max(np.abs(sample['velocity']))>1e-9:return False
        recent=owner.recent_feedback
        if len(recent)<10:return False
        q=np.array([s['qpos_rad'][:7] for s in recent])
        return bool(np.max(np.abs(q[-1]-sample['q']))<=.002 and np.max(np.ptp(q,axis=0))<=2*25/65535+1e-10)
    def _close_intent(self,provider,owner,now):
        event=provider.last_policy_event
        return bool(event and event.get('session')==owner.session and event.get('generation')==owner.generation
            and event.get('tick_ns',0)>=self.since
            and 0<=now-event.get('observation_ns',0)<=600_000_000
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
