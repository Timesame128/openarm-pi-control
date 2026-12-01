"""Supervised geometric approach -> fresh pi gripper intent -> supported pinch.

No policy arm rows, no lift, no automatic retry. Local alignment is mandatory.
The parent Mission retains the eight-axis watchdog, feedback and progress guards.
"""
import argparse,json,subprocess,sys,time
from pathlib import Path
import numpy as np
from mission_executor import Mission,SoftReturn,atomic,verify_plan
from execution_core import array8
from contact_control import BottleContact,ContactStop
from supported_contract import authorize_task,alignment_gate,contact_intent,supported_passed
from task_profile import PROFILE


class SupportedMission(Mission):
    def __init__(self,args,plan):
        super().__init__(args,plan)
        self.contact_driver=None;self.contact_at=None;self.contact_record=None
        self.contact_release_started=None;self.contact_release_initial_ff=0.
        self.preshape=False;self.finger_contact_scope=False
        self.stats.update(scope='supported_bottle_contact_release_and_return',
            policy_arm_actions_executed=False,lift_authorized=False,lift_executed=False,
            grasp_and_lift_success_verified=False,automatic_retry=False)

    def contact_command(self,state,desired,now,age):
        q=array8(state['qpos_rad']);velocity=array8(state['qvel_rad_s']);torque=array8(state['qtorque_nm'])
        arms_held=bool(np.max(np.abs(q[:7]-self.contact_arm_reference))<=.002
                       and np.max(np.abs(desired[:7]-self.contact_arm_reference))<1e-12)
        decision=self.contact_driver.step(now-self.contact_at,q[7],velocity[7],torque[7],
            float(getattr(self,'last_nominal_nm',np.zeros(8))[7]),
            feedback_age_s=(time.time_ns()-state['timestamp_ns'])/1e9,
            motor_enabled=state['motor_status_codes']==[1]*8,arms_held=arms_held)
        if self.contact_release_started is not None:
            # The force ramp begins only after local contact is qualified and
            # lasts at least1.2s. Body references remain frozen throughout.
            elapsed=now-self.contact_release_started
            decision['feedforward_nm']=-max(0.,abs(self.contact_release_initial_ff)-.05*elapsed)
            decision['phase']='releasing_feedforward'
        self.contact_record=decision
        return decision

    def _tick(self,desired,moving=False):
        result=super()._tick(desired,moving)
        # Internal gain history must follow the actually encoded cap; otherwise
        # releasing contact could jump straight from15 to30 after hidden ramping.
        if self.preshape or self.contact_driver is not None:
            self.gripper_driver.gain.previous_kp=float(self.last_encoded_kp[7])
        return result

    def run(self):
        self.start()
        # Cap only the internal gain selection for the object preshape. The
        # driver's clock is advanced continuously; no stale gain state on exit.
        original=self.gripper_driver.command
        def command(*args):
            gain,arrived=original(*args)
            if self.preshape:return min(gain,15.),False
            return gain,arrived
        self.gripper_driver.command=command
        while time.monotonic()-self.began<8.1:self.tick(self.home)
        self.phase='initialization_outward'
        for index,goal in enumerate(self.knots[1:],1):
            self.follow(self.desired.copy(),goal);self.route.append(goal.copy());self.settle(goal)
            atomic(self.a.output/'progress.json',dict(phase=self.phase,stage=index,total_stages=len(self.knots)-1,
                                                    session=self.session,elapsed_s=time.monotonic()-self.began))
        self.settle(self.knots[-1],minimum=5.,maximum=35.)
        self.stats['initialization_qualified']=True
        self.phase='waiting_contact_alignment';self.generation+=1;self.tick(self.desired)
        needed=dict(session=self.session,generation=self.generation,target_id='red_capped_empty_bottle',
                    diameter_m=.065,actual_raw=self.state['qpos_rad'],reference_raw=self.desired.tolist(),
                    timeout_s=PROFILE['alignment_wait_maximum_s'],lift_authorized=False,
                    instructions='Locally verify bottle between fingers, palm/wrist clear and scene clear; do not touch the enabled arm.')
        atomic(self.a.output/'ALIGNMENT_NEEDED.json',needed)
        deadline=time.monotonic()+PROFILE['alignment_wait_maximum_s'];path=self.a.output/'alignment.json'
        while not path.exists():
            self.tick(self.desired)
            if time.monotonic()>deadline:raise SoftReturn('Local alignment not confirmed within60s')
        evidence=json.loads(path.read_text());alignment_gate(evidence,time.time_ns(),self.session,self.generation)
        self.stats['local_alignment_evidence']=evidence
        self.g.task_finger_contact_authorized=True;self.finger_contact_scope=True
        self.phase='contact_preshape';self.preshape=True
        goal=self.desired.copy();goal[7]=self.g.gripper.motor_for_aperture(.090)
        self.follow(self.desired.copy(),goal);self.settle(goal,minimum=1.,maximum=20.)
        # The same held generation is retained. Local evidence is not restamped.
        self.phase='waiting_policy';self.tick(self.desired)
        self.start_intent_observer()
        seen=set();deadline=time.monotonic()+PROFILE['policy_intent_wait_maximum_s'];decisions=[]
        accepted=None
        while time.monotonic()<deadline:
            self.tick(self.desired)
            for path in sorted((self.a.output/'observations').glob('response_*.json')):
                if path.name in seen:continue
                response=json.loads(path.read_text());sequence=response['sequence']
                request=path.parent/f'request_{sequence}.npz';actions_path=path.parent/f'actions_{sequence}.npy'
                if not request.exists() or not actions_path.exists():continue
                seen.add(path.name)
                with np.load(request,allow_pickle=False) as z:raw=z['raw_motor_rad'].tolist()
                result=contact_intent(response,np.load(actions_path,allow_pickle=False),raw,self.state,
                                      self.contract,self.last_sequence,self.session)
                decisions.append(dict(sequence=sequence,response=response,result=result))
                atomic(self.a.output/'contact_intent_decisions.json',decisions)
                if result['passed']:
                    # Admission and alignment are checked again at the actual
                    # local controller transition, preserving original stamps.
                    alignment_gate(evidence,time.time_ns(),self.session,self.generation)
                    final=contact_intent(response,np.load(actions_path,allow_pickle=False),raw,self.state,
                                         self.contract,self.last_sequence,self.session)
                    if not final['passed']:continue
                    accepted=dict(sequence=sequence,response=response,result=final);break
            if accepted:break
            if self.observer.poll() is not None:break
        if accepted is None:raise SoftReturn('No fresh checkpoint close intent; no forced close')
        self.stats['fresh_policy_close_admitted']=accepted
        self.last_sequence=accepted['sequence']
        # Stop inference; closing is one fixed local transaction, never a stream
        # of repeatedly refreshed commands.
        self.observer.terminate()
        self.phase='supported_contact';self.contact_arm_reference=self.desired[:7].copy()
        self.contact_driver=BottleContact(self.g.gripper,float(self.desired[7]),evidence,time.time_ns(),
            self.session,self.generation,operator_alignment_valid_s=PROFILE['operator_alignment_valid_s'])
        self.contact_at=time.monotonic();qualified=None
        while True:
            self.tick(self.desired)
            if self.contact_record['low_output_hold_qualified']:
                if qualified is None:qualified=time.monotonic()
                if time.monotonic()-qualified>=PROFILE['contact_hold_after_qualified_s']:break
            else:qualified=None
        self.stats['supported_contact_hold_qualified']=dict(decision=self.contact_record,
            final_raw=self.state['qpos_rad'],timestamp_ns=self.state['timestamp_ns'],bottle_supported=True)
        self.release_contact()

    def start_intent_observer(self):
        run=self.a.output/'observations'
        self.observer=subprocess.Popen([sys.executable,str(Path(__file__).with_name('live_observation.py')),
            '--root',str(self.a.root),'--run',str(run),'--plan-run',self.plan['source_plan_run'],
            '--feedback-file',str(self.a.output/'feedback_latest.json'),'--duration','35',
            '--endpoint',self.a.endpoint,'--max-requests','12','--request-period','2',
            '--prompt',self.plan['task_prompt'],'--intent-only'],stdin=subprocess.DEVNULL,
            stdout=(self.a.output/'observer.stdout.log').open('x'),stderr=(self.a.output/'observer.stderr.log').open('x'))

    def release_contact(self):
        self.phase='contact_release'
        if self.contact_driver is not None:
            self.contact_release_started=time.monotonic()
            self.contact_release_initial_ff=float((self.contact_record or {}).get('feedforward_nm',0.))
            while time.monotonic()-self.contact_release_started<abs(self.contact_release_initial_ff)/.05+.10:
                self.tick(self.desired)
            self.contact_driver=None
        # Reopen with the accepted empty-endpoint controller while the arms
        # stay held. Only then restore target collision checks and return.
        self.preshape=False
        goal=self.desired.copy();goal[7]=self.gripper_profile['open_rad']
        self.follow(self.desired.copy(),goal);self.settle(goal,minimum=3.,maximum=25.)
        self.g.task_finger_contact_authorized=False;self.finger_contact_scope=False
        self.stats['contact_released']=True

    def return_home(self):
        self.returning=True
        if self.finger_contact_scope:self.release_contact()
        # route contains only the reviewed approach knots; the gripper was
        # reopened before any arm move. The last home stow is explicit.
        super().return_home()

    def close(self):
        super().close()
        self.stats['passed']=supported_passed(self.stats)
        self.stats['onsite_acceptance_pending']=bool(self.stats['passed'])
        atomic(self.a.output/'summary.json',self.stats)


def main():
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True)
    p.add_argument('--plan',type=Path,required=True);p.add_argument('--authorization',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True);p.add_argument('--endpoint',default='ws://127.0.0.1:18901')
    p.add_argument('--execute',action='store_true');a=p.parse_args()
    if not a.execute:raise ValueError('Explicit execution flag required')
    sys.path.insert(0,str(a.root));sys.path.insert(0,str(a.root/'pi_left_offline_adapter_20261021_v2'))
    plan=json.loads(a.plan.read_text());verify_plan(plan,Path(__file__).parent)
    a.authorization_data=json.loads(a.authorization.read_text());authorize_task(plan,a.authorization_data)
    a.output.mkdir(exist_ok=False);(a.output/'outbox').mkdir()
    mission=SupportedMission(a,plan)
    try:
        try:mission.run()
        except SoftReturn as exc:mission.stats['controlled_return_reason']=str(exc)
        if mission.enabled:mission.return_home()
    except Exception as exc:mission.stats['error']=repr(exc)
    finally:
        try:mission.close()
        except Exception as exc:
            mission.stats['close_error']=repr(exc);mission.stats['passed']=False
            atomic(a.output/'summary.json',mission.stats)
    print(json.dumps(mission.stats),flush=True)
    return 0 if mission.stats['passed'] else 1

if __name__=='__main__':raise SystemExit(main())
