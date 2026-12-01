"""Bounded continuous initialization + one policy step + return; CAN1 only.

The cloud/observer never owns CAN. Software/network failures request a controlled
return; encoder/motor/collision/controller faults use the independent stop path.
"""
import argparse,collections,fcntl,hashlib,json,math,os,select,signal,subprocess,sys,time
from pathlib import Path
import numpy as np
import openarm_can as oa
from execution_core import KP,KD,BUDGET,DEG,VectorGuard,array8,smooth
from deployment_contract import DeploymentContract,canonical_hash,policy_motion_result
from deployment_bridge import DeploymentBridge,progress_axes


class SoftReturn(Exception):pass

def atomic(path,value):
    path=Path(path);tmp=path.with_suffix('.tmp')
    tmp.write_text(json.dumps(value,allow_nan=False));tmp.replace(path)

def verify_plan(plan,source):
    value=dict(plan);claimed=value.pop('plan_sha256')
    if canonical_hash(value)!=claimed:raise ValueError('Deployment plan changed')
    for name,digest in plan['source_code_sha256'].items():
        if hashlib.sha256((Path(source)/name).read_bytes()).hexdigest()!=digest:raise ValueError('Reviewed source changed: '+name)
    for name,digest in plan['source_sha256'].items():
        if hashlib.sha256((Path(plan['source_plan_run'])/name).read_bytes()).hexdigest()!=digest:raise ValueError('Reviewed scene or pose changed')

class Mission:
    def __init__(self,args,plan):
        from deployment_geometry import geometry,Dynamics
        from read_feedback import open_reader,read_snapshot
        self.a=args;self.plan=plan;self.contract=DeploymentContract(**plan['contract']);self.contract.validate()
        self.g=geometry(args.root,plan['source_plan_run']);self.dynamics=Dynamics(args.root,self.g)
        if hashlib.sha256(self.g.mjcf.encode()).hexdigest()!=plan['source_sha256']['combined_scene.xml']:raise ValueError('Compiled scene changed')
        self.read_snapshot=read_snapshot;self.open_reader=open_reader
        self.home=array8(plan['home_raw']);self.knots=np.asarray(plan['staged_targets'],float)
        self.route=[self.home.copy()];self.desired=self.home.copy();self.phase='preparing';self.generation=0
        self.reader=None;self.enabled=False;self.bridge=None;self.lock=None;self.watch=None;self.pipe=None;self.log=None;self.observer=None
        self.last_wire=self.home.copy();self.last_ff=np.zeros(8);self.last_limited=np.zeros(8,bool);self.state=None;self.samples=collections.deque(maxlen=50)
        self.session=args.output.name;self.began=None;self.next_tick=None;self.last_sequence=-1;self.return_requested=False;self.returning=False
        policy_padding=np.r_[np.repeat(1.55*DEG,7),.012]
        low=np.maximum(np.r_[self.g.model.lower,self.g.gripper.closed],np.min(self.knots,axis=0)-policy_padding)
        high=np.minimum(np.r_[self.g.model.upper,self.g.gripper.open],np.max(self.knots,axis=0)+policy_padding)
        self.guard=VectorGuard(self.home,low,high)
        self.stats=dict(passed=False,hardware_control=True,initialization_qualified=False,checkpoint_actions_executed=0,checkpoint_steps_dispatched=0,control_vectors=0,
            right_arm_read=False,right_arm_commanded=False,plan_sha256=plan['plan_sha256'],session=self.session,error=None,return_completed=False)
        def request_return(*_):self.return_requested=True
        signal.signal(signal.SIGTERM,request_return);signal.signal(signal.SIGINT,request_return)
        # The background mission survives an SSH terminal closing.
        signal.signal(signal.SIGHUP,signal.SIG_IGN)

    def context(self):
        return dict(session=self.session,plan_sha256=self.plan['plan_sha256'],source_code_sha256=self.plan['source_code_sha256'],
            contract=self.plan['contract'],initialization_qualified=self.stats['initialization_qualified'],
            expires_at_unix=self.a.authorization_data['expires_at_unix'])

    def start(self):
        self.lock=(self.a.root/'left_arm_commissioning/can1-control.lock').open('a+')
        fcntl.flock(self.lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        self.reader=self.open_reader('can1');arm=self.reader[0]
        arm.set_callback_mode_all(oa.CallbackMode.PARAM);arm.query_param_all(10);time.sleep(.04);arm.recv_all(5000)
        if any(m.get_param(10)!=1 for m in arm.get_arm().get_motors()):raise ValueError('Expected existing MIT modes')
        arm.set_callback_mode_all(oa.CallbackMode.STATE)
        state=self.read_snapshot(self.reader,'can1')
        if state['motor_status_codes']!=[0]*8 or np.max(np.abs(array8(state['qpos_rad'])-self.home))>.003:raise ValueError('Starting disabled pose changed')
        if not self.g.collision(self.g.calibration.arm_q(state['qpos_rad']),state['qpos_rad'][7],self.path_limits())['passed']:raise ValueError('Starting scene blocked')
        r,w=os.pipe();ready_r,ready_w=os.pipe()
        self.watch=subprocess.Popen([sys.executable,str(Path(__file__).with_name('execute_stage.py')),'--watchdog-fd',str(r),'--watchdog-ready-fd',str(ready_w)],
            pass_fds=(r,ready_w),stdout=(self.a.output/'watchdog.stdout.log').open('x'),stderr=(self.a.output/'watchdog.stderr.log').open('x'))
        os.close(r);os.close(ready_w);self.pipe=w
        ready,_,_=select.select([ready_r],[],[],5.)
        if not ready or os.read(ready_r,1)!=b'R':raise RuntimeError('Independent watchdog not ready')
        os.close(ready_r);os.write(self.pipe,b'H')
        preload=self.guard.encode_vector(self.home,self.home,np.zeros(8),np.zeros(8),np.zeros(8),np.zeros(8),0.)
        for i,item in enumerate(preload):arm.get_arm().mit_control_one(i,item['param']);time.sleep(.00025)
        self.log=(self.a.output/'feedback_and_commands.jsonl').open('x',buffering=1)
        self.enabled=True;arm.enable_all();time.sleep(.003)
        self.began=time.monotonic();self.next_tick=self.began;self.state=state;self.phase='gain_ramp'
        atomic(self.a.output/'deployment_context.json',self.context())

    def path_limits(self):
        from deployment_geometry import reviewed_path
        if not hasattr(self,'limits'):self.limits=reviewed_path([self.home,self.home])[1]
        return self.limits

    def tick(self,desired,moving=False):
        desired=array8(desired);state=self.read_snapshot(self.reader,'can1');now=time.monotonic();age=now-self.began
        if age>self.plan['session_maximum_s']:raise RuntimeError('Hard mission time cap')
        os.write(self.pipe,b'H')
        q,v=array8(state['qpos_rad']),array8(state['qvel_rad_s'])
        if not 0<=time.time_ns()-state['timestamp_ns']<=self.contract.feedback_max_age_s*1e9:raise ValueError('Local feedback expired')
        self.guard.feedback_ok(state,desired,True)
        collision=self.g.collision(self.g.calibration.arm_q(q),q[7],self.path_limits())
        if not collision['passed']:raise ValueError('Actual scene clearance violated')
        gravity=self.dynamics.gravity(q)
        if not np.all(np.abs(gravity[:7])<=BUDGET[:7]):raise ValueError('Actual model load exceeds command budget')
        if age<8.:
            ramp=smooth(age/2);alpha=smooth((age-2)/2);bias=alpha*(1-smooth((age-4)/4))
            ff=np.clip(.65*gravity,-np.minimum(BUDGET,2.95),np.minimum(BUDGET,2.95))*alpha;ff[7]=0.
            wire=desired-bias*np.clip(.65*self.dynamics.gravity(self.home),-np.minimum(BUDGET,2.95),np.minimum(BUDGET,2.95))/KP
        else:
            ramp=1.
            if self.bridge is None:
                axes=np.r_[np.max(np.abs(self.knots[:,:7]-self.home[:7]),axis=0)>25/65535/2,False]
                self.bridge=DeploymentBridge(q,self.last_wire,gravity,self.last_ff,age,trim_axes=axes)
                wire=self.last_wire.copy();ff=self.last_ff.copy()
            else:
                axes=np.abs(desired-self.desired)>1e-10
                wire,ff=self.bridge.update(desired,gravity,age,q,axes if moving else np.zeros(8,bool),self.last_limited)
        encoded=self.guard.encode_vector(wire,q,v,KP*ramp,KD*ramp,ff,age)
        if self.bridge is not None:
            # Gravity support within the accepted hold tolerance is not a stall.
            requested=progress_axes(self.bridge.trim_axes,moving,desired,q)
            self.guard.check_progress(encoded,q,desired,age,requested)
        for i,item in enumerate(encoded):self.reader[0].get_arm().mit_control_one(i,item['param']);time.sleep(.00025)
        if not self.reader[0].is_bus_healthy():raise ValueError('CAN send failure')
        self.last_wire=np.array([item['wire_q'] for item in encoded]);self.last_ff=ff.copy();self.last_limited=np.array([item['limited'] for item in encoded])
        self.desired=desired.copy();self.state=state;self.samples.append((age,q.copy()))
        self.stats['control_vectors']+=1
        state.update(owner='openarm_left_runtime',interface='can1',session=self.session,generation=self.generation,phase=self.phase,reference_raw=desired.tolist())
        atomic(self.a.output/'feedback_latest.json',state)
        self.log.write(json.dumps(dict(timestamp_ns=time.time_ns(),age_s=age,phase=self.phase,feedback=state,desired=desired.tolist(),
            wire_raw=self.last_wire.tolist(),ff_nm=ff.tolist(),nominal_nm=[item['nominal'] for item in encoded]))+'\n')
        self.next_tick+=.05;delay=self.next_tick-time.monotonic()
        if delay<-.05:raise ValueError('Control cycle overrun')
        if delay>0:time.sleep(delay)
        if (self.return_requested or (self.a.output/'RETURN').exists() or age>600.) and not self.returning:raise SoftReturn()

    def follow(self,start,goal):
        from deployment_geometry import reviewed_path
        path,_=reviewed_path([start,goal]);duration=path['duration_s'];began=time.monotonic()
        while True:
            elapsed=time.monotonic()-began;u=float(np.clip(elapsed/duration,0,1))
            blend=10*u**3-15*u**4+6*u**5
            self.tick(start+blend*(goal-start),moving=elapsed<duration)
            if elapsed>=duration:break

    def settle(self,goal,minimum=1.5,maximum=20.):
        began=time.monotonic();qualified_since=None
        while time.monotonic()-began<maximum:
            self.tick(goal)
            q=array8(self.state['qpos_rad']);ok=np.max(np.abs(q[:7]-goal[:7]))<=.002 and abs(q[7]-goal[7])<=.01
            recent=[v for t,v in self.samples if t>=time.monotonic()-self.began-1.]
            stable=len(recent)>=10 and np.max(np.ptp(np.asarray(recent)[:,:7],axis=0))<=.1*DEG+1e-10
            if ok and stable:
                if qualified_since is None:qualified_since=time.monotonic()
                if time.monotonic()-qualified_since>=minimum:return
            else:qualified_since=None
        raise ValueError('Endpoint did not reach original position/stability tolerance')

    def observer_start(self):
        args=[sys.executable,str(Path(__file__).with_name('live_observation.py')),'--root',str(self.a.root),'--run',str(self.a.output/'observations'),
            '--duration','45','--endpoint',self.a.endpoint,'--plan-run',self.plan['source_plan_run'],'--max-requests','6','--request-period','2',
            '--feedback-file',str(self.a.output/'feedback_latest.json'),'--deployment-context',str(self.a.output/'deployment_context.json'),
            '--dispatch-directory',str(self.a.output/'outbox')]
        self.observer=subprocess.Popen(args,stdin=subprocess.DEVNULL,stdout=(self.a.output/'observer.stdout.log').open('x'),stderr=(self.a.output/'observer.stderr.log').open('x'))

    def accept(self,proposal):
        value=dict(proposal);digest=value.pop('proposal_sha256')
        if canonical_hash(value)!=digest:raise ValueError('Partial or changed proposal')
        if proposal['plan_sha256']!=self.plan['plan_sha256'] or proposal['source_code_sha256']!=self.plan['source_code_sha256']:raise ValueError('Proposal uses another deployment plan')
        admitted=self.contract.admit(proposal,self.state,time.time_ns(),self.last_sequence,self.session)
        if not admitted['passed']:return False,admitted
        step=proposal['step']
        if not step['passed'] or not step['qualification']['passed'] or step['selected_policy_rows']!=[0] or step['arm_action_scale'] not in (.02,.01,.005):raise ValueError('Unqualified first-action prefix')
        start,goal=array8(step['start_raw']),array8(step['goal_raw'])
        if np.max(np.abs(start-self.desired))>1e-10: return False,dict(reasons=['planning_reference_changed'])
        if np.max(np.abs(start[:7]-array8(self.state['qpos_rad'])[:7]))>.002 or abs(start[7]-self.state['qpos_rad'][7])>.003: return False,dict(reasons=['planning_start_moved'])
        if np.max(np.abs(goal[:7]-start[:7]))>self.contract.policy_arm_step_rad+1e-10 or abs(goal[7]-start[7])>self.contract.policy_gripper_step_rad+1e-10:raise ValueError('Policy step exceeds authorization')
        if not np.any(np.abs(goal-start)>=1.5*25/65535):return False,dict(reasons=['target_below_encoder_motion_resolution'])
        trajectory=step['trajectory'];positions=np.asarray(trajectory['positions'],float)
        if positions.ndim!=2 or positions.shape[1]!=8 or not np.isfinite(positions).all():raise ValueError('Malformed policy path')
        if np.max(np.abs(positions[0]-start))>1e-10 or np.max(np.abs(positions[-1]-goal))>1e-10:raise ValueError('Path endpoints disagree')
        if np.any(positions<np.minimum(start,goal)-1e-9) or np.any(positions>np.maximum(start,goal)+1e-9):raise ValueError('Nonmonotone prefix')
        if max(trajectory['analytic_peak_velocity_rad_s'][:7])>.25*DEG+1e-10 or max(trajectory['analytic_peak_acceleration_rad_s2'][:7])>.25*DEG+1e-10:raise ValueError('Policy path changes speed budget')
        if not self.g.collision(self.g.calibration.arm_q(goal),goal[7],self.path_limits())['passed']:raise ValueError('Final policy endpoint blocked')
        final=self.contract.admit(proposal,self.state,time.time_ns(),self.last_sequence,self.session)
        if not final['passed']:return False,final
        self.last_sequence=proposal['sequence'];self.generation+=1;self.phase='policy_motion'
        before_actual=array8(self.state['qpos_rad']).copy()
        self.bridge.trim_axes[:7]|=np.abs(goal[:7]-self.desired[:7])>25/65535/2
        self.stats['checkpoint_steps_dispatched']+=1
        self.follow(self.desired.copy(),goal);self.settle(goal,minimum=5.)
        self.route.append(goal.copy())
        measured=policy_motion_result(start,goal,before_actual,self.state['qpos_rad'])
        self.stats['checkpoint_motion_qualification']=measured
        if measured['passed']:self.stats['checkpoint_actions_executed']+=1
        self.stats['policy_step']=dict(sequence=proposal['sequence'],arm_action_scale=step['arm_action_scale'],admission=final,
            actual_endpoint_error_deg=np.rad2deg(array8(self.state['qpos_rad'])[:7]-goal[:7]).tolist())
        return True,final

    def run(self):
        self.start()
        while time.monotonic()-self.began<8.1:self.tick(self.home)
        self.phase='initialization_outward'
        for index,goal in enumerate(self.knots[1:],1):
            self.follow(self.desired.copy(),goal);self.settle(goal)
            self.route.append(goal.copy())
            atomic(self.a.output/'progress.json',dict(phase=self.phase,stage=index,total_stages=len(self.knots)-1,session=self.session))
        self.phase='initialization_hold';self.settle(self.knots[-1],minimum=self.plan['candidate_hold_s'],maximum=30.)
        self.stats['initialization_qualified']=True
        atomic(self.a.output/'initialization_qualification.json',dict(passed=True,plan_sha256=self.plan['plan_sha256'],session=self.session,
            actual_raw=self.state['qpos_rad'],timestamp_ns=self.state['timestamp_ns'],maximum_error_deg=float(np.rad2deg(np.max(np.abs(array8(self.state['qpos_rad'])[:7]-self.knots[-1,:7])))),
            scope='Measured arrival and holding in this supervised mission; not yet final return/onsite acceptance'))
        atomic(self.a.output/'deployment_context.json',self.context());self.phase='waiting_policy';self.generation+=1
        # Publish the generation before the observer snapshots the context.
        self.tick(self.desired);self.observer_start();began=time.monotonic();seen=set();decisions=[]
        while time.monotonic()-began<self.plan['policy_window_s']:
            self.tick(self.desired)
            for file in sorted((self.a.output/'outbox').glob('proposal_*.json')):
                if file.name in seen:continue
                seen.add(file.name);proposal=json.loads(file.read_text());accepted,admission=self.accept(proposal)
                decisions.append(dict(path=str(file),accepted=accepted,admission=admission))
                atomic(self.a.output/'dispatch_decisions.json',decisions)
                if accepted:return
            if self.observer.poll() is not None and len(seen)==0:break
        self.stats['policy_not_executed_reason']='No fresh, reachable, qualified prefix within bounded policy window'

    def return_home(self):
        self.returning=True;self.phase='returning_home'
        for goal in reversed(self.route):
            if np.max(np.abs(goal-self.desired))<1e-10:continue
            self.follow(self.desired.copy(),goal)
        self.phase='home_hold';self.settle(self.home,minimum=5.,maximum=25.)
        self.stats['return_completed']=True
        self.stats['return_maximum_error_deg']=float(np.rad2deg(np.max(np.abs(array8(self.state['qpos_rad'])[:7]-self.home[:7]))))

    def close(self):
        if self.enabled and self.reader:
            for _ in range(3):self.reader[0].disable_all();time.sleep(.005)
            state=self.read_snapshot(self.reader,'can1');self.stats['all_left_motors_disabled_after']=state['motor_status_codes']==[0]*8
        if self.pipe is not None:
            if self.stats.get('all_left_motors_disabled_after'):os.write(self.pipe,b'Q')
            os.close(self.pipe)
        if self.watch:self.watch.wait(timeout=4)
        if self.observer and self.observer.poll() is None:
            self.observer.terminate()
            try:self.observer.wait(timeout=8)
            except subprocess.TimeoutExpired:self.observer.kill();self.observer.wait()
        if self.log:self.log.close()
        if self.reader:self.reader[1].close()
        if self.lock:self.lock.close()
        self.stats.update(maximum_nominal_request_nm=self.guard.peak_nominal.tolist(),limited_motor_commands=self.guard.limited)
        self.stats['passed']=bool(self.stats['initialization_qualified'] and self.stats['checkpoint_actions_executed']==1 and self.stats['return_completed'] and self.stats.get('all_left_motors_disabled_after') and not self.stats['error'])
        atomic(self.a.output/'summary.json',self.stats)

def main():
    p=argparse.ArgumentParser();p.add_argument('--root',required=True,type=Path);p.add_argument('--plan',required=True,type=Path)
    p.add_argument('--output',required=True,type=Path);p.add_argument('--authorization',required=True,type=Path);p.add_argument('--endpoint',default='ws://127.0.0.1:18821')
    a=p.parse_args();sys.path.insert(0,str(a.root));sys.path.insert(0,str(a.root/'pi_left_offline_adapter_20261021_v2'))
    plan=json.loads(a.plan.read_text());verify_plan(plan,Path(__file__).parent)
    auth=json.loads(a.authorization.read_text());a.authorization_data=auth
    if auth.get('hardware_execution_authorized') is not True or auth.get('plan_sha256')!=plan['plan_sha256'] or auth.get('operator_present_and_path_clear') is not True or not time.time()<auth.get('expires_at_unix',0)<=time.time()+1200:
        raise ValueError('Fresh concrete supervised authorization required')
    a.output.mkdir(exist_ok=False);(a.output/'outbox').mkdir()
    mission=Mission(a,plan)
    try:
        try:mission.run()
        except SoftReturn:mission.stats['operator_or_deadline_requested_return']=True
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

