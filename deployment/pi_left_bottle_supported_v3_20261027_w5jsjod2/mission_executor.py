"""Bounded continuous initialization + one policy step + return; CAN1 only.

The cloud/observer never owns CAN. Software/network failures request a controlled
return; encoder/motor/collision/controller faults use the independent stop path.
"""
import argparse,collections,fcntl,hashlib,json,math,os,select,signal,subprocess,sys,time
from pathlib import Path
import numpy as np
import openarm_can as oa
from execution_core import KP,KD,BUDGET,DEG,VectorGuard,array8,smooth,actuator_profile
from deployment_contract import DeploymentContract,canonical_hash,policy_motion_result,policy_motion_feasible,verify_return_bridge
from deployment_bridge import DeploymentBridge,progress_axes,reference_motion_axes
from telemetry_writer import TelemetryWriter
from closed_loop_contract import policy_count,envelope_ok,mission_passed
from control_timing import Timing
from native_feedback import NativeFeedback,wait_for_tick
from can_health import CANBusFault,bus_status


class SoftReturn(Exception):pass

def atomic(path,value):
    path=Path(path);tmp=path.with_suffix('.tmp')
    tmp.write_text(json.dumps(value,allow_nan=False));tmp.replace(path)

def verify_plan(plan,source):
    if plan.get('actuator_profile')=='supported_bottle_j1_5p5_j4_4p5_v1':
        from supported_contract import verify_task_plan
        return verify_task_plan(plan,source)
    from gripper_execution import execution_profile,verify_endpoint_scope
    value=dict(plan);claimed=value.pop('plan_sha256')
    if canonical_hash(value)!=claimed:raise ValueError('Deployment plan changed')
    policy_count(plan)
    profile=execution_profile(plan)
    from gripper_control import control_profile,clock_certificate
    integrated=control_profile(plan)
    from joint2_control import control_profile as joint2_profile,goal_in_scope as j2_goal_ok
    if joint2_profile(plan) is not None:
        required={'joint2_control.py','j2_bridge.py','j2_contract.py','j2_progress.py'}
        if not required.issubset(plan['source_code_sha256']):raise ValueError('J2 sources not bound')
        if 'endpoint_tube.py' not in plan['source_code_sha256'] or not plan.get('endpoint_tube'):raise ValueError('Current endpoint tube required')
        tube=dict(plan['endpoint_tube']);tube_hash=tube.pop('tube_sha256')
        if canonical_hash(tube)!=tube_hash or not np.array_equal(tube['anchor_raw'],plan['staged_targets'][-1]):raise ValueError('Initial endpoint tube changed')
        if plan.get('actuator_profile') not in ('supervised_j4_3p5nm_j2_1p5nm_v1','supported_bottle_j1_5p5_j4_4p5_v1'):raise ValueError('J2 budget profile required')
        if any(not j2_goal_ok(plan,q) for q in plan['staged_targets']+plan['initial_return_route']):raise ValueError('J2 reference left qualified local scope')
    if profile is not None:
        if plan.get('gripper_geometry_mode')=='official_motor_joints':raise ValueError('Endpoint mode needs measured mapping')
        verify_endpoint_scope(plan)
        required={'gripper_execution.py','endpoint_path.py','mission_executor.py','policy_step.py','execution_core.py',
            'deployment_geometry.py','deployment_consumer.py','deployment_contract.py','closed_loop_contract.py','live_observation.py'}
        if not required.issubset(plan['source_code_sha256']):raise ValueError('Endpoint runtime sources are not bound')
    if integrated is not None:
        required={'gripper_control.py','gripper_arrival.py','compliant_gain.py','progress_clock.py','qualified_hold.py'}
        if not required.issubset(plan['source_code_sha256']):raise ValueError('Integrated gripper sources not bound')
        for item in plan['gripper_scope_qualification']['paths'].values():
            if item['qualification'].get('governed_reference')!=clock_certificate(item['trajectory']):
                raise ValueError('Missing shared-clock path qualification')
    if plan.get('gripper_geometry_mode')=='official_motor_joints' and not (plan.get('return_only') is True and plan.get('maximum_policy_steps')==0):
        raise ValueError('Official raw finger geometry is restricted to return-only plans')
    if 'actuator_profile' in plan:
        budget,stop=actuator_profile(plan['actuator_profile'])
        if not np.array_equal(plan.get('command_budget_nm'),budget) or not np.array_equal(plan.get('feedback_stop_nm'),stop):
            raise ValueError('Reviewed actuator profile and declared limits disagree')
    for name,digest in plan['source_code_sha256'].items():
        if hashlib.sha256((Path(source)/name).read_bytes()).hexdigest()!=digest:raise ValueError('Reviewed source changed: '+name)
    for name,digest in plan['source_sha256'].items():
        if hashlib.sha256((Path(plan['source_plan_run'])/name).read_bytes()).hexdigest()!=digest:raise ValueError('Reviewed scene or pose changed')

class Mission:
    def __init__(self,args,plan):
        from deployment_geometry import geometry,Dynamics
        from read_feedback import open_reader,read_snapshot
        self.a=args;self.plan=plan;self.contract=DeploymentContract(**plan['contract']);self.contract.validate()
        from gripper_execution import execution_profile,bind_mapping
        self.gripper_profile=execution_profile(plan)
        from gripper_control import control_profile,IntegratedGripper
        self.gripper_driver=IntegratedGripper(plan) if control_profile(plan) is not None else None
        self.endpoint_tube=plan.get('endpoint_tube')
        self.g=geometry(args.root,plan['source_plan_run'],official_finger_geometry=plan.get('gripper_geometry_mode')=='official_motor_joints');self.dynamics=Dynamics(args.root,self.g)
        if self.gripper_profile is not None:bind_mapping(self.gripper_profile,self.g.gripper)
        if self.endpoint_tube is not None:
            from endpoint_tube import validate
            from deployment_geometry import reviewed_path
            validate(self.g,self.endpoint_tube,self.gripper_profile,reviewed_path([plan['home_raw']]*2,gripper_execution=self.gripper_profile)[1])
        if hashlib.sha256(self.g.mjcf.encode()).hexdigest()!=plan['source_sha256']['combined_scene.xml']:raise ValueError('Compiled scene changed')
        self.read_snapshot=read_snapshot;self.open_reader=open_reader
        self.home=array8(plan['home_raw']);self.knots=np.asarray(plan['staged_targets'],float)
        self.return_target=array8(plan.get('return_home_raw',plan['home_raw']))
        self.route=[array8(q).copy() for q in plan.get('initial_return_route',[plan['home_raw']])]
        self.desired=self.home.copy();self.phase='preparing';self.generation=0
        self.reader=None;self.enabled=False;self.bridge=None;self.lock=None;self.watch=None;self.pipe=None;self.recorder=None;self.observer=None
        self.feedback=None
        from joint2_control import control_profile as joint2_profile,Joint2Driver
        self.joint2_driver=Joint2Driver(self.home,plan['joint2_origin_raw']) if joint2_profile(plan) is not None else None
        self.last_wire=self.home.copy();self.last_ff=np.zeros(8);self.last_limited=np.zeros(8,bool);self.state=None;self.samples=collections.deque(maxlen=50)
        self.session=args.output.name;self.began=None;self.next_tick=None;self.last_sequence=-1;self.return_requested=False;self.returning=False
        self.timing=Timing()
        policy_padding=np.r_[np.repeat(1.55*DEG,7),.012]
        all_reviewed=np.vstack((self.knots,np.asarray(self.route)))
        low=np.maximum(np.r_[self.g.model.lower,self.g.gripper.closed],np.min(all_reviewed,axis=0)-policy_padding)
        high=np.minimum(np.r_[self.g.model.upper,self.g.gripper.open],np.max(all_reviewed,axis=0)+policy_padding)
        if self.gripper_profile is not None:
            low[7]=self.gripper_profile['closed_rad'];high[7]=self.gripper_profile['open_rad']
        self.guard=VectorGuard(self.home,low,high,profile=plan.get('actuator_profile','commissioning_2nm'),gripper_execution=self.gripper_profile)
        if self.joint2_driver is not None:
            from j2_contract import PARAMETERS as j2_bounds
            self.guard.lower[1]=max(self.guard.lower[1],plan['joint2_origin_raw']-j2_bounds['actual_envelope_rad'])
            self.guard.upper[1]=min(self.guard.upper[1],plan['joint2_origin_raw']+j2_bounds['actual_envelope_rad'])
        self.stats=dict(passed=False,hardware_control=True,initialization_qualified=False,checkpoint_actions_executed=0,checkpoint_steps_dispatched=0,control_vectors=0,
            right_arm_read=False,right_arm_commanded=False,plan_sha256=plan['plan_sha256'],session=self.session,error=None,return_completed=False,
            actuator_profile=self.guard.profile,command_budget_nm=self.guard.budget.tolist(),feedback_stop_nm=self.guard.feedback_stop.tolist())
        def request_return(*_):self.return_requested=True
        signal.signal(signal.SIGTERM,request_return);signal.signal(signal.SIGINT,request_return)
        # The background mission survives an SSH terminal closing.
        signal.signal(signal.SIGHUP,signal.SIG_IGN)

    def context(self):
        from gripper_execution import execution_profile
        route=getattr(self,'policy_return_route',self.route)
        value=dict(session=self.session,plan_sha256=self.plan['plan_sha256'],source_code_sha256=self.plan['source_code_sha256'],
            contract=self.plan['contract'],initialization_qualified=self.stats['initialization_qualified'],
            policy_anchor_raw=self.knots[-1].tolist(),maximum_policy_steps=policy_count(self.plan),
            gripper_execution=execution_profile(self.plan),policy_window_s=self.plan.get('policy_window_s',120.),
            return_predecessor_raw=route[-2].tolist() if len(route)>=2 else self.return_target.tolist(),
            expires_at_unix=self.a.authorization_data['expires_at_unix'])
        if self.plan.get('gripper_control') is not None:value['gripper_control']=self.plan['gripper_control']
        if self.plan.get('joint2_control') is not None:
            value.update(joint2_control=self.plan['joint2_control'],joint2_reference_anchor_raw=self.plan['joint2_reference_anchor_raw'])
        if getattr(self,'endpoint_tube',None) is not None:value['endpoint_tube']=self.endpoint_tube
        return value

    def start(self):
        from live_observation import load_observation_model
        _,_,observer_model=load_observation_model(self.a.root,self.plan['source_plan_run'])
        self.stats['observer_preflight']=dict(passed=True,geometry_path=str(observer_model),
            geometry_sha256=hashlib.sha256(observer_model.read_bytes()).hexdigest(),completed_before_motor_enable=True)
        self.timing.begin_control()
        self.lock=(self.a.root/'left_arm_commissioning/can1-control.lock').open('a+')
        fcntl.flock(self.lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        self.reader=self.open_reader('can1');arm=self.reader[0]
        arm.set_callback_mode_all(oa.CallbackMode.PARAM);arm.query_param_all(10);time.sleep(.04);arm.recv_all(5000)
        if any(m.get_param(10)!=1 for m in arm.get_arm().get_motors()):raise ValueError('Expected existing MIT modes')
        arm.set_callback_mode_all(oa.CallbackMode.STATE)
        state=self.read_snapshot(self.reader,'can1')
        if state['motor_status_codes']!=[0]*8 or np.max(np.abs(array8(state['qpos_rad'])-self.home))>.003:raise ValueError('Starting disabled pose changed')
        if not self.g.collision(self.g.calibration.arm_q(state['qpos_rad']),state['qpos_rad'][7],self.path_limits())['passed']:raise ValueError('Starting scene blocked')
        self.feedback=NativeFeedback(self.reader,use_control_replies=True)
        r,w=os.pipe();ready_r,ready_w=os.pipe()
        self.watch=subprocess.Popen([sys.executable,str(Path(__file__).with_name('execute_stage.py')),'--watchdog-fd',str(r),'--watchdog-ready-fd',str(ready_w)],
            pass_fds=(r,ready_w),stdout=(self.a.output/'watchdog.stdout.log').open('x'),stderr=(self.a.output/'watchdog.stderr.log').open('x'))
        os.close(r);os.close(ready_w);self.pipe=w
        ready,_,_=select.select([ready_r],[],[],5.)
        if not ready or os.read(ready_r,1)!=b'R':raise RuntimeError('Independent watchdog not ready')
        os.close(ready_r);os.write(self.pipe,b'H')
        preload=self.guard.encode_vector(self.home,self.home,np.zeros(8),np.zeros(8),np.zeros(8),np.zeros(8),0.)
        for i,item in enumerate(preload):arm.get_arm().mit_control_one(i,item['param']);time.sleep(.00025)
        self.recorder=TelemetryWriter(self.a.output)
        self.enabled=True;arm.enable_all();time.sleep(.003)
        self.began=time.monotonic();self.next_tick=self.began;self.state=state;self.phase='gain_ramp'
        atomic(self.a.output/'deployment_context.json',self.context())

    def path_limits(self):
        from deployment_geometry import reviewed_path
        if not hasattr(self,'limits'):self.limits=reviewed_path([self.home,self.home],gripper_execution=self.gripper_profile)[1]
        return self.limits

    def tick(self,desired,moving=False):
        self.timing.begin()
        try:return self._tick(desired,moving)
        except Exception as exc:
            self.stats['timing_at_stop']=self.timing.record()
            if self.reader is not None:
                self.stats['bus_status_at_stop']=bus_status(self.reader[0])
                if isinstance(exc,CANBusFault):self.stats['can_fault_phase']=exc.phase
            raise

    def _tick(self,desired,moving=False):
        desired=array8(desired)
        if self.stats['control_vectors']==0:
            queried_ns=time.time_ns();state=self.read_snapshot(self.reader,'can1')
            self.feedback.seed(state,queried_ns);state=self.feedback.latest()
        else:state=self.feedback.latest()
        now=time.monotonic();age=now-self.began
        if getattr(self,'gripper_profile',None) is not None and not self.returning:
            if time.time()>=self.a.authorization_data['expires_at_unix']:raise SoftReturn('Endpoint authorization expired; return requested')
            if self.phase=='policy_motion' and now>self.policy_motion_deadline:raise SoftReturn('Endpoint transaction deadline; return requested')
        self.timing.mark('feedback')
        if age>self.plan['session_maximum_s']:raise RuntimeError('Hard mission time cap')
        os.write(self.pipe,b'H')
        q,v=array8(state['qpos_rad']),array8(state['qvel_rad_s'])
        contact=None
        if getattr(self,'contact_driver',None) is not None:
            contact=self.contact_command(state,desired,now,age)
            desired=desired.copy();desired[7]=contact['position_rad']
        if not 0<=time.time_ns()-state['timestamp_ns']<=self.contract.feedback_max_age_s*1e9:raise ValueError('Local feedback expired')
        self.guard.feedback_ok(state,desired,True)
        joint2=getattr(self,'joint2_driver',None)
        if joint2 is not None:joint2.feedback_ok(state,desired)
        collision=self.g.collision(self.g.calibration.arm_q(q),q[7],self.path_limits())
        self.timing.mark('feedback_checks_and_collision')
        if not collision['passed']:raise ValueError('Actual scene clearance violated')
        gravity=self.dynamics.gravity(q)
        self.timing.mark('gravity')
        model_budget=self.guard.budget if self.plan.get('actuator_profile')=='supported_bottle_j1_5p5_j4_4p5_v1' else BUDGET
        if not np.all(np.abs(gravity[:7])<=model_budget[:7]):raise ValueError('Actual model load exceeds command budget')
        if joint2 is not None and abs(gravity[1])>.85*self.guard.budget[1]:raise ValueError('Actual J2 model load exceeds reviewed ceiling')
        if age<8.:
            ramp=smooth(age/2);alpha=smooth((age-2)/2);bias=alpha*(1-smooth((age-4)/4))
            ff=np.clip(.65*gravity,-np.minimum(BUDGET,2.95),np.minimum(BUDGET,2.95))*alpha;ff[7]=0.
            wire=desired-bias*np.clip(.65*self.dynamics.gravity(self.home),-np.minimum(BUDGET,2.95),np.minimum(BUDGET,2.95))/KP
        else:
            ramp=1.
            if self.bridge is None:
                axes=np.r_[np.max(np.abs(self.knots[:,:7]-self.home[:7]),axis=0)>25/65535/2,False]
                self.bridge=DeploymentBridge(q,self.last_wire,gravity,self.last_ff,age,trim_axes=axes)
                if self.plan.get('actuator_profile')=='supported_bottle_j1_5p5_j4_4p5_v1':self.bridge.trim_cap[0]=.8*DEG
                if joint2 is not None:self.bridge.trim_axes[1]=False
                wire=self.last_wire.copy();ff=self.last_ff.copy()
            else:
                axes=np.abs(desired-self.desired)>1e-10
                wire,ff=self.bridge.update(desired,gravity,age,q,axes&np.asarray(moving,bool),self.last_limited)
        self.timing.mark('bridge')
        j2_direction=0.
        if joint2 is not None:
            wire[1],j2_direction=joint2.command(desired,q,age,self.last_limited);ff[1]=0.
        driver=getattr(self,'gripper_driver',None);arrived=False;gains=KP*ramp;damping=KD*ramp
        if driver is not None:
            recent=[value[7] for stamp,value in self.samples if stamp>=age-1.]
            gains[7],arrived=driver.command(float(desired[7]),float(q[7]),float(v[7]),age,recent)
            damping[7]=.1;wire[7]=desired[7];ff[7]=0.
        if contact is not None:
            wire[7]=contact['position_rad'];gains[7]=contact['kp'];damping[7]=contact['kd'];ff[7]=contact['feedforward_nm'];arrived=False
        encoded=self.guard.encode_vector(wire,q,v,gains,damping,ff,age)
        if driver is not None:driver.limited=bool(encoded[7]['effort_limited'] or driver.gain.last['gain_budget_limited'])
        if joint2 is not None:joint2.check_progress(encoded[1],q,desired,age,j2_direction)
        if self.bridge is not None or driver is not None:
            # Gravity support within the accepted hold tolerance is not a stall.
            requested=progress_axes(self.bridge.trim_axes if self.bridge is not None else np.zeros(8,bool),moving,desired,q)
            if joint2 is not None:requested[1]=False
            direction=np.where(np.asarray(moving,bool),np.sign(desired-self.desired),0.)
            try:
                if driver is None:self.guard.check_progress(encoded,q,desired,age,requested,direction)
                else:self.guard.check_progress(encoded,q,desired,age,requested,direction,qualified_gripper_hold=arrived)
            except Exception:
                self.stats['progress_at_stop']=dict(feedback=state,desired_raw=desired.tolist(),
                    nominal_nm=[item['nominal'] for item in encoded],requested_axes=requested.tolist(),
                    planned_motion_axes=np.broadcast_to(np.asarray(moving,bool),(8,)).tolist(),direction=direction.tolist())
                raise
        # Validate freshness immediately before the nonblocking CAN burst. The
        # kernel serializes the eight frames; per-frame sleeps add scheduling
        # points without changing the configured bus rate or command frequency.
        self.feedback.before_control()
        if not 0<=time.time_ns()-state['timestamp_ns']<=self.contract.feedback_max_age_s*1e9:
            raise ValueError('Local feedback expired before transmit')
        self.timing.mark('encode_and_checks')
        for i,item in enumerate(encoded):self.reader[0].get_arm().mit_control_one(i,item['param'])
        self.feedback.control_sent()
        self.timing.mark('send')
        self.last_wire=np.array([item['wire_q'] for item in encoded]);self.last_ff=ff.copy();self.last_limited=np.array([item['limited'] for item in encoded])
        self.last_nominal_nm=np.array([item['nominal'] for item in encoded])
        self.last_encoded_kp=np.array([item['kp'] for item in encoded])
        self.desired=desired.copy();self.state=state;self.samples.append((age,q.copy()))
        self.stats['control_vectors']+=1
        state.update(owner='openarm_left_runtime',interface='can1',session=self.session,generation=self.generation,phase=self.phase,reference_raw=desired.tolist())
        self.recorder.submit(dict(timestamp_ns=time.time_ns(),age_s=age,phase=self.phase,feedback=state,desired=desired.tolist(),
            wire_raw=self.last_wire.tolist(),ff_nm=ff.tolist(),nominal_nm=[item['nominal'] for item in encoded],
            trim_rad=self.bridge.trim.tolist() if self.bridge is not None else [0.]*8,timing=self.timing.record(),
            integrated_gripper=driver.last if driver is not None else None,contact_supervision=contact))
        self.next_tick+=.05;delay=self.next_tick-time.monotonic()
        if delay<-.05:raise ValueError('Control cycle overrun')
        if delay>0:
            def publish(state):
                self.guard.feedback_ok(state,self.desired,True)
                if joint2 is not None:joint2.feedback_ok(state,self.desired)
                state.update(owner='openarm_left_runtime',interface='can1',session=self.session,generation=self.generation,phase=self.phase,reference_raw=self.desired.tolist())
                self.state=state;self.recorder.publish_feedback(state)
            wait_for_tick(self.next_tick,self.feedback,publish,self.state['timestamp_ns'])
        if (self.return_requested or (self.a.output/'RETURN').exists() or age>self.plan.get('outward_soft_deadline_s',600.)) and not self.returning:raise SoftReturn()

    def follow(self,start,goal):
        from deployment_geometry import reviewed_path
        from gripper_execution import execution_profile,reference_at
        profile=execution_profile(self.plan)
        path,_=reviewed_path([start,goal],gripper_execution=profile);duration=path['duration_s'];began=time.monotonic()
        driver=getattr(self,'gripper_driver',None)
        if driver is not None:driver.begin(array8(self.state['qpos_rad']),start,goal,path,began)
        if self.bridge is not None:self.bridge.begin_motion(goal-start)
        try:
            while True:
                now=time.monotonic();elapsed=now-began
                if driver is not None:
                    virtual=driver.advance(now,start,goal,self.desired,array8(self.state['qpos_rad']))
                    if virtual is not None:elapsed=virtual
                desired=reference_at(start,goal,elapsed,duration)
                self.tick(desired,moving=reference_motion_axes(goal,desired,start)&(elapsed<duration))
                if elapsed>=duration:break
        finally:
            if driver is not None:driver.end_follow()
            if self.bridge is not None:self.bridge.end_motion()

    def settle(self,goal,minimum=1.5,maximum=None,motion_check=None):
        if maximum is None:maximum=float(self.plan['stage_settle_timeout_s'])
        if not 0<minimum<=maximum<=60.:raise ValueError('Invalid bounded settling window')
        began=time.monotonic();qualified_since=None
        while time.monotonic()-began<maximum:
            self.tick(goal)
            q=array8(self.state['qpos_rad']);ok=np.max(np.abs(q[:7]-goal[:7]))<=.002 and abs(q[7]-goal[7])<=.01
            if motion_check is not None:
                start,before=motion_check
                ok=ok and policy_motion_result(start,goal,before,q)['passed']
            recent=[v for t,v in self.samples if t>=time.monotonic()-self.began-1.]
            stable=len(recent)>=10 and np.max(np.ptp(np.asarray(recent)[:,:7],axis=0))<=.1*DEG+1e-10
            if getattr(self,'joint2_driver',None) is not None:stable=stable and self.joint2_driver.stable(goal,self.state,recent)
            from gripper_execution import execution_profile,endpoint_stable
            profile=execution_profile(self.plan)
            if profile is not None:
                stable=stable and endpoint_stable(recent,profile) and abs(self.state['qvel_rad_s'][7])<=profile['stable_speed_rad_s']
            if ok and stable:
                if qualified_since is None:qualified_since=time.monotonic()
                if time.monotonic()-qualified_since>=minimum:
                    if getattr(self,'gripper_driver',None) is not None:self.gripper_driver.finish_settle()
                    return
            else:qualified_since=None
        if self.returning:raise ValueError('Return endpoint did not reach original position/stability tolerance')
        raise SoftReturn('Endpoint did not reach original position/stability tolerance; controlled return requested')

    def observer_start(self):
        rolling=policy_count(self.plan)>1
        duration=str(self.plan['policy_window_s']+5) if getattr(self,'gripper_profile',None) is not None else '125' if rolling else '45'
        args=[sys.executable,str(Path(__file__).with_name('live_observation.py')),'--root',str(self.a.root),'--run',str(self.a.output/'observations'),
            '--duration',duration,'--endpoint',self.a.endpoint,'--plan-run',self.plan['source_plan_run'],
            '--max-requests',str(6*policy_count(self.plan)),'--request-period','2',
            '--feedback-file',str(self.a.output/'feedback_latest.json'),'--deployment-context',str(self.a.output/'deployment_context.json'),
            '--dispatch-directory',str(self.a.output/'outbox')]
        self.observer=subprocess.Popen(args,stdin=subprocess.DEVNULL,stdout=(self.a.output/'observer.stdout.log').open('x'),stderr=(self.a.output/'observer.stderr.log').open('x'))

    def accept(self,proposal):
        from gripper_execution import execution_profile,goal_in_scope,verify_intent,validate_policy_trajectory
        profile=execution_profile(self.plan)
        value=dict(proposal);digest=value.pop('proposal_sha256')
        if canonical_hash(value)!=digest:raise ValueError('Partial or changed proposal')
        if proposal['plan_sha256']!=self.plan['plan_sha256'] or proposal['source_code_sha256']!=self.plan['source_code_sha256']:raise ValueError('Proposal uses another deployment plan')
        admitted=self.contract.admit(proposal,self.state,time.time_ns(),self.last_sequence,self.session)
        if not admitted['passed']:return False,admitted
        step=proposal['step']
        if not step['passed'] or not step['qualification']['passed'] or step['selected_policy_rows']!=[0] or step['arm_action_scale'] not in (.02,.01,.005):raise ValueError('Unqualified first-action prefix')
        start,goal=array8(step['start_raw']),array8(step['goal_raw'])
        if np.max(np.abs(start-self.desired))>1e-10: return False,dict(reasons=['planning_reference_changed'])
        from joint2_control import planning_start_ok,goal_in_scope as j2_goal_ok
        recent=[v for t,v in self.samples if t>=time.monotonic()-self.began-1.] if hasattr(self,'samples') and getattr(self,'began',None) is not None else []
        if not planning_start_ok(self.plan,start,self.state,recent):return False,dict(reasons=['planning_start_moved'])
        if not j2_goal_ok(self.plan,goal):return False,dict(reasons=['outside_qualified_j2_reference_scope'])
        if np.max(np.abs(goal[:7]-start[:7]))>self.contract.policy_arm_step_rad+1e-10 or not goal_in_scope(start[7],goal[7],profile,self.contract.policy_gripper_step_rad):raise ValueError('Policy step exceeds authorization')
        if profile is not None:verify_intent(step.get('gripper_intent',{}),start[7],goal[7],profile)
        elif step.get('gripper_intent') is not None:raise ValueError('Endpoint intent cannot use legacy micro authorization')
        if 'staged_targets' in self.plan and not envelope_ok(self.plan,goal,self.contract):
            return False,dict(reasons=['outside_fixed_initialization_envelope'])
        if self.stats['checkpoint_steps_dispatched']>=policy_count(self.plan):
            return False,dict(reasons=['reviewed_policy_count_exhausted'])
        if not np.any(np.abs(goal-start)>=1.5*25/65535):return False,dict(reasons=['target_below_encoder_motion_resolution'])
        if not policy_motion_feasible(start,goal,self.state['qpos_rad'])['passed']:
            return False,dict(reasons=['target_cannot_verify_motion_from_actual_start'])
        trajectory=step['trajectory'];positions=np.asarray(trajectory['positions'],float)
        if self.plan.get('gripper_control') is not None:
            from gripper_control import clock_certificate
            if step['qualification'].get('governed_reference')!=clock_certificate(trajectory):
                raise ValueError('Policy shared-clock proof changed')
        tube_hash=step['qualification'].get('endpoint_tube_sha256')
        if tube_hash is not None and tube_hash!=getattr(self,'endpoint_tube',{}).get('tube_sha256'):
            raise ValueError('Policy uses endpoint tube from another hold')
        if profile is not None:validate_policy_trajectory(trajectory,start,goal,profile)
        if positions.ndim!=2 or positions.shape[1]!=8 or not np.isfinite(positions).all():raise ValueError('Malformed policy path')
        if np.max(np.abs(positions[0]-start))>1e-10 or np.max(np.abs(positions[-1]-goal))>1e-10:raise ValueError('Path endpoints disagree')
        if np.any(positions<np.minimum(start,goal)-1e-9) or np.any(positions>np.maximum(start,goal)+1e-9):raise ValueError('Nonmonotone prefix')
        if max(trajectory['analytic_peak_velocity_rad_s'][:7])>.25*DEG+1e-10 or max(trajectory['analytic_peak_acceleration_rad_s2'][:7])>.25*DEG+1e-10:raise ValueError('Policy path changes speed budget')
        if not self.g.collision(self.g.calibration.arm_q(goal),goal[7],self.path_limits())['passed']:raise ValueError('Final policy endpoint blocked')
        final=self.contract.admit(proposal,self.state,time.time_ns(),self.last_sequence,self.session)
        if not final['passed']:return False,final
        self.last_sequence=proposal['sequence'];self.generation+=1;self.phase='policy_motion'
        if profile is not None:
            maximum=self.gripper_profile['maximum_motion_s'] if self.plan.get('gripper_control') is not None else trajectory['duration_s']
            self.policy_motion_deadline=time.monotonic()+maximum+self.plan['stage_settle_timeout_s']
            self.stats.setdefault('gripper_transactions',[]).append(dict(intent=step['gripper_intent'],
                original_observation_ns=proposal['observation_ns'],admission=final,
                duration_s=trajectory['duration_s'],maximum_settle_s=self.plan['stage_settle_timeout_s'],
                completed=False,feedback_rebased=False))
        self.active_policy_proposal_sha256=digest
        before_actual=array8(self.state['qpos_rad']).copy()
        self.bridge.trim_axes[:7]|=np.abs(goal[:7]-self.desired[:7])>25/65535/2
        if getattr(self,'joint2_driver',None) is not None:self.bridge.trim_axes[1]=False
        self.stats['checkpoint_steps_dispatched']+=1
        active=np.abs(goal-start)>=1.5*25/65535
        old_deadband=self.bridge.trim_deadband_rad.copy()
        self.bridge.trim_deadband_rad[:7]=np.where(active[:7],25/65535/2,old_deadband[:7])
        try:
            self.follow(self.desired.copy(),goal)
            self.settle(goal,minimum=5.,motion_check=(start,before_actual))
        finally:
            self.bridge.trim_deadband_rad[:]=old_deadband
        self.route.append(goal.copy())
        if profile is not None:self.stats['gripper_transactions'][-1]['completed']=True
        measured=policy_motion_result(start,goal,before_actual,self.state['qpos_rad'])
        self.stats['checkpoint_motion_qualification']=measured
        if measured['passed']:self.stats['checkpoint_actions_executed']+=1
        self.stats['policy_step']=dict(sequence=proposal['sequence'],arm_action_scale=step['arm_action_scale'],admission=final,
            actual_endpoint_error_deg=np.rad2deg(array8(self.state['qpos_rad'])[:7]-goal[:7]).tolist())
        self.stats.setdefault('policy_history',[]).append(dict(self.stats['policy_step'],
            proposal_sha256=digest,generation=proposal['generation'],observation_ns=proposal['observation_ns'],
            start_raw=start.tolist(),goal_raw=goal.tolist(),motion_qualification=measured))
        return True,final

    def ready_next_cycle(self):
        """Only resume observations after measured motion and a qualified exit."""
        if not self.stats['checkpoint_motion_qualification']['passed']:
            raise SoftReturn('Measured policy direction/amplitude failed; no further policy steps')
        path=self.a.output/'outbox'/('return_bridge_'+str(self.last_sequence)+'.json')
        try:
            verify_return_bridge(json.loads(path.read_text()),self.plan,self.session,
                self.active_policy_proposal_sha256,self.desired,self.policy_return_route[-2])
        except Exception as exc:
            raise SoftReturn('No qualified direct exit before next cycle: '+repr(exc))
        if getattr(self,'endpoint_tube',None) is not None:
            from endpoint_tube import verify_next
            path=self.a.output/'outbox'/('endpoint_tube_'+str(self.last_sequence)+'.json')
            try:self.endpoint_tube=verify_next(self.g,json.loads(path.read_text()),self.plan,self.session,
                self.active_policy_proposal_sha256,self.desired,self.gripper_profile,self.path_limits())
            except Exception as exc:raise SoftReturn('No qualified gripper sweep for next cycle: '+repr(exc))
            atomic(self.a.output/'deployment_context.json',self.context())
        self.phase='waiting_policy';self.generation+=1
        self.tick(self.desired)

    def run(self):
        self.start()
        while time.monotonic()-self.began<8.1:self.tick(self.home)
        self.phase='initialization_outward'
        for index,goal in enumerate(self.knots[1:],1):
            self.follow(self.desired.copy(),goal);self.settle(goal)
            self.route.append(goal.copy())
            atomic(self.a.output/'progress.json',dict(phase=self.phase,stage=index,total_stages=len(self.knots)-1,session=self.session))
        self.phase='initialization_hold';self.settle(self.knots[-1],minimum=self.plan['candidate_hold_s'],
            maximum=self.plan['stage_settle_timeout_s']+self.plan['candidate_hold_s'])
        self.stats['initialization_qualified']=True
        atomic(self.a.output/'initialization_qualification.json',dict(passed=True,plan_sha256=self.plan['plan_sha256'],session=self.session,
            actual_raw=self.state['qpos_rad'],timestamp_ns=self.state['timestamp_ns'],maximum_error_deg=float(np.rad2deg(np.max(np.abs(array8(self.state['qpos_rad'])[:7]-self.knots[-1,:7])))),
            scope='Measured arrival and holding in this supervised mission; not yet final return/onsite acceptance'))
        self.policy_return_route=[q.copy() for q in self.route]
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
                if accepted:
                    if self.stats['checkpoint_steps_dispatched']>=policy_count(self.plan):return
                    self.ready_next_cycle()
                    # Other files were created under the previous hold generation.
                    break
            if self.observer.poll() is not None:break
        self.stats['policy_not_executed_reason']='Reviewed policy count not reached within bounded live-observation window'

    def return_home(self):
        self.returning=True;self.phase='returning_home'
        goals=list(reversed(self.route))
        if self.stats.get('policy_step') and len(self.route)>=3:
            fixed=getattr(self,'policy_return_route',None)
            predecessor=fixed[-2] if fixed is not None else self.route[-3]
            path=self.a.output/'outbox'/('return_bridge_'+str(self.stats['policy_step']['sequence'])+'.json')
            if path.exists():
                try:
                    bridge=json.loads(path.read_text())
                    verify_return_bridge(bridge,self.plan,self.session,self.active_policy_proposal_sha256,self.desired,predecessor)
                    # The prequalified bridge joins the previous initialization
                    # knot directly, avoiding a tiny reversal to the anchor.
                    goals=list(reversed(fixed[:-1])) if fixed is not None else goals[2:]
                    self.stats['return_bridge_used']=True
                except Exception as exc:self.stats['return_bridge_rejection']=repr(exc)
        for goal in goals:
            if np.max(np.abs(goal-self.desired))<1e-10:continue
            self.follow(self.desired.copy(),goal)
        self.phase='home_hold';self.settle(self.return_target,minimum=5.,maximum=25.)
        self.stats['return_completed']=True
        self.stats['return_maximum_error_deg']=float(np.rad2deg(np.max(np.abs(array8(self.state['qpos_rad'])[:7]-self.return_target[:7]))))

    def close(self):
        if self.enabled and self.reader:
            for _ in range(3):self.reader[0].disable_all();time.sleep(.02)
            state=self.read_snapshot(self.reader,'can1');self.stats['all_left_motors_disabled_after']=state['motor_status_codes']==[0]*8
            self.stats['initial_stop_feedback']=state.copy()
            state.update(owner='openarm_left_runtime',interface='can1',session=self.session,generation=self.generation,phase='disabled',reference_raw=self.desired.tolist())
            self.stats['final_feedback']=state
        if self.pipe is not None:
            if self.stats.get('all_left_motors_disabled_after'):os.write(self.pipe,b'Q')
            os.close(self.pipe)
        if self.watch:self.watch.wait(timeout=4)
        if self.enabled and self.reader:
            # If initial disable confirmation failed, EOF lets the independent
            # watchdog issue its fallback. Verify again after that process has
            # completed, rather than publishing the earlier enabled snapshot.
            time.sleep(.02)
            state=self.read_snapshot(self.reader,'can1')
            self.stats['all_left_motors_disabled_after']=state['motor_status_codes']==[0]*8
            state.update(owner='openarm_left_runtime',interface='can1',session=self.session,generation=self.generation,phase='disabled',reference_raw=self.desired.tolist())
            self.stats['final_feedback']=state
            self.stats['bus_status_after_stop']=bus_status(self.reader[0])
        if self.recorder:
            try:self.recorder.close()
            except Exception as exc:
                self.stats['telemetry_error']=repr(exc);self.stats['error']=self.stats['error'] or repr(exc)
        if self.stats.get('final_feedback') and not self.stats.get('telemetry_error'):
            atomic(self.a.output/'feedback_latest.json',self.stats['final_feedback'])
        if self.observer and self.observer.poll() is None:
            self.observer.terminate()
            try:self.observer.wait(timeout=8)
            except subprocess.TimeoutExpired:self.observer.kill();self.observer.wait()
        if self.reader:self.reader[1].close()
        if self.lock:self.lock.close()
        self.timing.end_control()
        if self.feedback is not None:self.stats['native_feedback']=dict(self.feedback.metrics)
        self.stats.update(maximum_nominal_request_nm=self.guard.peak_nominal.tolist(),limited_motor_commands=self.guard.limited)
        self.stats['passed']=mission_passed(self.stats,self.plan)
        atomic(self.a.output/'summary.json',self.stats)

def main():
    p=argparse.ArgumentParser();p.add_argument('--root',required=True,type=Path);p.add_argument('--plan',required=True,type=Path)
    p.add_argument('--output',required=True,type=Path);p.add_argument('--authorization',required=True,type=Path);p.add_argument('--endpoint',default='ws://127.0.0.1:18821')
    a=p.parse_args();sys.path.insert(0,str(a.root));sys.path.insert(0,str(a.root/'pi_left_offline_adapter_20261021_v2'))
    plan=json.loads(a.plan.read_text());verify_plan(plan,Path(__file__).parent)
    if plan.get('actuator_profile')=='supported_bottle_j1_5p5_j4_4p5_v1':raise ValueError('Task plans require the dedicated supported_executor and its authorization')
    auth=json.loads(a.authorization.read_text());a.authorization_data=auth
    from gripper_execution import authorize_endpoint_mode
    authorize_endpoint_mode(plan,auth)
    if plan.get('joint2_control') is not None:
        if auth.get('joint2_control_sha256')!=canonical_hash(plan['joint2_control']):raise ValueError('Concrete integrated J2 authorization required')
    if plan.get('gripper_control') is not None:
        from gripper_control import control_profile
        if (auth.get('gripper_qualified_hold_authorized') is not True or
            auth.get('gripper_control_sha256')!=canonical_hash(control_profile(plan))):
            raise ValueError('Integrated motor8 holding exception requires explicit concrete authorization')
    if auth.get('hardware_execution_authorized') is not True or auth.get('plan_sha256')!=plan['plan_sha256'] or auth.get('operator_present_and_path_clear') is not True or not time.time()<auth.get('expires_at_unix',0)<=time.time()+1200:
        raise ValueError('Fresh concrete supervised authorization required')
    a.output.mkdir(exist_ok=False);(a.output/'outbox').mkdir()
    mission=Mission(a,plan)
    try:
        try:mission.run()
        except SoftReturn as exc:
            mission.stats['operator_or_deadline_requested_return']=True
            mission.stats['return_reason']=str(exc) or 'Operator or mission deadline'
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

