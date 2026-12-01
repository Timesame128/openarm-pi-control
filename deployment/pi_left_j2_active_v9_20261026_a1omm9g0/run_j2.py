"""Only motor2 registered for actuation; seven other axes read-only/off."""
import argparse,collections,fcntl,hashlib,json,os,select,signal,subprocess,sys,time
from pathlib import Path
import numpy as np
ROOT=Path('/home/timesame/openarm_reproduce_20261017');RUNTIME=Path(os.environ['PI_INTEGRATED_RUNTIME'])
sys.path[:0]=[str(RUNTIME),str(ROOT),str(ROOT/'pi_left_offline_adapter_20261021_v2')]
import openarm_can as oa
from execution_core import VectorGuard,PhysicalBridge,smooth
from read_feedback import open_reader,read_snapshot
from native_feedback import IncompleteFeedback
from j2_feedback import J2Feedback as NativeFeedback
from deployment_geometry import geometry,reviewed_path
from can_health import bus_status,require_healthy
from telemetry_writer import TelemetryWriter
from mission_executor import atomic,verify_plan
from j2_contract import SCOPE,PARAMETERS as P,Q,validate_plan,validate_authorization,motion_result
from j2_common import FrameAudit,validate_state,INACTIVE
from j2_progress import J2Progress
from j2_bridge import J2Bridge
from control_memory import memory_window


def motor2():
    arm=oa.OpenArm('can1',True);arm.init_arm_motors([oa.MotorType.DM8009],[2],[18],[])
    arm.set_callback_mode_all(oa.CallbackMode.STATE)
    if len(arm.get_arm().get_motors())!=1:raise ValueError('Only J2 registration allowed')
    return arm


def watchdog(fd,ready):
    arm=motor2();last=time.monotonic();disarmed=False;os.write(ready,b'R');os.close(ready)
    try:
        while True:
            arm.recv_all(0);available,_,_=select.select([fd],[],[],.05)
            if available:
                data=os.read(fd,4096)
                if not data:break
                if b'Q' in data:disarmed=True;break
                last=time.monotonic()
            if time.monotonic()-last>.4:break
    finally:
        if not disarmed:
            for _ in range(3):arm.disable_all();time.sleep(.02)


def verify(plan,auth):
    validate_authorization(plan,auth,time.time())
    qualified=json.loads((Path(__file__).parent/'offline_qualification.json').read_text())
    if not qualified.get('passed') or qualified['source_sha256']!=plan['source_sha256']:raise ValueError('Completed J2 offline qualification required')
    if Path(plan['runtime']).resolve()!=RUNTIME.resolve():raise ValueError('Changed integrated runtime')
    if hashlib.sha256(Path(plan['origin_summary']).read_bytes()).hexdigest()!=plan['origin_summary_sha256']:raise ValueError('Changed original origin evidence')
    for directory,hashes in [(Path(__file__).parent,plan['source_sha256']),(RUNTIME,plan['runtime_source_sha256'])]:
        for name,expected in hashes.items():
            if Path(name).name!=name or hashlib.sha256((directory/name).read_bytes()).hexdigest()!=expected:raise ValueError('Changed source '+name)
    base=json.loads((RUNTIME/'integration_release/integrated_candidate_plan.json').read_text());verify_plan(base,RUNTIME)
    if base['plan_sha256']!=plan['runtime_plan_sha256']:raise ValueError('Changed software integration release')


class Probe:
    def __init__(self,out,plan,auth):
        self.out=out;self.plan=plan;self.auth=auth;self.reader=None;self.tx=None;self.feedback=None;self.writer=None;self.audit=None;self.pipe=None;self.watch=None
        self.enabled=False;self.stop=False;self.history=collections.deque();self.phase='setup'
        self.g=geometry(ROOT,plan['source_plan_run'],official_finger_geometry=True)
        self.limits=reviewed_path([plan['initial_raw'],plan['initial_raw']])[1]
        self.stats=dict(passed=False,scope=SCOPE,error=None,motor_ids_enabled=[2],gripper_enabled=False,right_arm_read=False,right_arm_commanded=False,
            phases=[],control_vectors=0,maximum_encoded_nominal_nm=0.,maximum_start_interval_ms=0.,maximum_feedback_age_ms=0.,
            all_eight_disabled=False,plan_sha256=plan['plan_sha256'])
        for sig in (signal.SIGINT,signal.SIGTERM):signal.signal(sig,lambda *_:setattr(self,'stop',True))
        signal.signal(signal.SIGHUP,signal.SIG_IGN)

    def prime(self,enabled):
        self.feedback.begin_handshake();self.feedback.request();deadline=time.monotonic()+.2
        while time.monotonic()<deadline:
            if self.pipe is not None:os.write(self.pipe,b'H')
            self.feedback.request_if_due()
            try:
                value=self.feedback.latest();validate_state(value,self.origin,enabled);return value
            except IncompleteFeedback:time.sleep(.001)
        raise ValueError('Fresh all-axis J2 feedback missing')

    def start(self):
        self.audit=FrameAudit(True);self.reader=open_reader('can1');self.tx=motor2()
        self.tx.set_callback_mode_all(oa.CallbackMode.PARAM);self.tx.query_param_all(10);time.sleep(.04);self.tx.recv_all(5000)
        if self.tx.get_arm().get_motors()[0].get_param(10)!=1:raise ValueError('Existing J2 MIT mode required')
        self.tx.set_callback_mode_all(oa.CallbackMode.STATE)
        initial=read_snapshot(self.reader,'can1');self.anchor=np.asarray(initial['qpos_rad'],float)
        self.origin=self.anchor.copy();self.origin[1]=self.plan['origin_raw'][1]
        validate_state(initial,self.origin,False)
        if np.max(np.abs(self.anchor-np.asarray(self.plan['initial_raw'])))>.002:raise ValueError('Reviewed J2 initial pose changed')
        if not self.g.collision(self.g.calibration.arm_q(self.anchor),self.anchor[7],self.limits)['passed']:raise ValueError('Initial scene blocked')
        while True:
            try:self.reader[1].recv(72)
            except BlockingIOError:break
        self.feedback=NativeFeedback(self.reader);self.prime(False);self.stats['initial']=initial
        self.minimum=self.maximum=self.anchor.copy()
        lower=self.anchor-P['inactive_drift_rad'];upper=self.anchor+P['inactive_drift_rad']
        lower[1]=self.origin[1]-P['actual_envelope_rad'];upper[1]=self.origin[1]+P['actual_envelope_rad']
        self.guard=VectorGuard(self.anchor,lower,upper);self.guard.budget[1]=P['command_budget_nm'];self.guard.feedback_stop[1]=P['feedback_stop_nm']
        axes=np.zeros(8,bool);axes[1]=True
        self.bridge=J2Bridge(self.anchor,self.anchor,np.zeros(8),np.zeros(8),0.,trim_axes=axes)
        self.bridge.trim_cap[1]=P['trim_cap_rad'];self.bridge.trim_step_rad[1]=P['trim_step_rad'];self.bridge.trim_deadband_rad[1]=P['trim_deadband_rad']
        self.last_limited=np.zeros(8,bool)
        self.progress=J2Progress(float(self.anchor[1]))
        r,w=os.pipe();rr,rw=os.pipe();self.watch=subprocess.Popen([sys.executable,str(Path(__file__)),'--watchdog-fd',str(r),'--watchdog-ready-fd',str(rw)],
            pass_fds=(r,rw),stdin=subprocess.DEVNULL,stdout=(self.out/'watchdog.stdout.log').open('x'),stderr=(self.out/'watchdog.stderr.log').open('x'))
        os.close(r);os.close(rw);self.pipe=w
        if not select.select([rr],[],[],3)[0] or os.read(rr,1)!=b'R':raise ValueError('J2 independent watchdog not ready')
        os.close(rr);os.write(w,b'H')
        self.tx.get_arm().mit_control_one(0,oa.MITParam(0.,0.,float(self.anchor[1]),0.,0.));time.sleep(.02);require_healthy(self.tx,'J2_zero_gain_preload')
        self.enabled=True;self.tx.enable_all();time.sleep(.02);require_healthy(self.tx,'J2_enable')
        self.state=self.prime(True);self.writer=TelemetryWriter(self.out);self.began=time.monotonic();self.next_tick=self.began;self.previous_tick=None;self.desired=self.anchor.copy()

    def sensor(self):
        value=self.feedback.latest();validate_state(value,self.origin,True)
        if not 0<=time.time_ns()-value['timestamp_ns']<=100_000_000:raise ValueError('Original100ms J2 feedback stop')
        q=np.asarray(value['qpos_rad']);self.minimum=np.minimum(self.minimum,q);self.maximum=np.maximum(self.maximum,q);self.audit.drain();return value

    def tick(self,reference):
        value=self.sensor();now=time.monotonic();age=now-self.began
        if self.stop or age>P['session_maximum_s'] or time.time()>=self.auth['expires_at_unix']:raise ValueError('J2 stop/time cap')
        if self.previous_tick is not None:
            interval=now-self.previous_tick;self.stats['maximum_start_interval_ms']=max(self.stats['maximum_start_interval_ms'],1000*interval)
            if interval>.1:raise ValueError('Original100ms J2 cycle stop')
        self.previous_tick=now;os.write(self.pipe,b'H');q=np.asarray(value['qpos_rad']);v=np.asarray(value['qvel_rad_s'])
        if abs(q[1]-reference[1])>P['tracking_stop_rad']:raise ValueError('J2 tracking stop')
        if not self.g.collision(self.g.calibration.arm_q(q),q[7],self.limits)['passed']:raise ValueError('Actual J2 scene clearance')
        moving=np.zeros(8,bool);moving[1]=abs(reference[1]-self.desired[1])>1e-10
        wire,ff=self.bridge.update(reference,np.zeros(8),age,q,moving,self.last_limited)
        ramp=smooth(min(1.,age/2));kp=np.zeros(8);kd=np.zeros(8);kp[1]=P['kp']*ramp;kd[1]=P['kd']*ramp
        encoded=self.guard.encode_vector(wire,q,v,kp,kd,np.zeros(8),age);requested=np.zeros(8,bool);requested[1]=True
        direction=np.zeros(8);direction[1]=np.sign(reference[1]-self.desired[1])
        # No gripper arrival exception is used for J2.
        self.progress.check(encoded[1],float(q[1]),float(reference[1]),age,float(direction[1]))
        self.feedback.before_control()
        feedback_age=time.time_ns()-value['timestamp_ns']
        if not 0<=feedback_age<=100_000_000:raise ValueError('Original100ms feedback before J2 transmit')
        self.tx.get_arm().mit_control_one(0,encoded[1]['param']);require_healthy(self.tx,'J2_MIT')
        self.feedback.control_sent();self.tx.recv_all(0);self.audit.drain()
        self.last_limited=np.asarray([x['limited'] for x in encoded]);self.desired=reference.copy();self.state=value
        self.stats['control_vectors']+=1;self.stats['maximum_feedback_age_ms']=max(self.stats['maximum_feedback_age_ms'],feedback_age/1e6)
        self.stats['maximum_encoded_nominal_nm']=max(self.stats['maximum_encoded_nominal_nm'],abs(encoded[1]['nominal']))
        self.writer.submit(dict(age_s=age,phase=self.phase,feedback=value,reference_raw=reference.tolist(),wire_raw=encoded[1]['wire_q'],
            nominal_nm=encoded[1]['nominal'],limited=encoded[1]['limited'],trim_rad=float(self.bridge.trim[1])))
        self.next_tick+=.05
        if self.next_tick-time.monotonic()<-.05:raise ValueError('J2 original100ms scheduling stop')
        while time.monotonic()<self.next_tick:
            self.feedback.request_if_due(next_control_at=self.next_tick)
            self.state=self.sensor();time.sleep(min(.005,max(0.,self.next_tick-time.monotonic())))
        clock=time.monotonic();self.history.append((clock,self.state['qpos_rad'][1]))
        while self.history and self.history[0][0]<clock-1.:self.history.popleft()
        if self.stats['control_vectors']%20==0:atomic(self.out/'progress.json',dict(phase=self.phase,age_s=age,q2=self.state['qpos_rad'][1],
            reference=reference[1],trim_rad=float(self.bridge.trim[1]),inactive_ranges_rad=(self.maximum-self.minimum)[INACTIVE].tolist()))

    def settle(self,goal,before,minimum=5.):
        began=time.monotonic();held=None;result=None
        while time.monotonic()-began<P['maximum_phase_settle_s']:
            self.tick(goal);now=time.monotonic();result=motion_result(before,float(goal[1]),float(self.state['qpos_rad'][1]),[q for _,q in self.history],float(self.state['qvel_rad_s'][1]))
            if result['passed']:
                if held is None:held=now
                if now-held>=minimum:return dict(passed=True,held_s=now-held,after_raw=self.state['qpos_rad'][1],motion_result=result)
            else:held=None
        raise ValueError('J2 direction/amplitude/holding timeout: '+json.dumps(result))

    def run(self):
        from gripper_execution import reference_at
        self.start();self.phase='initial_hold'
        while time.monotonic()-self.began<3.:self.tick(self.anchor.copy())
        self.stats['initial_hold']=self.settle(self.anchor.copy(),float(self.anchor[1]))
        for phase in self.plan['phases']:
            self.phase=phase['name'];before=float(self.state['qpos_rad'][1]);start=self.desired.copy();goal=np.asarray(phase['goal_raw']);path,_=reviewed_path([start,goal],90.)
            record=dict(name=self.phase,passed=False,before_raw=before,goal_raw=float(goal[1]),duration_s=path['duration_s']);self.stats['phases'].append(record)
            began=time.monotonic()
            while True:
                elapsed=time.monotonic()-began;reference=reference_at(start,goal,elapsed,path['duration_s']);self.tick(reference)
                if elapsed>=path['duration_s']:break
            record.update(self.settle(goal,before));atomic(self.out/'phase_results.json',self.stats['phases'])
        self.stats['component_motion_passed']=True

    def close(self):
        cleanup=[];first=None
        if self.enabled and self.tx:
            for _ in range(3):
                try:self.tx.disable_all();time.sleep(.02)
                except Exception as e:cleanup.append('disable:'+repr(e))
        if self.reader:
            try:
                first=read_snapshot(self.reader,'can1');self.stats['first_stop_feedback']=first
                if self.audit:self.audit.drain()
            except Exception as e:cleanup.append('first_stop:'+repr(e))
        if self.pipe is not None:
            try:
                if first and first['motor_status_codes']==[0]*8:os.write(self.pipe,b'Q')
            except Exception as e:cleanup.append('watchdog_disarm:'+repr(e))
            finally:os.close(self.pipe);self.pipe=None
        if self.watch:
            try:self.watch.wait(timeout=4.)
            except Exception as e:cleanup.append('watchdog_wait:'+repr(e))
        if self.reader:
            try:
                states=[]
                for _ in range(3):
                    time.sleep(.1);states.append(read_snapshot(self.reader,'can1'))
                    if self.audit:self.audit.drain()
                self.stats['disabled_snapshots']=states;self.stats['final']=states[-1]
                self.stats['all_eight_disabled']=all(s['motor_status_codes']==[0]*8 for s in states)
                positions=[s['qpos_rad'][1] for s in states];self.stats['post_disabled_j2_span_rad']=max(positions)-min(positions)
                self.stats['disabled_return_error_rad']=positions[-1]-self.plan['origin_raw'][1]
                self.stats['reader_bus_status']=bus_status(self.reader[0])
            except Exception as e:cleanup.append('final_stop:'+repr(e))
            finally:self.reader[1].close()
        if self.tx:self.stats['motor2_bus_status']=bus_status(self.tx)
        if self.writer:self.writer.close()
        if self.audit:
            try:self.audit.drain()
            except Exception as e:cleanup.append('audit:'+repr(e))
            self.stats['frame_audit']=dict(counts=dict(self.audit.counts),unexpected=self.audit.unexpected);self.audit.close()
        if self.feedback:
            self.stats['native_feedback']=self.feedback.metrics;self.stats['query_bus_status']=self.feedback.query_health()
        if hasattr(self,'minimum'):self.stats['inactive_ranges_rad']=(self.maximum-self.minimum)[INACTIVE].tolist()
        self.stats['cleanup_errors']=cleanup
        self.stats['passed']=bool(self.stats.get('component_motion_passed') and self.stats['all_eight_disabled'] and not self.stats['error'] and not cleanup
            and abs(self.stats['disabled_return_error_rad'])<=P['disabled_return_tolerance_rad'] and self.stats['post_disabled_j2_span_rad']<=2*Q+1e-10)
        atomic(self.out/'summary.json',self.stats)


def main():
    p=argparse.ArgumentParser();p.add_argument('--execute',action='store_true');p.add_argument('--plan',type=Path);p.add_argument('--authorization',type=Path);p.add_argument('--output',type=Path)
    p.add_argument('--watchdog-fd',type=int);p.add_argument('--watchdog-ready-fd',type=int);a=p.parse_args()
    if a.watchdog_fd is not None:watchdog(a.watchdog_fd,a.watchdog_ready_fd);return 0
    if not(a.execute and a.plan and a.authorization and a.output):raise ValueError('Concrete J2 execution arguments required; no CAN opened')
    plan=json.loads(a.plan.read_text());auth=json.loads(a.authorization.read_text());verify(plan,auth);a.output.mkdir(exist_ok=False)
    with (ROOT/'left_arm_commissioning/can1-control.lock').open('a+') as lock,memory_window():
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB);probe=Probe(a.output,plan,auth)
        try:probe.run()
        except Exception as e:probe.stats['error']=repr(e)
        finally:probe.close()
    print(json.dumps(probe.stats),flush=True);return 0 if probe.stats['passed'] else 1


if __name__=='__main__':raise SystemExit(main())
