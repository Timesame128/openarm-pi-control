"""180s stopped-state control-path qualification with real camera/model load."""
import fcntl,json,os,select,socket,struct,subprocess,sys,threading,time
from pathlib import Path
import numpy as np
root=Path("/home/timesame/openarm_reproduce_20261017")
src=Path(__file__).parent
sys.path[:0]=[str(root),str(root/"pi_left_offline_adapter_20261021_v2")]
from read_feedback import open_reader,read_snapshot
from native_feedback import NativeFeedback,IncompleteFeedback,wait_for_tick
from deployment_geometry import geometry,Dynamics,reviewed_path
from deployment_bridge import DeploymentBridge
from execution_core import VectorGuard,KP,KD,DEG,state_query_packets
from control_timing import Timing
from diagnose_tx_bursts import bus_status
from telemetry_writer import TelemetryWriter,atomic

output=src/("control_reply_qualification_"+str(time.time_ns()));output.mkdir(exist_ok=False)
stats=dict(passed=False,hardware_control=False,motor_enable_calls=0,mit_commands_transmitted=0,mode_writes=0,right_arm_read=False,error=None)
prior=json.loads((Path("/home/timesame/openarm_reproduce_20261017/pi_left_closed_loop_20261022_v9_observer_mvjh3q1b/runs/20261022T113917Z_3ac6d2")/"summary.json").read_text())
assert prior["all_left_motors_disabled_after"]
reader=None;observer=None;recorder=None;audit_socket=None;stop=threading.Event();timing=Timing()
observer_thread=None;observer_runs=[];observer_errors=[]
audit=dict(official_state_queries=0,unexpected_local_frames=0,error=None)
env=os.environ.copy();env.update(PYTHONPATH=str(root)+":"+str(root/"pi_left_offline_adapter_20261021_v2"),OPENBLAS_NUM_THREADS="1",OMP_NUM_THREADS="1")
scene=root/"pi_left_runtime_20261021_v9/runs/20261021T040640Z_load_rank"
intervals=[];ages=[];read_durations=[];compare_count=0;sampler=None
def audit_loop():
 allowed=state_query_packets()
 try:
  while not stop.is_set():
   if not select.select([audit_socket],[],[],.05)[0]:continue
   frame,_,flags,_=audit_socket.recvmsg(72)
   if flags&socket.MSG_DONTROUTE:
    ident,length=struct.unpack_from("=IB",frame);data=frame[8:8+length]
    if (ident,data) in allowed:audit["official_state_queries"]+=1
    else:audit["unexpected_local_frames"]+=1
 except Exception as exc:audit["error"]=repr(exc)

with (root/"left_arm_commissioning/can1-control.lock").open("a+") as lock:
 fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
 try:
  reader=open_reader("can1");initial=read_snapshot(reader,"can1")
  assert initial["motor_status_codes"]==[0]*8
  with (output/"initial_snapshot.json").open("x") as f:json.dump(initial,f)
  sampler=NativeFeedback(reader,use_control_replies=True);sampler.request()
  began=time.monotonic()
  while True:
   try:state=sampler.latest();break
   except IncompleteFeedback:
    if time.monotonic()-began>.25:raise
    time.sleep(.001)
  g=geometry(root,scene);dynamics=Dynamics(root,g);limits=reviewed_path([initial["qpos_rad"],initial["qpos_rad"]])[1]
  anchor=np.asarray(initial["qpos_rad"]);padding=np.r_[np.repeat(1.55*DEG,7),.012]
  guard=VectorGuard(anchor,np.maximum(np.r_[g.model.lower,g.gripper.closed],anchor-padding),np.minimum(np.r_[g.model.upper,g.gripper.open],anchor+padding),profile="supervised_j4_3p5nm_v1")
  bridge=DeploymentBridge(anchor,anchor,dynamics.gravity(anchor),np.zeros(8),7.95,trim_axes=np.zeros(8,bool))
  audit_socket=socket.socket(socket.AF_CAN,socket.SOCK_RAW,socket.CAN_RAW)
  audit_socket.setsockopt(socket.SOL_CAN_RAW,socket.CAN_RAW_FD_FRAMES,1)
  audit_socket.setsockopt(socket.SOL_CAN_RAW,socket.CAN_RAW_RECV_OWN_MSGS,1)
  audit_socket.bind(("can1",));audit_socket.setblocking(False)
  auditor=threading.Thread(target=audit_loop,daemon=True);auditor.start()
  recorder=TelemetryWriter(output)
  def publish(value):
   guard.feedback_ok(value,anchor,False)
   value.update(owner="openarm_left_runtime",interface="can1",session=output.name,generation=0,phase="disabled",reference_raw=anchor.tolist(),qualification_only=True)
   recorder.publish_feedback(value)
  publish(state)
  def camera_model_load():
   global observer
   try:
    for j in range(3):
     if stop.is_set():return
     run=output/('observer_'+str(j))
     observer=subprocess.Popen([str(root/".venv/bin/python"),str(src/"live_observation.py"),"--root",str(root),"--run",str(run),
       "--duration","55","--endpoint","ws://127.0.0.1:18851","--plan-run",str(scene),"--max-requests","12","--request-period","2",
       "--feedback-file",str(output/"feedback_latest.json")],stdin=subprocess.DEVNULL,stdout=(output/('observer_'+str(j)+'.stdout.log')).open("x"),
       stderr=(output/('observer_'+str(j)+'.stderr.log')).open("x"),cwd=src,env=env)
     if observer.wait()!=0:raise ValueError('Camera/model load process failed: '+str(run))
     obs=json.loads((run/'summary.json').read_text())
     assert obs['passed'] and obs['error'] is None and len(obs['policy_responses'])>=3,obs.get('error')
     observer_runs.append(obs)
   except Exception as exc:observer_errors.append(repr(exc))
  observer_thread=threading.Thread(target=camera_model_load,daemon=True);observer_thread.start()
  # Refresh once more after process/model setup, while every motor remains off.
  sampler.samples.clear();sampler.request();prime_deadline=time.monotonic()+.2
  while time.monotonic()<prime_deadline:
   try:
    state=sampler.latest()
    if time.time_ns()-state["timestamp_ns"]<20_000_000:break
   except IncompleteFeedback:pass
   time.sleep(.001)
  timing.begin_control();start=time.monotonic();next_tick=start;last_start=None
  for i in range(3600):
   loop_start=time.monotonic()
   if last_start is not None:
    interval=loop_start-last_start;intervals.append(interval)
    if not 0<interval<=.1:raise ValueError("Original100ms cycle stop")
   last_start=loop_start
   io_start=time.monotonic();state=sampler.latest();read_durations.append(time.monotonic()-io_start)
   ages.append((time.time_ns()-state["timestamp_ns"])/1e9)
   guard.feedback_ok(state,anchor,False)
   if not g.collision(g.calibration.arm_q(state["qpos_rad"]),state["qpos_rad"][7],limits)["passed"]:raise ValueError("Stopped geometry blocked")
   gravity=dynamics.gravity(state["qpos_rad"]);age=8.+loop_start-start
   target,ff=bridge.update(anchor,gravity,age,state["qpos_rad"],np.zeros(8,bool),np.zeros(8,bool))
   encoded=guard.encode_vector(target,state["qpos_rad"],state["qvel_rad_s"],KP,KD,ff,age)
   # Actual SDK packet construction is memory-only. There is no MIT send call.
   if i<100:
    motors=reader[0].get_arm().get_motors()
    for j,m in enumerate(motors):
     lim=sampler.limits[j]
     if abs(m.get_position()-state["qpos_rad"][j])>2*(2*lim.pMax/65535)+1e-10:raise ValueError("Raw/SDK position mismatch")
     if abs(m.get_velocity()-state["qvel_rad_s"][j])>2*(2*lim.vMax/4095)+1e-10:raise ValueError("Raw/SDK velocity mismatch")
     if abs(m.get_torque()-state["qtorque_nm"][j])>2*(2*lim.tMax/4095)+1e-10:raise ValueError("Raw/SDK torque mismatch")
    compare_count+=1
   # Eight official queries stand in for the eight MIT frames; motors stay off.
   sampler.before_control();reader[0].refresh_all();sampler.control_sent()
   if not reader[0].is_bus_healthy():raise ValueError('CAN failure after substitute control burst: '+json.dumps(bus_status(reader[0])))
   publish(state)
   if not reader[0].is_bus_healthy():raise ValueError('CAN failure after adjacent feedback queries: '+json.dumps(bus_status(reader[0])))
   recorder.submit(dict(feedback=state,loop_time_ns=time.time_ns(),loop_start_monotonic=loop_start,hardware_control=False,mit_commands_transmitted=False,desired=anchor.tolist(),nominal_nm=[v["nominal"] for v in encoded]))
   if audit["unexpected_local_frames"] or audit["error"]:raise ValueError("Unexpected local CAN frame")
   if observer_errors:raise ValueError('Missing camera/model load: '+repr(observer_errors))
   if i%200==0:atomic(output/"progress.json",dict(cycle=i,total=3600,phase="disabled_qualification",feedback_metrics=sampler.metrics,audit=audit,bus_status=bus_status(reader[0])))
   next_tick+=.05
   if next_tick-time.monotonic()<-.05:raise ValueError("Original100ms control overrun")
   wait_for_tick(next_tick,sampler,publish,state["timestamp_ns"])
  timing.end_control()
  observer_thread.join(timeout=15)
  assert not observer_thread.is_alive() and not observer_errors and len(observer_runs)==3,observer_errors
  assert all(obs['motor_status_codes']==[0]*8 for obs in observer_runs)
  assert sampler.metrics['state_requests_after_first_control']==0 and sampler.metrics['state_requests']==2
  assert sampler.metrics['control_bursts']==3600
  stats.update(passed=True,cycles=3600,sdk_raw_comparisons=compare_count,
    maximum_start_interval_ms=max(intervals)*1000,p99_start_interval_ms=float(np.percentile(intervals,99))*1000,
    maximum_feedback_read_ms=max(read_durations)*1000,maximum_control_feedback_age_ms=max(ages)*1000,
    native_feedback=sampler.metrics,observer=dict(passed=True,windows=3,duration_per_window_s=55,
      observations=sum(obs['observations'] for obs in observer_runs),responses=sum(len(obs['policy_responses']) for obs in observer_runs),
      cameras=[obs['cameras'] for obs in observer_runs],max_source_age_ms=max(obs['max_source_age_ms'] for obs in observer_runs),
      max_software_spread_ms=max(obs['max_software_spread_ms'] for obs in observer_runs)),
    initial_snapshot=initial,maximum_encoded_nominal_nm=guard.peak_nominal.tolist(),
    scope="Real stopped CAN1 feedback and dualRGB/AutoDL load plus memory-only control encoding; not hardware motion acceptance. Eight-query bursts substitute the MIT transmit slots.")
 except Exception as exc:stats["error"]=repr(exc)
 finally:
  timing.end_control();stop.set()
  if reader:stats['bus_status_at_stop']=bus_status(reader[0])
  if observer and observer.poll() is None:
   observer.terminate()
   try:observer.wait(timeout=8)
   except subprocess.TimeoutExpired:observer.kill();observer.wait()
  if observer_thread:observer_thread.join(timeout=2)
  if recorder:recorder.close()
  if audit_socket:
   if "auditor" in locals():auditor.join(timeout=1)
   audit_socket.close()
  if reader:
   final=read_snapshot(reader,"can1");stats["all_motors_remained_disabled"]=final["motor_status_codes"]==[0]*8
   reader[1].close()
  stats["can_frame_audit"]=audit
  if sampler:stats["native_feedback"]=dict(sampler.metrics)
  if intervals:stats["maximum_start_interval_ms"]=max(intervals)*1000
  if read_durations:stats["maximum_feedback_read_ms"]=max(read_durations)*1000
  stats["passed"]=bool(stats["passed"] and stats.get("all_motors_remained_disabled") and not audit["unexpected_local_frames"] and not audit["error"])
  with (output/"summary.json").open("x") as f:json.dump(stats,f,indent=2)
print(json.dumps(stats),flush=True)

