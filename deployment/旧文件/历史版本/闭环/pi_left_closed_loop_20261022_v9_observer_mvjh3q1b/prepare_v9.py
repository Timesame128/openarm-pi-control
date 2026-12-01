"""Stopped-state end-to-end observer smoke test and CPU route qualification."""
import fcntl,json,os,subprocess,sys
from pathlib import Path
root=Path("/home/timesame/openarm_reproduce_20261017")
src=Path(__file__).parent
prior=Path("/home/timesame/openarm_reproduce_20261017/pi_left_closed_loop_20261022_v8_direction_mvje2p0x/runs/20261022T111847Z_0281cd")
assert json.loads((prior/"summary.json").read_text())["all_left_motors_disabled_after"]
sys.path[:0]=[str(root),str(root/"pi_left_offline_adapter_20261021_v2")]
from read_feedback import open_reader,read_snapshot
env=os.environ.copy();env.update(PYTHONPATH=str(root)+":"+str(root/"pi_left_offline_adapter_20261021_v2"),OPENBLAS_NUM_THREADS="1",OMP_NUM_THREADS="1")
scene=root/"pi_left_runtime_20261021_v9/runs/20261021T040640Z_load_rank"
def command(log,args):
 with (src/log).open("x") as out:
  subprocess.run([str(root/".venv/bin/python"),*map(str,args)],cwd=src,env=env,stdout=out,stderr=subprocess.STDOUT,check=True)
with (root/"left_arm_commissioning/can1-control.lock").open("a+") as lock:
 fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
 reader=open_reader("can1")
 try:snapshot=read_snapshot(reader,"can1")
 finally:reader[1].close()
 assert snapshot["motor_status_codes"]==[0]*8
 command("observer_smoke.log",[src/"live_observation.py","--root",root,"--run",src/"observer_smoke","--duration","8","--endpoint","ws://127.0.0.1:18851","--plan-run",scene,"--max-requests","3","--request-period","1"])
shadow=json.loads((src/"observer_smoke/summary.json").read_text())
assert shadow["passed"] and shadow["error"] is None and shadow["motor_status_codes"]==[0]*8
assert len(shadow["policy_responses"])==3 and all(r["shape"]==[10,7] and r["finite"] for r in shadow["policy_responses"])
assert shadow["can_frame_audit"]["unexpected_local_frames"]==0
with (src/"preparation_snapshot.json").open("x") as f:json.dump(snapshot,f)
command("prepare.log",[src/"prepare_deployment.py","--root",root,"--plan-run",scene,"--snapshot",src/"preparation_snapshot.json","--output",src/"preparation",
 "--return-reference",root/"pi_left_deployment_20261021T082200Z_v2_4b625b/preparation/deployment_plan.json",
 "--actuator-profile","supervised_j4_3p5nm_v1","--maximum-policy-steps","3","--keep-current-gripper"])
command("sdk_replay.log",[src/"qualify_deployment.py","--root",root,"--plan",src/"preparation/deployment_plan.json","--output",src/"sdk_replay"])
v=dict(passed=True,hardware_control=False,source=str(src),snapshot=snapshot,
 preparation=json.loads((src/"preparation/prepare_summary.json").read_text()),sdk_replay=json.loads((src/"sdk_replay/summary.json").read_text()),
 observer_smoke=dict(passed=shadow["passed"],observations=shadow["observations"],model_responses=len(shadow["policy_responses"]),motor_status_codes=shadow["motor_status_codes"],
  max_source_age_ms=shadow["max_source_age_ms"],max_software_spread_ms=shadow["max_software_spread_ms"],
  responses=[{k:r[k] for k in ("sequence","shape","finite","roundtrip_ms","observation_age_at_response_ms","model_metadata")} for r in shadow["policy_responses"]],
  can_frame_audit=shadow["can_frame_audit"],scope="Real stopped arm, dual RGB and real AutoDL checkpoint startup smoke only; no actions executed."))
with (src/"ready_v9.json").open("x") as f:json.dump(v,f,indent=2)
print(json.dumps({"passed":True,"plan":v["preparation"],"sdk_vectors":v["sdk_replay"]["encoded_replay_vectors"],"observer_smoke":v["observer_smoke"]}))
