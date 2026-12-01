"""Build the remaining route only after stopped feedback/load qualification passes."""
import json,os,subprocess
from pathlib import Path
root=Path("/home/timesame/openarm_reproduce_20261017")
src=Path(__file__).parent
qualified=json.loads((src/"feedback_qualification_v3/summary.json").read_text())
assert qualified["passed"] and qualified["all_motors_remained_disabled"]
assert qualified["maximum_start_interval_ms"]<=100 and qualified["native_feedback"]["max_feedback_age_ms"]<=100
assert qualified["can_frame_audit"]["unexpected_local_frames"]==0
shadow=json.loads((src/"feedback_qualification_v3/observer/summary.json").read_text())
assert shadow["passed"] and shadow["error"] is None and len(shadow["policy_responses"])>=3
assert all(r["shape"]==[10,7] and r["finite"] and r["model_metadata"]["num_steps"]==10 for r in shadow["policy_responses"])
assert shadow["model_metadata"]["checkpoint"]=="/root/autodl-tmp/openpi/checkpoints/fullft-seed42/299999"
snapshot=json.loads((src/"feedback_qualification_v3/feedback_latest.json").read_text())
assert snapshot["motor_status_codes"]==[0]*8 and snapshot["qualification_only"]
with (src/"preparation_snapshot.json").open("x") as f:json.dump(snapshot,f)
old=Path("/home/timesame/openarm_reproduce_20261017/pi_left_closed_loop_20261022_v9_observer_mvjh3q1b")
run=Path("/home/timesame/openarm_reproduce_20261017/pi_left_closed_loop_20261022_v9_observer_mvjh3q1b/runs/20261022T113917Z_3ac6d2")
env=os.environ.copy();env.update(PYTHONPATH=str(root)+":"+str(root/"pi_left_offline_adapter_20261021_v2"),OPENBLAS_NUM_THREADS="1",OMP_NUM_THREADS="1")
def command(log,args):
 with (src/log).open("x") as out:
  subprocess.run([str(root/".venv/bin/python"),*map(str,args)],cwd=src,env=env,stdout=out,stderr=subprocess.STDOUT,check=True)
scene=root/"pi_left_runtime_20261021_v9/runs/20261021T040640Z_load_rank"
command("prepare.log",[src/"prepare_deployment.py","--root",root,"--plan-run",scene,"--snapshot",src/"preparation_snapshot.json","--output",src/"preparation",
 "--return-reference",root/"pi_left_deployment_20261021T082200Z_v2_4b625b/preparation/deployment_plan.json",
 "--actuator-profile","supervised_j4_3p5nm_v1","--maximum-policy-steps","3","--keep-current-gripper",
 "--independent-entry-reference",old/"preparation/deployment_plan.json","--entry-stopped-feedback",run/"feedback_latest.json"])
command("sdk_replay.log",[src/"qualify_deployment.py","--root",root,"--plan",src/"preparation/deployment_plan.json","--output",src/"sdk_replay"])
v=dict(passed=True,hardware_control=False,source=str(src),snapshot=snapshot,
 preparation=json.loads((src/"preparation/prepare_summary.json").read_text()),sdk_replay=json.loads((src/"sdk_replay/summary.json").read_text()),
 feedback_qualification=qualified,model_metadata=shadow["model_metadata"])
with (src/"ready_v10.json").open("x") as f:json.dump(v,f,indent=2)
print(json.dumps({"passed":True,"plan":v["preparation"],"sdk_vectors":v["sdk_replay"]["encoded_replay_vectors"]}))
