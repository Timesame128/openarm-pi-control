"""Prepare the unchanged three-step mission after stopped transport proof only."""
import json,os,subprocess,sys
from pathlib import Path
root=Path('/home/timesame/openarm_reproduce_20261017');src=Path(__file__).parent
qualified_path=Path(sys.argv[1]);qualified=json.loads(qualified_path.read_text())
assert qualified['passed'] and qualified['all_motors_remained_disabled'] and qualified['bus_status_at_stop']['healthy']
assert qualified['native_feedback']['use_control_replies'] and qualified['native_feedback']['state_requests_after_first_control']==0
assert qualified['maximum_start_interval_ms']<=100 and qualified['maximum_control_feedback_age_ms']<=100
snapshot=json.loads((qualified_path.parent/'feedback_latest.json').read_text());assert snapshot['motor_status_codes']==[0]*8
snapshot_path=src/'continuation_snapshot.json'
with snapshot_path.open('x') as f:json.dump(snapshot,f)
env=os.environ.copy();env.update(PYTHONPATH=str(root)+':'+str(root/'pi_left_offline_adapter_20261021_v2'),OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1')
def command(log,args):
 with (src/log).open('x') as out:
  subprocess.run([str(root/'.venv/bin/python'),*map(str,args)],cwd=src,env=env,stdout=out,stderr=subprocess.STDOUT,check=True)
old=root/'pi_left_closed_loop_20261022_v10_feedback_mvjk3f4q'
scene=root/'pi_left_runtime_20261021_v9/runs/20261021T040640Z_load_rank'
command('continuation_prepare.log',[src/'prepare_deployment.py','--root',root,'--plan-run',scene,'--snapshot',snapshot_path,
 '--output',src/'continuation_preparation','--return-reference',root/'pi_left_deployment_20261021T082200Z_v2_4b625b/preparation/deployment_plan.json',
 '--actuator-profile','supervised_j4_3p5nm_v1','--maximum-policy-steps','3','--keep-current-gripper',
 '--independent-entry-reference',old/'preparation/deployment_plan.json','--entry-stopped-feedback',old/'runs/20261022T122539Z_bbaad4/feedback_latest.json'])
command('continuation_sdk_replay.log',[src/'qualify_deployment.py','--root',root,'--plan',src/'continuation_preparation/deployment_plan.json',
 '--output',src/'continuation_sdk_replay'])
report=dict(passed=True,hardware_control=False,can_socket_opened=False,scope='conditional_three_step_continuation',
 requires_successful_stationary_check=True,source=str(src),stopped_qualification=str(qualified_path),
 preparation=json.loads((src/'continuation_preparation/prepare_summary.json').read_text()),
 sdk_replay=json.loads((src/'continuation_sdk_replay/summary.json').read_text()))
with (src/'ready_continuation.json').open('x') as f:json.dump(report,f,indent=2)
print(json.dumps(dict(passed=True,plan=report['preparation'],sdk_vectors=report['sdk_replay']['encoded_replay_vectors'])),flush=True)
