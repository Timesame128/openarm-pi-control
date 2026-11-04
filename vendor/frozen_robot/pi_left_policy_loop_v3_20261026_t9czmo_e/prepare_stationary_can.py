"""Offline-only preparation from stopped-test evidence; no CAN socket opened."""
import hashlib,json,sys
from pathlib import Path
import numpy as np
root=Path('/home/timesame/openarm_reproduce_20261017');src=Path(__file__).parent
sys.path[:0]=[str(root),str(root/'pi_left_offline_adapter_20261021_v2')]
from deployment_contract import canonical_hash
from deployment_geometry import geometry,Dynamics,reviewed_path,trajectory_record,qualify_path
from stationary_can_check import SCOPE,validate_stationary_plan
from execution_core import VectorGuard,KP,KD

qualified_path=Path(sys.argv[1]);qualified=json.loads(qualified_path.read_text())
assert qualified['passed'] and qualified['all_motors_remained_disabled']
assert qualified['bus_status_at_stop']['healthy'] and qualified['can_frame_audit']['unexpected_local_frames']==0
assert qualified['native_feedback']['use_control_replies']
assert qualified['native_feedback']['state_requests_after_first_control']==0
assert qualified['native_feedback']['control_bursts']==3600
snapshot=json.loads((qualified_path.parent/'feedback_latest.json').read_text())
assert snapshot['motor_status_codes']==[0]*8
old=root/'pi_left_closed_loop_20261022_v10_feedback_mvjk3f4q/preparation/deployment_plan.json'
plan=json.loads(old.read_text());plan.pop('plan_sha256')
home=np.asarray(snapshot['qpos_rad'],float);g=geometry(root,plan['source_plan_run']);dynamics=Dynamics(root,g)
path,limits=reviewed_path([home,home]);review=qualify_path(g,dynamics,path,home,limits)
assert review['passed']
plan.update(diagnostic_scope=SCOPE,diagnostic_duration_s=120,maximum_policy_steps=0,return_only=True,
    home_raw=home.tolist(),return_home_raw=home.tolist(),staged_targets=[home.tolist(),home.tolist()],
    initial_return_route=[home.tolist()],forward=trajectory_record(path),initial_return_path=trajectory_record(path),session_maximum_s=140)
plan['source_code_sha256']={f.name:hashlib.sha256(f.read_bytes()).hexdigest() for f in sorted(src.glob('*.py'))}
plan['plan_sha256']=canonical_hash(plan);validate_stationary_plan(plan)
guard=VectorGuard(home,np.maximum(np.r_[g.model.lower,g.gripper.closed],home-np.r_[np.repeat(np.deg2rad(1.55),7),.012]),
    np.minimum(np.r_[g.model.upper,g.gripper.open],home+np.r_[np.repeat(np.deg2rad(1.55),7),.012]),profile=plan['actuator_profile'])
for i in range(2401):guard.encode_vector(home,home,np.zeros(8),KP,KD,np.r_[.65*dynamics.gravity(home)[:7],0.],i*.05)
out=src/'stationary_preparation';out.mkdir(exist_ok=False)
(out/'plan.json').write_text(json.dumps(plan,indent=2))
(out/'ready.json').write_text(json.dumps(dict(passed=True,hardware_control=False,can_socket_opened=False,scope=SCOPE,
    plan_sha256=plan['plan_sha256'],raw_reference=home.tolist(),reference_deg=np.rad2deg(home[:7]).tolist(),
    geometry=review,memory_only_vectors=2401,stopped_qualification=str(qualified_path),
    note='This is not a full-loop acceptance plan. No authorization file is created.'),indent=2))
print(json.dumps(dict(passed=True,plan_sha256=plan['plan_sha256'],memory_only_vectors=2401,reference_deg=np.rad2deg(home[:7]).tolist())))
