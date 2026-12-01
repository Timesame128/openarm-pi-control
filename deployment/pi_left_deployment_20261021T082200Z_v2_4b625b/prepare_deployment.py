"""Rebase the saved 35-degree route to the existing disabled snapshot, on CPU."""
import argparse,json,hashlib,sys
from dataclasses import asdict
from pathlib import Path
import numpy as np

def main():
    p=argparse.ArgumentParser();p.add_argument('--root',required=True,type=Path);p.add_argument('--plan-run',required=True,type=Path)
    p.add_argument('--snapshot',required=True,type=Path);p.add_argument('--output',required=True,type=Path);a=p.parse_args()
    sys.path.insert(0,str(a.root/'pi_left_offline_adapter_20261021_v2'))
    from deployment_contract import DeploymentContract,canonical_hash
    from deployment_geometry import geometry,Dynamics,reviewed_path,qualify_path,trajectory_record
    a.output.mkdir(exist_ok=False)
    selected=json.loads((a.plan_run/'selected_initialization.json').read_text());snapshot=json.loads(a.snapshot.read_text())
    if snapshot['motor_status_codes']!=[0]*8:raise ValueError('Plan from a disabled snapshot only')
    knots=np.asarray(selected['staged_raw_motor_targets'],float);home=np.asarray(snapshot['qpos_rad'],float)
    if home.shape!=(8,) or not np.isfinite(home).all() or np.max(np.abs(knots[0]-home))>.003:raise ValueError('Changed starting posture requires review')
    knots[0]=home;g=geometry(a.root,a.plan_run);dynamics=Dynamics(a.root,g)
    path,limits=reviewed_path(knots);qualified=qualify_path(g,dynamics,path,home,limits)
    if not qualified['passed']:raise ValueError('Actual-start route qualification failed: '+json.dumps(qualified))
    contract=DeploymentContract();contract.validate()
    hashes={name:hashlib.sha256((a.plan_run/name).read_bytes()).hexdigest() for name in ('selected_initialization.json','combined_scene.xml')}
    source={f.name:hashlib.sha256(f.read_bytes()).hexdigest() for f in sorted(Path(__file__).parent.glob('*.py'))}
    plan=dict(schema='left_bounded_deployment_v1',source_plan_run=str(a.plan_run),source_sha256=hashes,source_code_sha256=source,
        home_raw=home.tolist(),staged_targets=knots.tolist(),candidate_q_deg=np.rad2deg(knots[-1,:7]).tolist(),
        forward=trajectory_record(path),qualification=qualified,contract=asdict(contract),
        speed_deg_s=.25,acceleration_deg_s2=.25,gripper_speed_rad_s=.002,stage_settle_timeout_s=20.,
        stage_minimum_stable_s=1.5,candidate_hold_s=10.,policy_window_s=60.,maximum_policy_steps=1,session_maximum_s=900.,
        right_arm_read=False,right_arm_commanded=False,hardware_control=False,actions_executed=0,
        physical_validation_complete=False,requires_current_operator_observation=True)
    plan['plan_sha256']=canonical_hash(plan)
    with (a.output/'deployment_plan.json').open('x') as f:json.dump(plan,f,indent=2,allow_nan=False)
    summary={k:plan[k] for k in ('plan_sha256','candidate_q_deg','contract','speed_deg_s','candidate_hold_s','policy_window_s','maximum_policy_steps','session_maximum_s')}
    summary.update(passed=True,forward_duration_s=path['duration_s'],nominal_return_duration_s=path['duration_s'],minimum_clearances=qualified['continuous']['continuous_lower_bounds_m'],peak_model_torque_nm=qualified['dynamics']['peak_model_torque_nm'],physical_validation_complete=False,hardware_control=False,actions_executed=0)
    (a.output/'prepare_summary.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary),flush=True)
if __name__=='__main__':main()

