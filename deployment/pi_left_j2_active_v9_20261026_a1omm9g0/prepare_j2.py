"""CPU-only current-pose J2 forward/return and actual-envelope qualification."""
import argparse,hashlib,json,os,sys
from pathlib import Path
import numpy as np
ROOT=Path('/home/timesame/openarm_reproduce_20261017');RUNTIME=Path(os.environ['PI_INTEGRATED_RUNTIME'])
sys.path[:0]=[str(RUNTIME),str(ROOT),str(ROOT/'pi_left_offline_adapter_20261021_v2')]
from deployment_geometry import geometry,Dynamics,reviewed_path,qualify_path,trajectory_record
from deployment_contract import canonical_hash
from j2_contract import SCOPE,PARAMETERS as P,validate_plan
from execution_core import VectorGuard,PhysicalBridge


def prepare(snapshot,output,origin_summary):
    states=json.loads(snapshot.read_text());initial=np.asarray(states[-1]['qpos_rad'],float)
    if len(states)<3 or any(s['motor_status_codes']!=[0]*8 for s in states):raise ValueError('Three disabled snapshots required')
    original=json.loads(origin_summary.read_text());origin=initial.copy();origin[1]=original['initial']['qpos_rad'][1]
    runtime_plan=json.loads((RUNTIME/'integration_release/integrated_candidate_plan.json').read_text())
    from mission_executor import verify_plan
    verify_plan(runtime_plan,RUNTIME)
    g=geometry(ROOT,runtime_plan['source_plan_run'],official_finger_geometry=True);d=Dynamics(ROOT,g)
    phases=[];start=initial.copy()
    for name in ('j2_recover_origin','j2_outward','j2_return'):
        goal=origin.copy()
        if name=='j2_outward':goal[1]+=P['delta_rad']
        path,limits=reviewed_path([start,goal],90.);proof=qualify_path(g,d,path,initial,limits)
        if not proof['passed'] or proof['dynamics']['peak_model_torque_nm'][1]>P['command_budget_nm']:
            raise ValueError('J2 path/load rejected '+name+' '+json.dumps(proof))
        phases.append(dict(name=name,start_raw=start.tolist(),goal_raw=goal.tolist(),trajectory=trajectory_record(path),qualification=proof));start=goal
    lower=origin.copy();upper=origin.copy();lower[1]-=P['actual_envelope_rad'];upper[1]+=P['actual_envelope_rad']
    safety,limits=reviewed_path([lower,upper],90.);sweep=qualify_path(g,d,safety,initial,limits)
    if not sweep['passed'] or sweep['dynamics']['peak_model_torque_nm'][1]>P['command_budget_nm']:raise ValueError('J2 actual envelope rejected')
    # Full packet encoding including bounded +/-trim at each reference point.
    count=0;peak=0.
    for phase in phases:
        q=np.asarray(phase['trajectory']['positions']);guard=VectorGuard(initial,initial-P['inactive_drift_rad'],initial+P['inactive_drift_rad'])
        guard.lower[1]=initial[1]-P['actual_envelope_rad'];guard.upper[1]=initial[1]+P['actual_envelope_rad'];guard.budget[1]=P['command_budget_nm']
        for i,reference in enumerate(q):
            age=i*.05;encoded=guard.encode_vector(reference,reference,np.zeros(8),np.r_[0.,230.,np.zeros(6)],np.r_[0.,2.7,np.zeros(6)],np.zeros(8),age)
            count+=1;peak=max(peak,abs(encoded[1]['nominal']))
    source=Path(__file__).parent
    plan=dict(scope=SCOPE,parameters=P,initial_raw=initial.tolist(),initial_timestamp_ns=states[-1]['timestamp_ns'],
        origin_raw=origin.tolist(),origin_summary=str(origin_summary),origin_summary_sha256=hashlib.sha256(origin_summary.read_bytes()).hexdigest(),
        phases=phases,safety_sweep=sweep,motor_ids_enabled=[2],gripper_enabled=False,right_arm_read=False,right_arm_commanded=False,
        runtime=str(RUNTIME),runtime_plan_sha256=runtime_plan['plan_sha256'],source_plan_run=runtime_plan['source_plan_run'],
        runtime_source_sha256=runtime_plan['source_code_sha256'],source_sha256={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(source.glob('*.py'))},
        hardware_control=False,physical_validation_complete=False)
    plan['plan_sha256']=canonical_hash(plan);validate_plan(plan)
    output.mkdir(exist_ok=False);(output/'plan.json').write_text(json.dumps(plan,indent=2))
    result=dict(passed=True,hardware_control=False,can_opened=False,plan_sha256=plan['plan_sha256'],initial_raw=initial.tolist(),
        delta_deg=.25,model_peak_j2_nm=sweep['dynamics']['peak_model_torque_nm'][1],sdk_vectors=count,maximum_encoded_nominal_nm=peak,
        durations_s=[p['trajectory']['duration_s'] for p in phases],continuous_bounds_m=sweep['continuous']['continuous_lower_bounds_m'])
    (output/'summary.json').write_text(json.dumps(result,indent=2));return result


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--snapshot',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--origin-summary',type=Path,required=True);a=p.parse_args();print(json.dumps(prepare(a.snapshot,a.output,a.origin_summary)),flush=True)
