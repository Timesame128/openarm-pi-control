"""Current-pose preparation; reuse calibration/components, no motor enable."""
import argparse,copy,hashlib,json,time
from pathlib import Path
import numpy as np
from deployment_contract import canonical_hash
from deployment_geometry import geometry,Dynamics,reviewed_path,qualify_path,trajectory_record
from gripper_execution import execution_profile
from gripper_control import PROFILE as GRIPPER
from joint2_control import PROFILE as J2
from execution_core import actuator_profile,J4_35_J2_PROFILE


def prepare(root,snapshot,base_file,base_source,j2_source,output):
    from mission_executor import verify_plan
    # The historical base is verified by its frozen owner, not reinterpreted.
    import os,subprocess,sys
    env=os.environ.copy();env['PYTHONPATH']=':'.join(map(str,[base_source,root,root/'pi_left_offline_adapter_20261021_v2']))
    code="from pathlib import Path;import json,sys;from mission_executor import verify_plan;p=Path(sys.argv[1]);verify_plan(json.loads(p.read_text()),Path(sys.argv[2]))"
    subprocess.run([sys.executable,'-c',code,str(base_file),str(base_source)],cwd=base_source,env=env,check=True)
    base=json.loads(base_file.read_text());accepted=json.loads((j2_source/'runs/20261026T125555Z_e9e2f4/summary.json').read_text())
    component=json.loads((j2_source/'preparation/plan.json').read_text())
    if not accepted['passed'] or not accepted['all_eight_disabled'] or component['plan_sha256']!=J2['accepted_component_plan_sha256']:
        raise ValueError('Accepted J2 evidence required')
    source=Path(__file__).parent
    for name in ('j2_bridge.py','j2_contract.py','j2_progress.py'):
        if hashlib.sha256((source/name).read_bytes()).hexdigest()!=component['source_sha256'][name]:raise ValueError('Changed accepted J2 source')
    state=json.loads(snapshot.read_text());home=np.asarray(state['qpos_rad'],float)
    if state['motor_status_codes']!=[0]*8:raise ValueError('Current disabled pose required')
    profile=execution_profile(base);g=geometry(root,base['source_plan_run']);d=Dynamics(root,g)
    opened=home.copy();opened[7]=profile['open_rad']
    goal=opened.copy();goal[[0,3,5]]=np.deg2rad([10.,35.,-25.])
    n=max(1,int(np.ceil(np.max(np.abs(goal[:7]-opened[:7]))/np.deg2rad(2.5))))
    knots=np.vstack((home,opened,*[opened+(goal-opened)*i/n for i in range(1,n+1)]))
    # J2/J3/J5/J7 stay at today's measured values throughout initialization.
    if not np.array_equal(knots[:,[1,2,4,6]],np.tile(home[[1,2,4,6]],(len(knots),1))):raise ValueError('Changed nonmoving arm joints')
    def qualify(start,end,max_duration=90.):
        path,limits=reviewed_path([start,end],max_duration,gripper_execution=profile)
        result=qualify_path(g,d,path,start,limits,gripper_execution=profile,gripper_control=GRIPPER,joint2_control=J2)
        if not result['passed']:raise ValueError('Path rejected '+json.dumps(result))
        return dict(start_raw=np.asarray(start).tolist(),goal_raw=np.asarray(end).tolist(),trajectory=trajectory_record(path,gripper_execution=profile),qualification=result)
    forward=[qualify(a,b) for a,b in zip(knots,knots[1:])]
    reverse=[qualify(b,a) for a,b in zip(knots,knots[1:])]
    returned=home.copy();returned[7]=profile['closed_rad']
    reverse.append(qualify(home,returned))
    scopes={}
    for name,endpoint in [('close',profile['closed_rad']),('open',profile['open_rad'])]:
        target=goal.copy();target[7]=endpoint
        scopes[name]=qualify(goal,target);scopes[name+'_return']=qualify(target,knots[-2])
    plan=copy.deepcopy(base);plan.pop('plan_sha256')
    from endpoint_tube import build
    tube=build(g,goal,profile,reviewed_path([goal,goal],gripper_execution=profile)[1])
    budget,stop=actuator_profile(J4_35_J2_PROFILE)
    plan.update(home_raw=home.tolist(),return_home_raw=returned.tolist(),initial_return_route=[returned.tolist(),home.tolist()],staged_targets=knots.tolist(),
        actuator_profile=J4_35_J2_PROFILE,command_budget_nm=budget.tolist(),feedback_stop_nm=stop.tolist(),
        joint2_control=copy.deepcopy(J2),joint2_origin_raw=component['origin_raw'][1],joint2_reference_anchor_raw=float(home[1]),
        gripper_control=copy.deepcopy(GRIPPER),gripper_scope_qualification=dict(passed=True,execution_scope_sha256=canonical_hash(profile),
            anchor_raw=goal.tolist(),paths=scopes,physical_validation_complete=False,scope='central_anchor_endpoint_sweeps_and_direct_exits'),
        forward_segments=forward,reverse_segments=reverse,maximum_policy_steps=3,session_maximum_s=900.,policy_window_s=330.,
        stage_settle_timeout_s=30.,candidate_hold_s=5.,hardware_control=False,physical_validation_complete=False,
        base_pose_is_historical=False,initial_current_pose_timestamp_ns=state['timestamp_ns'],initial_gripper_preparation='open_measured_endpoint_once',
        joint2_component_summary=str(j2_source/'runs/20261026T125555Z_e9e2f4/summary.json'),
        joint2_component_summary_sha256=hashlib.sha256((j2_source/'runs/20261026T125555Z_e9e2f4/summary.json').read_bytes()).hexdigest(),
        source_code_sha256={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(source.glob('*.py'))})
    plan['endpoint_tube']=tube
    # Remove obsolete historical references; per-segment certificates above are authoritative.
    for key in ('forward','qualification','initial_return_path','initial_return_qualification','recovery'):
        plan.pop(key,None)
    plan['plan_sha256']=canonical_hash(plan);verify_plan(plan,source)
    output.mkdir(exist_ok=False);(output/'plan.json').write_text(json.dumps(plan,indent=2))
    result=dict(passed=True,hardware_control=False,can_opened=False,plan_sha256=plan['plan_sha256'],home_raw=home.tolist(),
        target_raw=goal.tolist(),forward_nominal_s=sum(x['trajectory']['duration_s'] for x in forward),
        reverse_nominal_s=sum(x['trajectory']['duration_s'] for x in reverse),stages=len(forward),
        maximum_policy_steps=3,joint2_policy_cumulative_deg=.25,nominal_budget_nm=budget.tolist(),
        maximum_model_joint2_nm=max(x['qualification']['joint2_load']['peak_model_nm'] for x in forward+reverse+list(scopes.values())))
    (output/'summary.json').write_text(json.dumps(result,indent=2));return result


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);p.add_argument('--snapshot',type=Path,required=True)
    p.add_argument('--base-plan',type=Path,required=True);p.add_argument('--base-source',type=Path,required=True)
    p.add_argument('--j2-source',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    print(json.dumps(prepare(a.root,a.snapshot,a.base_plan,a.base_source,a.j2_source,a.output)),flush=True)
