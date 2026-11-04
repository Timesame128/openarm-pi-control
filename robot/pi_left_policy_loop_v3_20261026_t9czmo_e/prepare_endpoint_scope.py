"""CPU-only endpoint sweep/return qualification of an existing reviewed scene.

No motor snapshot is taken and no authorization is produced. The base pose can
be historical: this creates review material, not evidence of today's pose.
"""
import argparse,hashlib,json,time
from pathlib import Path
import numpy as np
from deployment_contract import canonical_hash
from deployment_geometry import geometry,Dynamics,reviewed_path,qualify_path,trajectory_record
from gripper_execution import endpoint_profile
from mission_executor import verify_plan


def prepare(root,base_file,base_source,output):
    base=json.loads(base_file.read_text());verify_plan(base,base_source)
    g=geometry(root,base['source_plan_run']);dynamics=Dynamics(root,g)
    profile=endpoint_profile(g.gripper)
    anchor=np.asarray(base['staged_targets'][-1],float)
    predecessor=np.asarray(base['staged_targets'][-2],float)
    for q in base['staged_targets']+base['initial_return_route']:
        g.gripper.check_position(float(q[7]))
    paths={};began=time.monotonic()
    for intent,endpoint in [('close',profile['closed_rad']),('open',profile['open_rad'])]:
        goal=anchor.copy();goal[7]=endpoint
        for name,start,end in [(intent,anchor,goal),(intent+'_return',goal,predecessor)]:
            path,limits=reviewed_path([start,end],profile['maximum_motion_s'],gripper_execution=profile)
            report=qualify_path(g,dynamics,path,start,limits,gripper_execution=profile)
            if not report['passed']:raise ValueError('Endpoint scope path rejected: '+name+' '+json.dumps(report))
            paths[name]=dict(start_raw=start.tolist(),goal_raw=end.tolist(),trajectory=trajectory_record(path),qualification=report)
    scope=dict(passed=True,execution_scope_sha256=canonical_hash(profile),anchor_raw=anchor.tolist(),
        paths=paths,physical_validation_complete=False,scope='central_anchor_endpoint_sweeps_and_direct_exits',
        note='Every actual arm+gripper proposal still needs continuous path/load qualification')
    plan=dict(base)
    plan.pop('plan_sha256',None)
    plan.update(gripper_execution=profile,gripper_scope_qualification=scope,
        gripper_speed_rad_s=profile['speed_rad_s'],hardware_control=False,actions_executed=0,
        physical_validation_complete=False,
        base_plan_sha256=base['plan_sha256'],base_pose_is_historical=True,
        gripper_endpoint_mode_requires_new_authorization=True,
        source_code_sha256={f.name:hashlib.sha256(f.read_bytes()).hexdigest() for f in sorted(Path(__file__).parent.glob('*.py'))})
    worst=max(paths[k]['trajectory']['duration_s'] for k in ('close','open'))
    plan['policy_window_s']=min(360.,base['maximum_policy_steps']*(worst+base['stage_settle_timeout_s']+5.))
    plan['plan_sha256']=canonical_hash(plan)
    verify_plan(plan,Path(__file__).parent)
    output.mkdir(exist_ok=False)
    (output/'endpoint_candidate_plan.json').write_text(json.dumps(plan,indent=2,allow_nan=False))
    summary=dict(passed=True,hardware_control=False,can_opened=False,model_inference=False,
        base_plan_sha256=base['plan_sha256'],candidate_plan_sha256=plan['plan_sha256'],
        gripper_execution=profile,execution_scope_sha256=canonical_hash(profile),
        actual_current_pose_verified=False,physical_validation_complete=False,
        path_summaries={k:dict(duration_s=v['trajectory']['duration_s'],passed=v['qualification']['passed'],
            clearances=v['qualification']['continuous']['continuous_lower_bounds_m']) for k,v in paths.items()},
        cpu_elapsed_s=time.monotonic()-began)
    (output/'qualification_summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False))
    return summary


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True)
    p.add_argument('--base-plan',type=Path,required=True);p.add_argument('--base-source',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    print(json.dumps(prepare(a.root,a.base_plan,a.base_source,a.output)),flush=True)
