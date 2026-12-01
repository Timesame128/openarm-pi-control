"""Bind the accepted gripper controller into a new software-only mission plan."""
import argparse,copy,hashlib,json,time
from pathlib import Path
from deployment_contract import canonical_hash
from deployment_geometry import geometry,Dynamics,reviewed_path,qualify_path,trajectory_record
from mission_executor import verify_plan
from gripper_control import PROFILE


def prepare(root,base_runtime,output):
    source=Path(__file__).parent
    base=json.loads((base_runtime/'scope_release_compact/endpoint_candidate_plan.json').read_text())
    # Verify the old plan with its original owner; never reinterpret its hash
    # as authorizing the new progress exception.
    import subprocess,sys,os
    script="import json;from pathlib import Path;from mission_executor import verify_plan;p=Path(__import__('sys').argv[1]);verify_plan(json.loads((p/'scope_release_compact/endpoint_candidate_plan.json').read_text()),p)"
    env=os.environ.copy();env['PYTHONPATH']=os.pathsep.join([str(base_runtime),str(root),str(root/'pi_left_offline_adapter_20261021_v2')])
    subprocess.run([sys.executable,'-c',script,str(base_runtime)],cwd=base_runtime,env=env,check=True)
    plan=copy.deepcopy(base);plan.pop('plan_sha256')
    plan.update(gripper_control=copy.deepcopy(PROFILE),hardware_control=False,physical_validation_complete=False,
                base_pose_is_historical=True,integrated_controller_hardware_qualified=False,
                base_plan_sha256=base['plan_sha256'])
    g=geometry(root,base['source_plan_run']);dynamics=Dynamics(root,g);profile=plan['gripper_execution']
    for name,item in plan['gripper_scope_qualification']['paths'].items():
        path,limits=reviewed_path([item['start_raw'],item['goal_raw']],90.,gripper_execution=profile)
        report=qualify_path(g,dynamics,path,item['start_raw'],limits,gripper_execution=profile,gripper_control=PROFILE)
        if not report['passed']:raise ValueError('Integrated sweep/exit rejected: '+name+' '+json.dumps(report))
        item['qualification']=report
    plan['policy_window_s']=min(360.,plan['maximum_policy_steps']*(90.+plan['stage_settle_timeout_s']+5.))
    plan['source_code_sha256']={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(source.glob('*.py'))}
    plan['plan_sha256']=canonical_hash(plan);verify_plan(plan,source)
    output.mkdir(exist_ok=False)
    (output/'integrated_candidate_plan.json').write_text(json.dumps(plan,indent=2,allow_nan=False))
    result=dict(passed=True,hardware_control=False,can_opened=False,actual_current_pose_verified=False,
                plan_sha256=plan['plan_sha256'],accepted_component_plan_sha256=PROFILE['accepted_component_plan_sha256'],
                controller_sha256=canonical_hash(PROFILE),
                scope='software integration and historical-pose sweep/exit qualification only',
                paths={k:dict(passed=v['qualification']['passed'],clock=v['qualification']['governed_reference'],
                              governed_load_nm=v['qualification']['dynamics']['governed_peak_model_torque_nm'])
                       for k,v in plan['gripper_scope_qualification']['paths'].items()})
    (output/'summary.json').write_text(json.dumps(result,indent=2));return result


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);p.add_argument('--base-runtime',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    print(json.dumps(prepare(a.root,a.base_runtime,a.output)),flush=True)
