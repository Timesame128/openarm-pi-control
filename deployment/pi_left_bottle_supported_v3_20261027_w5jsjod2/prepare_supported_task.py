"""Prepare the corrected scene and open-gripper approach, CPU only."""
import argparse,copy,hashlib,json,math,shutil,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
from deployment_contract import canonical_hash
from deployment_geometry import geometry,Dynamics,reviewed_path,qualify_path,trajectory_record
from fast_kinematics import solve_ik
from offline_adapter import Limits
from gripper_control import PROFILE as GRIPPER
from joint2_control import PROFILE as J2
from task_profile import PROFILE,NAME,BUDGET,FEEDBACK_STOP


def prepare(root,capture,base_plan,output):
    data=json.loads(capture.read_text());snapshots=data['snapshots']
    if len(snapshots)<3 or any(x['motor_status_codes']!=[0]*8 for x in snapshots):
        raise ValueError('Actual disabled snapshots required')
    initial=np.asarray(snapshots[-1]['qpos_rad'],float)
    base=json.loads(base_plan.read_text());output.mkdir(exist_ok=False)
    old_scene=Path(base['source_plan_run']);scene=output/'scene';scene.mkdir()
    for directory in ['geometry','assembly']:
        shutil.copytree(old_scene/directory,scene/directory)
    for name in base['source_sha256']:
        if name=='combined_scene.xml':continue
        destination=scene/name
        if not destination.exists():
            destination.parent.mkdir(parents=True,exist_ok=True)
            shutil.copyfile(old_scene/name,destination)
    # Compute the initial TCP before constructing the measured task scene.
    initial_geometry=geometry(root,old_scene)
    tcp=initial_geometry.model.fk(initial[:7])[:3,3]
    scene_config=dict(support_height_m=.125,platform_front_from_initial_tcp_m=.215,
                      bottle_diameter_m=.065,bottle_height_m=.20,
                      bottle_forward_from_initial_tcp_m=.25,initial_tcp_base_m=tcp.tolist(),
                      task_profile=NAME,source='operator measurements; approximate tabletop registration',
                      horizontal_inflation_m=.010,vertical_inflation_m=.034,
                      bottle_horizontal_inflation_m=.015)
    (scene/'task_scene.json').write_text(json.dumps(scene_config,indent=2))
    g=geometry(root,scene);d=Dynamics(root,g)
    (scene/'combined_scene.xml').write_text(g.mjcf)
    profile=base['gripper_execution'];opened=initial.copy();opened[7]=profile['open_rad']
    target=np.eye(4);target[:3,:3]=Rotation.from_euler('y',25,degrees=True).as_matrix()
    target[:3,3]=[tcp[0]+.25,tcp[1],.125+.10-.674]
    target[:3,3]-=.040*target[:3,0]
    lower=g.model.lower.copy();upper=g.model.upper.copy()
    origin=base['joint2_origin_raw'];lower[1]=origin-math.radians(.25);upper[1]=origin+math.radians(.25)
    seed=np.deg2rad([0,0,-10,45,5,25,-10]);seed=np.clip(seed,lower+1e-9,upper-1e-9)
    solution=solve_ik(g,target,seed,lower,upper,Limits(),max_evaluations=300,restarts=True)
    if not solution['reached']:raise ValueError('Corrected task pregrasp IK failed')
    goal=np.r_[g.calibration.raw_q(solution['q']),opened[7]]
    # Approach along a Cartesian corridor instead of swinging the palm through
    # the cylinder on a single joint-space shortcut. Each resulting reference
    # segment is still independently checked in joint space below.
    start_pose=g.model.fk(opened[:7]);rotations=Slerp([0.,1.],Rotation.from_matrix(np.stack([start_pose[:3,:3],target[:3,:3]])))
    route=[initial,opened];previous=opened.copy()
    for fraction in np.linspace(0.,1.,25)[1:]:
        pose=np.eye(4);pose[:3,:3]=rotations([fraction]).as_matrix()[0]
        pose[:3,3]=start_pose[:3,3]+fraction*(target[:3,3]-start_pose[:3,3])
        solved=solve_ik(g,pose,previous[:7],lower,upper,Limits(),max_evaluations=150,restarts=False)
        if not solved['reached']:raise ValueError('Cartesian corridor IK failed at '+str(fraction))
        next_q=np.r_[g.calibration.raw_q(solved['q']),opened[7]]
        pieces=max(1,int(np.ceil(np.max(np.abs(next_q[:7]-previous[:7]))/math.radians(2.5))))
        route.extend([previous+(next_q-previous)*i/pieces for i in range(1,pieces+1)])
        previous=next_q
    knots=np.asarray(route);goal=knots[-1].copy()
    def qualify(a,b):
        path,limits=reviewed_path([a,b],90.,gripper_execution=profile)
        report=qualify_path(g,d,path,a,limits,gripper_execution=profile,
                            gripper_control=GRIPPER,joint2_control=J2)
        if not report['passed']:
            (output/'path_rejection.json').write_text(json.dumps(dict(start_raw=np.asarray(a).tolist(),
                goal_raw=np.asarray(b).tolist(),report=report),indent=2))
            raise ValueError('Task path geometry/load rejected; inspect path_rejection.json')
        return dict(start_raw=np.asarray(a).tolist(),goal_raw=np.asarray(b).tolist(),
                    trajectory=trajectory_record(path,gripper_execution=profile),qualification=report)
    forward=[qualify(a,b) for a,b in zip(knots,knots[1:])]
    reverse=[qualify(b,a) for a,b in zip(knots,knots[1:])]
    returned=initial.copy();returned[7]=profile['closed_rad'];reverse.append(qualify(initial,returned))
    plan=copy.deepcopy(base);plan.pop('plan_sha256')
    plan.update(source_plan_run=str(scene),source_sha256={n:hashlib.sha256((scene/n).read_bytes()).hexdigest()
                for n in list(base['source_sha256'])+['task_scene.json']},task_profile=copy.deepcopy(PROFILE),
                home_raw=initial.tolist(),return_home_raw=returned.tolist(),initial_return_route=[returned.tolist(),initial.tolist()],
                staged_targets=knots.tolist(),forward_segments=forward,reverse_segments=reverse,
                command_budget_nm=BUDGET.tolist(),feedback_stop_nm=FEEDBACK_STOP.tolist(),actuator_profile=NAME,
                endpoint_tube=None,task_scene=scene_config,maximum_policy_steps=3,
                session_maximum_s=1200.,task_prompt='Pick up the upright empty red-capped water bottle on the wooden platform about25cm in front of the gripper. Approach it with open fingers.',
                joint2_reference_anchor_raw=float(initial[1]),physical_validation_complete=False,
                hardware_control=False,task_contact_scope_pending=True)
    plan['source_code_sha256']={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in Path(__file__).parent.glob('*.py')}
    plan['plan_sha256']=canonical_hash(plan)
    (output/'approach_candidate.json').write_text(json.dumps(plan,indent=2))
    report=dict(passed=True,scope='open_gripper_approach_and_return_only_contact_integration_pending',
                hardware_control=False,output=str(output),scene=str(scene),goal_raw=goal.tolist(),
                goal_deg=np.rad2deg(goal[:7]).tolist(),forward_reference_s=sum(x['trajectory']['duration_s'] for x in forward),
                reverse_reference_s=sum(x['trajectory']['duration_s'] for x in reverse),stages=len(forward),
                proposed_budget_nm=BUDGET.tolist(),proposed_budget_not_yet_authorized=True,
                plan_sha256=plan['plan_sha256'])
    (output/'summary.json').write_text(json.dumps(report,indent=2));return report


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True)
    p.add_argument('--capture',type=Path,required=True);p.add_argument('--base-plan',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    print(json.dumps(prepare(a.root,a.capture,a.base_plan,a.output)),flush=True)
