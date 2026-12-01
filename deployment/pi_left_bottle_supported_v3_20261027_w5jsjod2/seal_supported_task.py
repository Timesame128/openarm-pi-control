"""Reuse unchanged approach certificates; add the fixed-arm contact envelope."""
import argparse,copy,hashlib,json,sys
from dataclasses import asdict
from pathlib import Path
import numpy as np
from deployment_contract import canonical_hash
from deployment_geometry import geometry,Dynamics,reviewed_path,qualify_path,trajectory_record
from gripper_control import PROFILE as GRIPPER
from joint2_control import PROFILE as J2
from task_profile import PROFILE
from contact_control import Profile
from supported_contract import verify_task_plan


def seal(root,candidate,output):
    original=json.loads(candidate.read_text());plan=copy.deepcopy(original);plan.pop('plan_sha256')
    output.mkdir(exist_ok=False)
    g=geometry(root,plan['source_plan_run']);d=Dynamics(root,g)
    # Fingers alone may intentionally contact the target, and only after the
    # runtime alignment gate. Palm, wrist, table, platform and arm stay checked.
    g.task_finger_contact_authorized=True
    start=np.asarray(plan['staged_targets'][-1],float);goal=start.copy()
    goal[7]=g.gripper.motor_for_aperture(.058)
    path,limits=reviewed_path([start,goal],90.,gripper_execution=plan['gripper_execution'])
    report=qualify_path(g,d,path,start,limits,gripper_execution=plan['gripper_execution'],
                        gripper_control=GRIPPER,joint2_control=J2)
    if not report['passed']:
        (output/'contact_rejection.json').write_text(json.dumps(report,indent=2))
        raise ValueError('Supported contact envelope blocked')
    envelope=dict(start_raw=start.tolist(),goal_raw=goal.tolist(),
        trajectory=trajectory_record(path,gripper_execution=plan['gripper_execution']),qualification=report,
        only_intentional_contacts=['openarm_left_ee_link1','openarm_left_ee_link2'])
    # No old central-anchor endpoint tube or full-close proof is carried into
    # object contact. They are replaced by this exact fixed-arm58..134mm sweep.
    plan.pop('gripper_scope_qualification',None)
    plan.update(task_profile=copy.deepcopy(PROFILE),contact_profile=asdict(Profile()),
        contact_envelope=envelope,task_contact_scope_pending=False,maximum_policy_steps=0,
        session_maximum_s=PROFILE['session_maximum_s'],
        outward_soft_deadline_s=PROFILE['outward_soft_deadline_s'],lift_authorized=False,
        task_prompt='Gently grasp the upright empty red-capped water bottle between the open fingers on the wooden platform. The bottle was approximately25cm in front of the initial gripper. Close the fingers around the bottle without lifting it.',
        geometric_approach=True,calibrated_visual_xyz=False,
        required_local_alignment='operator confirmation after arrival; not inferred from model close sign',
        approach_certificate_reuse=dict(candidate_path=str(candidate),
            candidate_sha256=hashlib.sha256(candidate.read_bytes()).hexdigest(),
            scope='same scene, knots, speed, acceleration, dynamics budgets and shared reference clock',
            hardware_control=False))
    plan['source_code_sha256']={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in Path(__file__).parent.glob('*.py')}
    plan['plan_sha256']=canonical_hash(plan)
    verify_task_plan(plan,Path(__file__).parent)
    (output/'plan.json').write_text(json.dumps(plan,indent=2))
    summary=dict(passed=True,hardware_control=False,plan_sha256=plan['plan_sha256'],
        approach_certificates_reused=True,contact_envelope_passed=True,
        approach_reference_s=sum(s['trajectory']['duration_s'] for s in plan['forward_segments']),
        return_reference_s=sum(s['trajectory']['duration_s'] for s in plan['reverse_segments']),
        stages=len(plan['forward_segments']),maximum_session_s=plan['session_maximum_s'],
        lift_authorized=False,actual_grasp_started=False)
    (output/'summary.json').write_text(json.dumps(summary,indent=2))
    return summary


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True)
    p.add_argument('--candidate',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();print(json.dumps(seal(a.root,a.candidate,a.output)),flush=True)
