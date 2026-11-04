"""Separately reviewed return after a completed policy step; never runs policy."""
import argparse,hashlib,json,sys,time
from dataclasses import asdict
from pathlib import Path
import numpy as np

def return_knots(start,goal):
    start,goal=[np.asarray(q,float) for q in (start,goal)]
    if any(q.shape!=(8,) or not np.isfinite(q).all() for q in (start,goal)):
        raise ValueError('Malformed return pose')
    maximum=float(np.max(np.abs(goal[:7]-start[:7])))
    if maximum>np.deg2rad(40.) or abs(goal[7]-start[7])>.003:
        raise ValueError('Return exceeds separately reviewed scope')
    return np.linspace(start,goal,max(1,int(np.ceil(maximum/np.deg2rad(3.))))+1)

def return_goal(prior,snapshot,keep_gripper):
    goal=np.asarray(prior['return_home_raw'],float).copy()
    if goal.shape!=(8,) or not np.isfinite(goal).all():raise ValueError('Malformed original return')
    if keep_gripper:goal[7]=float(snapshot['qpos_rad'][7])
    return goal

def main():
    p=argparse.ArgumentParser();p.add_argument('mode',choices=['prepare','qualify','execute'])
    p.add_argument('--root',required=True,type=Path);p.add_argument('--output',required=True,type=Path)
    p.add_argument('--prior-plan',type=Path);p.add_argument('--prior-summary',type=Path)
    p.add_argument('--snapshot',type=Path);p.add_argument('--plan',type=Path);p.add_argument('--authorization',type=Path)
    p.add_argument('--keep-current-gripper',action='store_true',help='Explicit user-requested stow: preserve current finger position during arm return')
    a=p.parse_args();sys.path.insert(0,str(a.root));sys.path.insert(0,str(a.root/'pi_left_offline_adapter_20261021_v2'))
    from mission_executor import Mission,verify_plan,atomic
    from deployment_geometry import geometry,Dynamics,reviewed_path,qualify_path,trajectory_record,unpack_trajectory
    from deployment_contract import canonical_hash
    from execution_core import array8,VectorGuard,KP,KD,DEG
    from deployment_bridge import DeploymentBridge,progress_axes
    if a.mode=='prepare':
        prior=json.loads(a.prior_plan.read_text());verify_plan(prior,a.prior_plan.parent.parent)
        stopped=json.loads(a.prior_summary.read_text());snapshot=json.loads(a.snapshot.read_text())
        if (stopped.get('plan_sha256')!=prior['plan_sha256'] or stopped.get('checkpoint_actions_executed')!=1
            or not stopped.get('all_left_motors_disabled_after') or snapshot['motor_status_codes']!=[0]*8):
            raise ValueError('Needs matching completed checkpoint and disabled current snapshot')
        goal=return_goal(prior,snapshot,a.keep_current_gripper);knots=return_knots(snapshot['qpos_rad'],goal)
        g=geometry(a.root,prior['source_plan_run'],official_finger_geometry=a.keep_current_gripper);dynamics=Dynamics(a.root,g)
        path,limits=reviewed_path(knots);qualified=qualify_path(g,dynamics,path,knots[0],limits)
        if not qualified['passed']:raise ValueError('Independent return path failed: '+json.dumps(qualified))
        plan=dict(prior)
        for key in ('plan_sha256','recovery','initial_return_path','initial_return_qualification','resumed_from_source_stage','resumed_source_segment_fraction','source_corridor_distance_rad'):plan.pop(key,None)
        plan.update(schema='left_separate_return_only_v1',return_only=True,home_raw=knots[0].tolist(),return_home_raw=goal.tolist(),
            staged_targets=knots.tolist(),initial_return_route=knots[::-1].tolist(),candidate_q_deg=np.rad2deg(goal[:7]).tolist(),
            forward=trajectory_record(path),qualification=qualified,maximum_policy_steps=0,session_maximum_s=600.,
            gripper_goal_policy='keep_current_user_requested_stowed' if a.keep_current_gripper else 'original_home_gripper',
            gripper_geometry_mode='official_motor_joints' if a.keep_current_gripper else 'registered_measured_mapping',
            original_checkpoint_session=stopped['session'],original_checkpoint_plan_sha256=prior['plan_sha256'],
            original_checkpoint_summary_sha256=hashlib.sha256(a.prior_summary.read_bytes()).hexdigest(),
            original_checkpoint_summary_path=str(a.prior_summary),
            source_code_sha256={f.name:hashlib.sha256(f.read_bytes()).hexdigest() for f in sorted(Path(__file__).parent.glob('*.py'))})
        plan['plan_sha256']=canonical_hash(plan);a.output.mkdir(exist_ok=False)
        atomic(a.output/'deployment_plan.json',plan)
        summary=dict(passed=True,hardware_control=False,checkpoint_actions_executed=0,scope='Only independent return; no repeated initialization or checkpoint',
            plan_sha256=plan['plan_sha256'],actuator_profile=plan['actuator_profile'],command_budget_nm=plan['command_budget_nm'],
            duration_s=path['duration_s'],start_deg=np.rad2deg(knots[0,:7]).tolist(),goal_deg=np.rad2deg(goal[:7]).tolist(),
            gripper_goal_policy=plan['gripper_goal_policy'],gripper_goal_rad=float(goal[7]),
            minimum_clearances=qualified['continuous']['continuous_lower_bounds_m'],peak_model_torque_nm=qualified['dynamics']['peak_model_torque_nm'])
        atomic(a.output/'prepare_summary.json',summary);print(json.dumps(summary),flush=True);return
    plan=json.loads(a.plan.read_text());verify_plan(plan,Path(__file__).parent)
    if not plan.get('return_only') or plan['maximum_policy_steps']!=0:raise ValueError('Only reviewed return-only plan accepted')
    if a.mode=='qualify':
        g=geometry(a.root,plan['source_plan_run'],official_finger_geometry=plan.get('gripper_geometry_mode')=='official_motor_joints');dynamics=Dynamics(a.root,g)
        home=array8(plan['home_raw']);knots=np.asarray(plan['staged_targets']);pad=np.r_[np.repeat(1.55*DEG,7),.012]
        low=np.maximum(np.r_[g.model.lower,g.gripper.closed],knots.min(axis=0)-pad)
        high=np.minimum(np.r_[g.model.upper,g.gripper.open],knots.max(axis=0)+pad)
        guard=VectorGuard(home,low,high,profile=plan['actuator_profile']);g0=dynamics.gravity(home);ff0=.65*g0
        axes=np.r_[np.max(np.abs(knots[:,:7]-home[:7]),axis=0)>25/65535/2,False]
        bridge=DeploymentBridge(home,home+(g0-ff0)/KP,g0,ff0,7.95,trim_axes=axes)
        previous=home.copy();limited=np.zeros(8,bool);quantum=25/65535
        references=unpack_trajectory(plan['forward'])['positions']
        for i,desired in enumerate(references):
            age=8.+i*.05;actual=np.rint((desired+12.5)/quantum)*quantum-12.5
            moving=np.abs(desired-previous)>1e-12
            wire,ff=bridge.update(desired,dynamics.gravity(actual),age,actual,moving,limited)
            encoded=guard.encode_vector(wire,actual,np.zeros(8),KP,KD,ff,age)
            guard.check_progress(encoded,actual,desired,age,progress_axes(axes,moving,desired,actual),np.where(moving,np.sign(desired-previous),0.))
            limited=np.array([e['limited'] for e in encoded]);previous=desired.copy()
        a.output.mkdir(exist_ok=False);summary=dict(passed=True,hardware_control=False,can_socket_opened=False,checkpoint_actions_executed=0,
            encoded_replay_vectors=len(references),maximum_nominal_request_nm=guard.peak_nominal.tolist(),scope='Ideal quantized feedback SDK memory replay of return-only path')
        atomic(a.output/'summary.json',summary);print(json.dumps(summary),flush=True);return
    auth=json.loads(a.authorization.read_text());a.authorization_data=auth
    if (auth.get('hardware_execution_authorized') is not True or auth.get('operator_present_and_path_clear') is not True
        or auth.get('plan_sha256')!=plan['plan_sha256'] or not time.time()<auth.get('expires_at_unix',0)<=time.time()+1200):
        raise ValueError('Current concrete return-only authorization required')
    a.output.mkdir(exist_ok=False);a.endpoint='unused-return-only';mission=Mission(a,plan)
    try:
        mission.start()
        while time.monotonic()-mission.began<8.1:mission.tick(mission.home)
        mission.return_home()
    except Exception as exc:mission.stats['error']=repr(exc)
    finally:
        try:mission.close()
        except Exception as exc:mission.stats['close_error']=repr(exc)
    result=dict(mission.stats);result.update(scope='Only separate return; original checkpoint not replayed',
        original_checkpoint_session=plan['original_checkpoint_session'],
        passed=bool(result.get('return_completed') and result.get('all_left_motors_disabled_after') and not result.get('error') and not result.get('close_error')))
    atomic(a.output/'return_only_summary.json',result);print(json.dumps(result),flush=True)
    return 0 if result['passed'] else 1

if __name__=='__main__':raise SystemExit(main())
