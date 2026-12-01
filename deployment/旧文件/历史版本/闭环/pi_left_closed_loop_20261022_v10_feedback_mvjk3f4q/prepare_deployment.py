"""Rebase the saved 35-degree route to the existing disabled snapshot, on CPU."""
import argparse,json,hashlib,sys
from dataclasses import asdict
from pathlib import Path
import numpy as np

def preserve_current_gripper(knots,original_home,home,closed,opened):
    """Hold an interior measured opening, preserving all seven arm targets."""
    home=np.asarray(home,float);knots=np.array(knots,float,copy=True);original_home=np.array(original_home,float,copy=True)
    if home.shape!=(8,) or not np.isfinite(home).all() or not closed+.01<=home[7]<=opened-.01:
        raise ValueError('Policy preparation needs 0.01 rad inside the measured gripper interval')
    knots[:,7]=home[7];original_home[7]=home[7]
    return knots,original_home

def resume_route(source_knots,home,original_home):
    """Locate the stopped pose on a continuous reviewed segment, not just knots."""
    source_knots=np.asarray(source_knots,float);home=np.asarray(home,float)
    choices=[]
    for index,(start,end) in enumerate(zip(source_knots[:-1],source_knots[1:])):
        delta=end[:7]-start[:7];denom=float(delta@delta)
        fraction=float(np.clip((home[:7]-start[:7])@delta/denom,0,1)) if denom>1e-20 else 0.
        point=start+fraction*(end-start)
        distance=float(np.max(np.abs(point[:7]-home[:7])))
        choices.append((distance,index,fraction,point))
    distance,index,fraction,point=min(choices,key=lambda item:item[0])
    if distance>np.deg2rad(.75) or abs(home[7]-point[7])>.003:
        raise ValueError('Current posture is outside the reviewed route corridor')
    completed=index+(1 if fraction>=1-1e-10 else 0)
    initial_return=np.vstack((original_home,source_knots[1:completed+1],home))
    remaining=source_knots[completed+1:]
    # A stopped pose can sit just before an old knot. Re-stage the remaining
    # monotone corridor instead of introducing a tiny redundant first stop.
    # Each new reference segment remains at most three degrees per arm axis;
    # the complete new path is independently requalified below.
    if len(remaining)>1 and np.max(np.abs(remaining[0,:7]-home[:7]))<1.5*np.pi/180:
        count=max(1,int(np.ceil(np.max(np.abs(source_knots[-1,:7]-home[:7]))/(3*np.pi/180))))
        remaining=np.linspace(home,source_knots[-1],count+1)[1:]
    return np.vstack((home,remaining)),initial_return,completed,fraction,distance

def recovery_route(prior,home,reference):
    """Explicit short recovery to a prior reviewed knot; never widen corridor."""
    old=np.asarray(prior['staged_targets'],float);home=np.asarray(home,float);reference=np.asarray(reference,float)
    if home.shape!=(8,) or reference.shape!=(8,) or not np.isfinite(home).all() or not np.isfinite(reference).all():
        raise ValueError('Malformed recovery pose')
    index=int(np.argmin(np.max(np.abs(old-reference),axis=1)))
    if np.max(np.abs(old[index]-reference))>25/65535:raise ValueError('Stopped reference is not a prior reviewed knot')
    error=float(np.max(np.abs(home[:7]-old[index,:7])))
    if error>np.deg2rad(3.) or abs(home[7]-old[index,7])>.003:raise ValueError('Recovery exceeds the reviewed short-segment range')
    route=np.vstack((np.asarray(prior['initial_return_route'],float),home))
    return np.vstack((home,old[index:])),route,index,error

def independent_entry_route(prior,home,original_home):
    """New separately reviewed route after a large supported post-disable fall.

    This does not alter the ordinary corridor or the old <=3 degree recovery.
    Every entry segment and the separate direct return prefix are requalified.
    """
    home=np.asarray(home,float);original_home=np.asarray(original_home,float)
    goal=np.asarray(prior['staged_targets'][-1],float)
    if any(q.shape!=(8,) or not np.isfinite(q).all() for q in (home,original_home,goal)):
        raise ValueError('Malformed independent entry')
    delta=float(np.max(np.abs(goal[:7]-home[:7])))
    if delta>np.deg2rad(15.) or abs(home[7]-goal[7])>.003:
        raise ValueError('Independent entry exceeds its separate review scope')
    count=max(1,int(np.ceil(delta/np.deg2rad(3.))))
    return np.linspace(home,goal,count+1),np.vstack((original_home,home)),delta

def main():
    p=argparse.ArgumentParser();p.add_argument('--root',required=True,type=Path);p.add_argument('--plan-run',required=True,type=Path)
    p.add_argument('--snapshot',required=True,type=Path);p.add_argument('--output',required=True,type=Path)
    p.add_argument('--return-reference',type=Path)
    p.add_argument('--maximum-policy-steps',type=int,choices=[1,2,3],default=1)
    p.add_argument('--keep-current-gripper',action='store_true',help='Preserve an interior measured opening throughout initialization/return')
    p.add_argument('--continuation-reference',type=Path);p.add_argument('--stopped-feedback',type=Path)
    p.add_argument('--independent-entry-reference',type=Path);p.add_argument('--entry-stopped-feedback',type=Path)
    p.add_argument('--actuator-profile',choices=['commissioning_2nm','supervised_j4_3nm_v1','supervised_j4_3p5nm_v1'],default='commissioning_2nm');a=p.parse_args()
    sys.path.insert(0,str(a.root/'pi_left_offline_adapter_20261021_v2'))
    from deployment_contract import DeploymentContract,canonical_hash
    from deployment_geometry import geometry,Dynamics,reviewed_path,qualify_path,trajectory_record
    a.output.mkdir(exist_ok=False)
    selected=json.loads((a.plan_run/'selected_initialization.json').read_text());snapshot=json.loads(a.snapshot.read_text())
    if snapshot['motor_status_codes']!=[0]*8:raise ValueError('Plan from a disabled snapshot only')
    knots=np.asarray(selected['staged_raw_motor_targets'],float);home=np.asarray(snapshot['qpos_rad'],float)
    if home.shape!=(8,) or not np.isfinite(home).all():raise ValueError('Malformed current snapshot')
    original_home=np.asarray(json.loads(a.return_reference.read_text())['home_raw'] if a.return_reference else knots[0],float)
    g=geometry(a.root,a.plan_run)
    if a.keep_current_gripper:knots,original_home=preserve_current_gripper(knots,original_home,home,g.gripper.closed,g.gripper.open)
    recovery=None
    if bool(a.independent_entry_reference)!=bool(a.entry_stopped_feedback):raise ValueError('Independent entry needs prior plan and stopped feedback')
    if a.independent_entry_reference and (a.continuation_reference or a.stopped_feedback):raise ValueError('Choose one explicit entry mode')
    if bool(a.continuation_reference)!=bool(a.stopped_feedback):raise ValueError('Recovery needs prior plan and stopped feedback')
    if a.independent_entry_reference:
        from mission_executor import verify_plan
        prior=json.loads(a.independent_entry_reference.read_text());verify_plan(prior,a.independent_entry_reference.parent.parent)
        feedback=json.loads(a.entry_stopped_feedback.read_text());stopped=json.loads(a.entry_stopped_feedback.with_name('summary.json').read_text())
        if (stopped.get('plan_sha256')!=prior['plan_sha256'] or not stopped.get('all_left_motors_disabled_after')
            or feedback.get('session')!=stopped.get('session') or feedback.get('phase')!='disabled'
            or feedback.get('motor_status_codes')!=[0]*8 or feedback.get('owner')!='openarm_left_runtime'):
            raise ValueError('Independent entry needs matching disabled mission evidence')
        if (prior['source_plan_run']!=str(a.plan_run)
            or not np.allclose(prior['return_home_raw'],original_home,atol=1e-12,rtol=0)
            or not np.allclose(prior['staged_targets'][-1],knots[-1],atol=1e-12,rtol=0)):
            raise ValueError('Independent entry must preserve scene, goal and original return')
        knots,initial_return,error=independent_entry_route(prior,home,original_home)
        closest=0;fraction=None;corridor_distance=None
        recovery=dict(mode='separately_reviewed_supported_entry',prior_plan_sha256=prior['plan_sha256'],prior_session=stopped['session'],
            maximum_entry_delta_rad=error,maximum_segment_delta_rad=float(np.max(np.abs(np.diff(knots[:,:7],axis=0)))),
            prior_actuator_profile=prior['actuator_profile'],requires_new_concrete_human_review=True,requires_support_clearance_confirmation=True)
    elif a.continuation_reference:
        from mission_executor import verify_plan
        prior=json.loads(a.continuation_reference.read_text());verify_plan(prior,a.continuation_reference.parent.parent)
        feedback=json.loads(a.stopped_feedback.read_text());stopped=json.loads(a.stopped_feedback.with_name('summary.json').read_text())
        if (stopped.get('plan_sha256')!=prior['plan_sha256'] or not stopped.get('all_left_motors_disabled_after')
            or feedback.get('session')!=stopped.get('session') or feedback.get('phase')!='disabled'
            or feedback.get('motor_status_codes')!=[0]*8 or feedback.get('owner')!='openarm_left_runtime'):
            raise ValueError('Recovery needs a matching stopped, disabled mission')
        if (prior['source_plan_run']!=str(a.plan_run) or prior['actuator_profile']!=a.actuator_profile
            or not np.allclose(prior['return_home_raw'],original_home,atol=1e-12,rtol=0)
            or not np.allclose(prior['staged_targets'][-1],knots[-1],atol=1e-12,rtol=0)):
            raise ValueError('Recovery must preserve the reviewed scene, profile, goal and return target')
        knots,initial_return,index,error=recovery_route(prior,home,feedback['reference_raw'])
        closest=prior['resumed_from_source_stage']+index;fraction=None;corridor_distance=None
        recovery=dict(prior_plan_sha256=prior['plan_sha256'],prior_session=stopped['session'],prior_knot=index,
            maximum_recovery_delta_rad=error,requires_independent_full_path_qualification=True)
    else:knots,initial_return,closest,fraction,corridor_distance=resume_route(knots,home,original_home)
    dynamics=Dynamics(a.root,g)
    path,limits=reviewed_path(knots);qualified=qualify_path(g,dynamics,path,home,limits)
    if not qualified['passed']:raise ValueError('Actual-start route qualification failed: '+json.dumps(qualified))
    return_prefix,return_limits=reviewed_path(initial_return)
    return_qualified=qualify_path(g,dynamics,return_prefix,original_home,return_limits)
    if not return_qualified['passed']:raise ValueError('Changed return prefix failed qualification')
    contract=DeploymentContract();contract.validate()
    hashes={name:hashlib.sha256((a.plan_run/name).read_bytes()).hexdigest() for name in ('selected_initialization.json','combined_scene.xml','geometry/geometry.urdf')}
    source={f.name:hashlib.sha256(f.read_bytes()).hexdigest() for f in sorted(Path(__file__).parent.glob('*.py'))}
    from execution_core import actuator_profile
    budget,feedback_stop=actuator_profile(a.actuator_profile)
    plan=dict(schema='left_bounded_deployment_v1',source_plan_run=str(a.plan_run),source_sha256=hashes,source_code_sha256=source,
        actuator_profile=a.actuator_profile,command_budget_nm=budget.tolist(),feedback_stop_nm=feedback_stop.tolist(),
        home_raw=home.tolist(),return_home_raw=original_home.tolist(),initial_return_route=initial_return.tolist(),
        resumed_from_source_stage=closest,resumed_source_segment_fraction=fraction,source_corridor_distance_rad=corridor_distance,
        recovery=recovery,keep_current_gripper=a.keep_current_gripper,
        staged_targets=knots.tolist(),candidate_q_deg=np.rad2deg(knots[-1,:7]).tolist(),
        forward=trajectory_record(path),qualification=qualified,contract=asdict(contract),
        initial_return_path=trajectory_record(return_prefix),initial_return_qualification=return_qualified,
        speed_deg_s=.25,acceleration_deg_s2=.25,gripper_speed_rad_s=.002,stage_settle_timeout_s=30.,
        stage_minimum_stable_s=1.5,candidate_hold_s=10.,policy_window_s=60. if a.maximum_policy_steps==1 else 120.,
        maximum_policy_steps=a.maximum_policy_steps,session_maximum_s=900.,
        right_arm_read=False,right_arm_commanded=False,hardware_control=False,actions_executed=0,
        physical_validation_complete=False,requires_current_operator_observation=True)
    plan['plan_sha256']=canonical_hash(plan)
    with (a.output/'deployment_plan.json').open('x') as f:json.dump(plan,f,indent=2,allow_nan=False)
    summary={k:plan[k] for k in ('plan_sha256','candidate_q_deg','contract','speed_deg_s','candidate_hold_s','policy_window_s','maximum_policy_steps','session_maximum_s','actuator_profile','command_budget_nm','feedback_stop_nm')}
    summary.update(passed=True,resumed_from_source_stage=closest,recovery=recovery,forward_duration_s=path['duration_s'],nominal_return_duration_s=path['duration_s']+return_prefix['duration_s'],minimum_clearances=qualified['continuous']['continuous_lower_bounds_m'],peak_model_torque_nm=qualified['dynamics']['peak_model_torque_nm'],return_prefix_qualification=return_qualified['passed'],physical_validation_complete=False,hardware_control=False,actions_executed=0)
    (a.output/'prepare_summary.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary),flush=True)
if __name__=='__main__':main()

