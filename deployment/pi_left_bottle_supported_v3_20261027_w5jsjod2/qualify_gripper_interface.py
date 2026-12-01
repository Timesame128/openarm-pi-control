"""Replay a recorded checkpoint row through planning, consumer and owner.

Synthetic current observations and ideal motor acknowledgments are explicitly
fixtures. No observation is offered to a live owner; CAN is never opened.
"""
import argparse,copy,hashlib,json,os,tempfile,threading,time
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from deployment_contract import DeploymentContract,CHECKPOINT,canonical_hash,verify_return_bridge
from deployment_consumer import DeploymentConsumer,build_return_bridge
from deployment_geometry import geometry,Dynamics,unpack_trajectory,qualify_path,reviewed_path
from gripper_execution import execution_profile,bind_mapping
from mission_executor import Mission,verify_plan
from policy_step import plan_policy_step
from execution_core import KP,KD,VectorGuard
import test_closed_loop as legacy_tests


def qualify(root,plan_file,actions_file,output):
    plan=json.loads(plan_file.read_text());verify_plan(plan,Path(__file__).parent)
    p=execution_profile(plan);g=geometry(root,plan['source_plan_run']);bind_mapping(p,g.gripper)
    dynamics=Dynamics(root,g);contract=DeploymentContract(**plan['contract'])
    anchor=np.asarray(plan['staged_targets'][-1],float)
    from endpoint_path import mesh_lever_bounds
    radii=mesh_lever_bounds(g);rng=np.random.default_rng(271)
    maximum_displacement_ratio=0.
    for _ in range(128):
        q=anchor.copy();q[:7]+=rng.uniform(-.03,.03,7);q[7]=rng.uniform(p['closed_rad']+.02,p['open_rad']-.02)
        delta=rng.uniform(-.002,.002,8)
        g.set_q(g.calibration.arm_q(q),q[7]);vertices=[g._vertices(i).copy() for i,_ in g.geoms]
        after=q+delta;g.set_q(g.calibration.arm_q(after),after[7])
        measured=max(float(np.linalg.norm(g._vertices(i)-v,axis=1).max()) for (i,_),v in zip(g.geoms,vertices))
        bound=float(np.sum(radii*np.abs(delta)))
        if measured>bound+1e-9:raise ValueError('Independent mesh displacement exceeds joint lever proof')
        maximum_displacement_ratio=max(maximum_displacement_ratio,measured/bound)
    dense_comparisons={}
    for name,item in plan['gripper_scope_qualification']['paths'].items():
        full=unpack_trajectory(item['trajectory']);limits=reviewed_path([item['start_raw'],item['goal_raw']],90.,gripper_execution=p)[1]
        dense=qualify_path(g,dynamics,full,np.asarray(item['start_raw']),limits)
        if not dense['passed']:raise ValueError('Independent original dense path check rejected '+name)
        for field in ('peak_model_torque_nm','peak_static_model_nm'):
            np.testing.assert_allclose(dense['dynamics'][field],item['qualification']['dynamics'][field],rtol=0,atol=1e-11)
        dense_comparisons[name]=dict(original_dense_passed=True,temporal_samples=len(full['positions']),
            spatial_collision_samples=item['qualification']['collision_samples'],full_temporal_dynamics_agree=True)
    actions=np.load(actions_file,allow_pickle=False)
    if actions.shape!=(10,7) or not np.isfinite(actions).all():raise ValueError('Malformed recorded actions')
    began=time.monotonic()
    step=plan_policy_step(g,dynamics,anchor,anchor,actions,contract,anchor_raw=anchor,gripper_execution=p)
    planning_ms=(time.monotonic()-began)*1000
    if not step['passed']:raise ValueError('Recorded checkpoint endpoint plan rejected: '+json.dumps(step))
    expected=p['closed_rad'] if actions[0,6]>1e-6 else p['open_rad'] if actions[0,6]<-1e-6 else anchor[7]
    assert step['goal_raw'][7]==expected
    legacy=plan_policy_step(g,dynamics,anchor,anchor,actions,contract,anchor_raw=anchor)
    assert legacy['passed'] and abs(legacy['goal_raw'][7]-anchor[7])<=.00125+1e-10
    encoded_count=0;maximum_nominal=0.
    # Reference-only ideal feedback is not a mechanics/friction simulation.
    for name,item in plan['gripper_scope_qualification']['paths'].items():
        positions=np.asarray(item['trajectory']['positions'])
        start=positions[0]
        guard=VectorGuard(start,np.r_[g.model.lower,p['closed_rad']],np.r_[g.model.upper,p['open_rad']],
            profile=plan['actuator_profile'],gripper_execution=p)
        for i,desired in enumerate(positions):
            encoded=guard.encode_vector(desired,desired,np.zeros(8),KP,KD,np.zeros(8),i*.05)
            maximum_nominal=max(maximum_nominal,abs(encoded[7]['nominal']))
            encoded_count+=1
    output.mkdir(exist_ok=False)
    with tempfile.TemporaryDirectory(prefix='cpu_consumer_',dir=output) as d:
        directory=Path(d);helper=legacy_tests.ClosedLoopTests();fake=helper.fixture(directory)
        fake.g=g;fake.plan=plan;fake.knots=np.asarray(plan['staged_targets']);fake.home=np.asarray(plan['home_raw'])
        fake.desired=anchor.copy();fake.policy_return_route=[np.asarray(q) for q in plan['staged_targets']]
        fake.route=[q.copy() for q in fake.policy_return_route];fake.tick(anchor)
        fixture_limits=reviewed_path([anchor,anchor],gripper_execution=p)[1]
        fake.path_limits=lambda:fixture_limits
        context=fake.context()|{'initialization_qualified':True}
        context['expires_at_unix']=time.time()+600
        (directory/'context.json').write_text(json.dumps(context))
        feedback_file=directory/'feedback.json'
        def publish():
            temp=directory/'feedback.tmp'
            value=dict(fake.state,timestamp_ns=time.time_ns(),reference_raw=fake.desired.tolist())
            temp.write_text(json.dumps(value));temp.replace(feedback_file)
        publish();consumer=DeploymentConsumer(root,plan['source_plan_run'],directory/'context.json',feedback_file,directory/'outbox')
        np.savez(directory/'request_1.npz',raw_motor_rad=anchor)
        np.save(directory/'actions_1.npy',actions,allow_pickle=False)
        finished=threading.Event()
        def heartbeat():
            while not finished.wait(.02):publish()
        worker=threading.Thread(target=heartbeat);worker.start()
        try:
            publish()
            stamp=time.time_ns()
            receipt=dict(sequence=1,session=fake.session,generation=fake.generation,
                observation_ns=stamp-205_000_000,received_ns=stamp,
                model_metadata={'checkpoint':CHECKPOINT,'num_steps':10})
            # The real owner watches the published file immediately; it does
            # not wait for the consumer's separate post-publication exit plan.
            # These two objects have separate MuJoCo models/data, as in the
            # production processes. Never refresh the proposal timestamps.
            consumed=[];failures=[]
            def consume_async():
                try:consumed.append(consumer.consume(directory,receipt))
                except Exception as exc:failures.append(repr(exc))
            planning=threading.Thread(target=consume_async);planning.start()
            proposal_file=directory/'outbox/proposal_1.json';deadline=time.monotonic()+5.
            while not proposal_file.exists() and planning.is_alive() and time.monotonic()<deadline:time.sleep(.001)
            if not proposal_file.exists():
                planning.join()
                raise ValueError('No synthetic proposal: '+json.dumps(consumed or failures))
            proposal=json.loads(proposal_file.read_text())
            assert proposal['observation_ns']==receipt['observation_ns']
            fake.tick(anchor)
            accepted,admission=fake.accept(proposal)
            planning.join()
            if failures:raise ValueError('Synthetic consumer failed: '+str(failures))
            result=consumed[0]
        finally:finished.set();worker.join()
        if not result['execution_eligible']:raise ValueError('Synthetic consumer rejected: '+json.dumps(result))
        if not accepted:raise ValueError('Synthetic owner rejected: '+json.dumps(admission))
        assert fake.stats['gripper_transactions'][-1]['original_observation_ns']==receipt['observation_ns']
        if not result.get('return_bridge',{}).get('passed'):raise ValueError('Synthetic direct exit was not qualified')
        exit_record=json.loads(Path(result['return_bridge']['path']).read_text())
        verify_return_bridge(exit_record,plan,fake.session,proposal['proposal_sha256'],fake.desired,np.asarray(context['return_predecessor_raw']))
    summary=dict(passed=True,hardware_control=False,can_opened=False,model_inference=False,
        fixture_only=True,actual_hardware_actions_qualified=0,three_action_hardware_status='0/3 unchanged',
        recorded_actions_file=str(actions_file),recorded_actions_sha256=hashlib.sha256(actions_file.read_bytes()).hexdigest(),
        recorded_gripper_action=float(actions[0,6]),intent=step['gripper_intent'],start_reference_rad=float(anchor[7]),
        corrected_goal_rad=step['goal_raw'][7],legacy_micro_goal_rad=legacy['goal_raw'][7],
        path_duration_s=step['trajectory']['duration_s'],planning_ms=planning_ms,
        continuous_and_load_qualification=step['qualification']['passed'],
        consumer_planning_ms=result['planning_ms'],original_consumer_timestamp_preserved=True,
        original_consumer_and_owner_timestamp_preserved=True,owner_synthetic_source_age_s=admission['timing']['observation_age_s'],
        consumer_synthetic_source_age_s=result['observation_age_s'],synthetic_owner_accepted=True,
        synthetic_return_bridge_qualified=True,sdk_encoded_vectors=encoded_count,
        maximum_ideal_reference_gripper_nominal_nm=maximum_nominal,
        ideal_reference_does_not_validate_tracking_or_transient_torque=True)
    summary.update(mesh_lever_bounds_m=radii.tolist(),independent_mesh_displacement_checks=128,
        maximum_measured_displacement_to_bound_ratio=maximum_displacement_ratio,dense_reference_comparisons=dense_comparisons,
        qualification_collision_samples=step['qualification']['collision_samples'],
        qualification_temporal_samples=step['qualification']['temporal_samples_preserved'])
    (output/'summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False))
    return summary


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--root',required=True,type=Path)
    p.add_argument('--plan',required=True,type=Path);p.add_argument('--actions',required=True,type=Path)
    p.add_argument('--output',required=True,type=Path);a=p.parse_args()
    print(json.dumps(qualify(a.root,a.plan,a.actions,a.output)),flush=True)
