"""CPU/SDK-memory replay + synthetic dispatch I/O, explicitly no CAN sockets."""
import argparse,json,sys,time,threading
from pathlib import Path
from types import SimpleNamespace
import numpy as np

def main():
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);p.add_argument('--plan',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    sys.path.insert(0,str(a.root/'pi_left_offline_adapter_20261021_v2'));sys.path.insert(0,str(a.root))
    from deployment_geometry import geometry,Dynamics,unpack_trajectory
    from deployment_bridge import DeploymentBridge,progress_axes
    from deployment_contract import DeploymentContract,canonical_hash,CHECKPOINT
    from execution_core import VectorGuard,KP,BUDGET,DEG
    from mission_executor import Mission,verify_plan
    from policy_step import plan_policy_step
    from deployment_consumer import DeploymentConsumer
    a.output.mkdir(exist_ok=False);plan=json.loads(a.plan.read_text());verify_plan(plan,Path(__file__).parent)
    g=geometry(a.root,plan['source_plan_run']);dynamics=Dynamics(a.root,g);contract=DeploymentContract(**plan['contract'])
    path=unpack_trajectory(plan['forward']);home=np.asarray(plan['home_raw']);knots=np.asarray(plan['staged_targets'])
    pad=np.r_[np.repeat(1.55*DEG,7),.012]
    reviewed=np.vstack((knots,np.asarray(plan.get('initial_return_route',[home]))))
    lower=np.maximum(np.r_[g.model.lower,g.gripper.closed],reviewed.min(axis=0)-pad)
    upper=np.minimum(np.r_[g.model.upper,g.gripper.open],reviewed.max(axis=0)+pad)
    guard=VectorGuard(home,lower,upper,profile=plan.get('actuator_profile','commissioning_2nm'))
    g0=dynamics.gravity(home);ff0=.65*g0;wire0=home+(g0-ff0)/KP
    axes=np.r_[np.max(np.abs(knots[:,:7]-home[:7]),axis=0)>25/65535/2,False]
    bridge=DeploymentBridge(home,wire0,g0,ff0,7.95,trim_axes=axes)
    references=np.vstack((path['positions'],np.repeat(path['positions'][-1][None,:],200,axis=0),path['positions'][-2::-1]))
    if 'initial_return_path' in plan:
        references=np.vstack((references,unpack_trajectory(plan['initial_return_path'])['positions'][-2::-1]))
    previous=home.copy();limited=np.zeros(8,bool);peak_model=np.zeros(8);quantum=25/65535
    for i,desired in enumerate(references):
        age=8.+i*.05;actual=np.rint((desired+12.5)/quantum)*quantum-12.5
        gravity=dynamics.gravity(actual);peak_model=np.maximum(peak_model,np.abs(gravity))
        moving=bool(np.max(np.abs(desired-previous))>1e-12)
        wire,ff=bridge.update(desired,gravity,age,actual,np.repeat(moving,8),limited)
        encoded=guard.encode_vector(wire,actual,np.zeros(8),KP,np.array([2.7,2.7,2.2,2.2,1.5,1.5,1.5,.1]),ff,age)
        direction=np.where(moving,np.sign(desired-previous),0.)
        guard.check_progress(encoded,actual,desired,age,progress_axes(axes,moving,desired,actual),direction)
        limited=np.array([e['limited'] for e in encoded]);previous=desired.copy()
    candidate=knots[-1];actions=np.zeros((10,7));actions[0]=[.1,.1,0.,0.,0.,0.,1.]
    step=plan_policy_step(g,dynamics,candidate,candidate,actions,contract)
    assert step['passed'],step
    altered=actions.copy();altered[1:]=1.
    compared=plan_policy_step(g,dynamics,candidate,candidate,altered,contract)
    assert compared['passed'];np.testing.assert_allclose(step['goal_raw'],compared['goal_raw'],atol=1e-10,rtol=0)
    assert abs(step['goal_raw'][7]-candidate[7])<=.00125+1e-12
    fixture=a.output/'synthetic_dispatch';fixture.mkdir();(fixture/'outbox').mkdir()
    context=dict(session='synthetic_only',generation=4,contract=plan['contract'],initialization_qualified=True,
        expires_at_unix=time.time()+60,plan_sha256=plan['plan_sha256'],source_code_sha256=plan['source_code_sha256'])
    (fixture/'context.json').write_text(json.dumps(context))
    feedback=dict(owner='openarm_left_runtime',interface='can1',session='synthetic_only',generation=4,phase='waiting_policy',
        motor_status_codes=[1]*8,qpos_rad=candidate.tolist(),reference_raw=candidate.tolist(),timestamp_ns=time.time_ns())
    def write_feedback():
        tmp=fixture/'feedback.tmp';tmp.write_text(json.dumps(feedback|{'timestamp_ns':time.time_ns()}));tmp.replace(fixture/'feedback.json')
    write_feedback();consumer=DeploymentConsumer(a.root,plan['source_plan_run'],fixture/'context.json',fixture/'feedback.json',fixture/'outbox')
    np.savez(fixture/'request_1.npz',raw_motor_rad=candidate);np.save(fixture/'actions_1.npy',actions,allow_pickle=False)
    stop=threading.Event()
    def heartbeat():
        while not stop.wait(.02):write_feedback()
    thread=threading.Thread(target=heartbeat);thread.start()
    try:
        write_feedback()
        stamp=time.time_ns();receipt=dict(sequence=1,session='synthetic_only',generation=4,observation_ns=stamp-205_000_000,received_ns=stamp,
            model_metadata={'checkpoint':CHECKPOINT,'num_steps':10})
        received=consumer.consume(fixture,receipt)
        assert received['execution_eligible'],received
        proposal=json.loads(Path(received['proposal_path']).read_text())
        assert proposal['observation_ns']==receipt['observation_ns']
        fake=Mission.__new__(Mission);fake.plan=plan;fake.contract=contract;fake.g=g;fake.state=json.loads((fixture/'feedback.json').read_text())
        fake.session='synthetic_only';fake.last_sequence=-1;fake.generation=4;fake.phase='waiting_policy';fake.desired=candidate.copy();fake.home=home.copy()
        fake.route=[candidate.copy()];fake.bridge=SimpleNamespace(trim_axes=np.zeros(8,bool),trim_deadband_rad=np.repeat(.06*DEG,8))
        fake.stats=dict(checkpoint_steps_dispatched=0,checkpoint_actions_executed=0)
        calls=[]
        def follow(start,goal):
            calls.append(dict(start=start.tolist(),goal=goal.tolist()))
            fake.state=fake.state|{'qpos_rad':goal.tolist(),'timestamp_ns':time.time_ns()}
        fake.follow=follow;fake.settle=lambda *_,**__:None
        admitted,_=fake.accept(proposal);assert admitted and len(calls)==1 and fake.stats['checkpoint_actions_executed']==1
        replay,_=fake.accept(proposal);assert not replay and len(calls)==1
    finally:stop.set();thread.join()
    report=dict(passed=True,hardware_control=False,actions_executed=0,can_socket_opened=False,checkpoint_actions_executed=0,
        source='Synthetic/ideal-tracking reference and simulated dispatcher, not physical feedback or a live policy trial',
        encoded_replay_vectors=len(references),maximum_nominal_request_nm=guard.peak_nominal.tolist(),command_budget_nm=guard.budget.tolist(),
        actuator_profile=guard.profile,feedback_stop_nm=guard.feedback_stop.tolist(),
        peak_model_gravity_nm=peak_model.tolist(),limited_motor_commands=guard.limited,
        prefix_only_semantics_verified=True,original_timestamp_preserved=True,simulated_dispatch_accepts_fresh_and_rejects_replay=True,
        synthetic_policy_step=dict(scale=step['arm_action_scale'],duration_s=step['trajectory']['duration_s'],qualification=step['qualification']),
        synthetic_consumer=received)
    with (a.output/'summary.json').open('x') as f:json.dump(report,f,indent=2)
    print(json.dumps(report),flush=True)
if __name__=='__main__':main()

