"""Saved checkpoint -> consumer -> real owner admission; no CAN or inference.

Owner motion acknowledgements are explicit ideal fixtures. A separate check
runs the actual owner _tick and proves a gripper hold cannot hide a J2 stall.
"""
import argparse,collections,copy,hashlib,json,os,sys,tempfile,threading,time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock,patch
import numpy as np


def qualify(root,runtime,output):
    sys.path[:0]=[str(runtime),str(root),str(root/'pi_left_offline_adapter_20261021_v2')]
    from mission_executor import Mission,verify_plan
    from gripper_control import IntegratedGripper
    from qualified_hold import QualifiedHold
    from execution_core import VectorGuard
    from deployment_contract import DeploymentContract,CHECKPOINT,verify_return_bridge
    from deployment_geometry import geometry,reviewed_path
    from deployment_consumer import DeploymentConsumer
    from test_closed_loop import ClosedLoopTests
    plan=json.loads((runtime/'integration_release/integrated_candidate_plan.json').read_text());verify_plan(plan,runtime)
    output.mkdir(exist_ok=False)
    # Exercise the actual eight-motor owner tick, not only the standalone guard.
    q=np.zeros(8);q[7]=.775;target=q.copy();target[1]=.011;target[7]=plan['gripper_execution']['open_rad']
    state=dict(timestamp_ns=time.time_ns(),qpos_rad=q.tolist(),qvel_rad_s=[0.]*8,qtorque_nm=[0.]*8,motor_status_codes=[1]*8)
    owner=Mission.__new__(Mission);owner.plan=plan;owner.gripper_profile=plan['gripper_execution'];owner.gripper_driver=IntegratedGripper(plan)
    owner.gripper_driver.ready=True;owner.gripper_driver.gain.previous_age=9.95;owner.gripper_driver.gain.previous_kp=30.
    owner.gripper_driver.arrival=QualifiedHold(.025,float(target[7]))
    owner.a=SimpleNamespace(authorization_data={'expires_at_unix':time.time()+600},output=output)
    owner.returning=False;owner.phase='policy_motion';owner.policy_motion_deadline=1000.;owner.began=90.;owner.next_tick=99.95
    owner.timing=Mock();owner.stats={'control_vectors':10};owner.feedback=Mock();owner.feedback.latest.return_value=state
    owner.contract=DeploymentContract();owner.pipe=123;owner.reader=(Mock(),Mock());owner.desired=target.copy();owner.desired[1]-=.0001
    owner.g=SimpleNamespace(calibration=SimpleNamespace(arm_q=lambda v:np.asarray(v)[:7]),collision=lambda *a:{'passed':True})
    owner.path_limits=lambda:None;owner.dynamics=SimpleNamespace(gravity=lambda q:np.zeros(8));owner.last_limited=np.zeros(8,bool)
    axes=np.zeros(8,bool);axes[1]=True;owner.bridge=SimpleNamespace(trim_axes=axes,trim=np.zeros(8),update=lambda *a:(target.copy(),np.zeros(8)))
    owner.samples=collections.deque((9.+i*.05,q.copy()) for i in range(20))
    owner.guard=VectorGuard(q,np.r_[np.repeat(-1.,7),.024986648355840302],np.r_[np.repeat(1.,7),.7814526588845663],gripper_execution=plan['gripper_execution'])
    owner.guard.progress_direction[1]=1;owner.guard.progress_age[1]=7.;owner.guard.progress_q[1]=q[1]
    stopped=False;motion=np.zeros(8,bool);motion[1]=True
    with patch('mission_executor.time.monotonic',return_value=100.),patch('mission_executor.os.write'):
        try:owner._tick(target,motion)
        except ValueError as e:
            if 'High effort without directed progress on motor 2' not in str(e):raise
            stopped=True
    assert stopped and owner.gripper_driver.last['qualified_endpoint_hold']
    owner.reader[0].get_arm().mit_control_one.assert_not_called()
    # Read exactly the previously saved real checkpoint output.
    actions_file=root/'pi_left_reply_feedback_mvjk95k9/runs/mission_20261022T132604Z_026dd3/observations/actions_21.npy'
    digest=hashlib.sha256(actions_file.read_bytes()).hexdigest()
    assert digest=='5ba84a50ace8d2b44f97ae3481392b9055a258b95b4271dd0711b3a498235a31'
    actions=np.load(actions_file,allow_pickle=False);assert actions.shape==(10,7)
    anchor=np.asarray(plan['staged_targets'][-1]);g=geometry(root,plan['source_plan_run'])
    with tempfile.TemporaryDirectory(prefix='cpu_owner_',dir=output) as tmp:
        directory=Path(tmp);fake=ClosedLoopTests().fixture(directory);fake.plan=plan;fake.g=g;fake.gripper_profile=plan['gripper_execution']
        fake.knots=np.asarray(plan['staged_targets']);fake.home=np.asarray(plan['home_raw']);fake.desired=anchor.copy()
        fake.policy_return_route=[np.asarray(q) for q in plan['staged_targets']];fake.route=[q.copy() for q in fake.policy_return_route];fake.tick(anchor)
        fake.path_limits=lambda:reviewed_path([anchor,anchor],gripper_execution=plan['gripper_execution'])[1]
        context=fake.context()|{'initialization_qualified':True,'expires_at_unix':time.time()+600}
        (directory/'context.json').write_text(json.dumps(context));feedback=directory/'feedback.json'
        def publish():
            value=dict(fake.state,timestamp_ns=time.time_ns(),reference_raw=fake.desired.tolist())
            temp=directory/'feedback.tmp';temp.write_text(json.dumps(value));temp.replace(feedback)
        publish();consumer=DeploymentConsumer(root,plan['source_plan_run'],directory/'context.json',feedback,directory/'outbox')
        np.savez(directory/'request_1.npz',raw_motor_rad=anchor);np.save(directory/'actions_1.npy',actions,allow_pickle=False)
        finished=threading.Event()
        def heartbeat():
            while not finished.wait(.02):publish()
        heart=threading.Thread(target=heartbeat);heart.start();consumed=[];failures=[]
        publish()
        stamp=time.time_ns();receipt=dict(sequence=1,session=fake.session,generation=fake.generation,observation_ns=stamp-205_000_000,received_ns=stamp,model_metadata={'checkpoint':CHECKPOINT,'num_steps':10})
        def consume():
            try:consumed.append(consumer.consume(directory,receipt))
            except Exception as e:failures.append(repr(e))
        worker=threading.Thread(target=consume);worker.start();began=time.monotonic()
        try:
            proposal_file=directory/'outbox/proposal_1.json';deadline=time.monotonic()+10
            while not proposal_file.exists() and worker.is_alive() and time.monotonic()<deadline:time.sleep(.001)
            if not proposal_file.exists():raise ValueError('No proposal '+str(consumed or failures))
            proposal=json.loads(proposal_file.read_text());fake.tick(anchor);accepted,admission=fake.accept(proposal)
            worker.join(timeout=10)
            if worker.is_alive() or failures:raise ValueError('Consumer failed '+str(failures))
            result=consumed[0]
            assert accepted and result['execution_eligible'] and result['return_bridge']['passed']
            assert proposal['observation_ns']==receipt['observation_ns']
            assert proposal['step']['qualification']['governed_reference']['passed']
            returned=json.loads(Path(result['return_bridge']['path']).read_text())
            verify_return_bridge(returned,plan,fake.session,proposal['proposal_sha256'],fake.desired,np.asarray(context['return_predecessor_raw']))
            (output/'accepted_proposal_fixture.json').write_text(json.dumps(proposal,indent=2))
        finally:
            finished.set();heart.join(timeout=2);worker.join(timeout=10)
    result=dict(passed=True,can_opened=False,hardware_control=False,model_inference=False,fixture_only=True,
        actual_owner_tick_keeps_j2_stop_while_gripper_holds=True,arm_fault_stopped_before_any_packet=True,
        checkpoint_actions_sha256=digest,recorded_gripper_action=float(actions[0,6]),original_observation_preserved=True,
        admission=admission,consumer_to_owner_accepted=True,return_bridge_qualified=True,
        elapsed_s=time.monotonic()-began,qualified_hardware_policy_actions=0)
    (output/'summary.json').write_text(json.dumps(result,indent=2));return result


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);p.add_argument('--runtime',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    with patch('openarm_can.OpenArm',side_effect=AssertionError('CAN must remain unopened')):
        print(json.dumps(qualify(a.root,a.runtime,a.output)),flush=True)
