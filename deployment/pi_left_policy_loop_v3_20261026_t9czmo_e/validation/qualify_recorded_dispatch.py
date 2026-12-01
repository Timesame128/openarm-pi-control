"""Saved real checkpoint rows through the new consumer/owner, no inference/CAN."""
import argparse,collections,hashlib,json,sys,tempfile,threading,time
from pathlib import Path
from unittest.mock import patch
import numpy as np


def qualify(root,runtime,output):
    sys.path[:0]=[str(runtime),str(root),str(root/'pi_left_offline_adapter_20261021_v2')]
    from mission_executor import verify_plan
    from test_closed_loop import ClosedLoopTests
    from deployment_consumer import DeploymentConsumer
    from deployment_geometry import geometry,reviewed_path
    from deployment_contract import CHECKPOINT
    plan=json.loads((runtime/'preparation/plan.json').read_text());verify_plan(plan,runtime);output.mkdir(exist_ok=False)
    actions_file=root/'pi_left_reply_feedback_mvjk95k9/runs/mission_20261022T132604Z_026dd3/observations/actions_21.npy'
    digest=hashlib.sha256(actions_file.read_bytes()).hexdigest()
    if digest!='5ba84a50ace8d2b44f97ae3481392b9055a258b95b4271dd0711b3a498235a31':raise ValueError('Saved checkpoint evidence changed')
    actions=np.load(actions_file,allow_pickle=False);g=geometry(root,plan['source_plan_run']);admissions=[]
    with tempfile.TemporaryDirectory(prefix='dispatch_fixture_',dir=output) as tmp:
        directory=Path(tmp);fake=ClosedLoopTests().fixture(directory);fake.plan=plan;fake.g=g
        fake.gripper_profile=plan['gripper_execution'];fake.knots=np.asarray(plan['staged_targets']);fake.home=np.asarray(plan['home_raw'])
        fake.endpoint_tube=plan.get('endpoint_tube')
        fake.return_target=np.asarray(plan['return_home_raw']);fake.desired=fake.knots[-1].copy()
        fake.policy_return_route=[np.asarray(x) for x in plan['initial_return_route']]+[x.copy() for x in fake.knots[1:]]
        fake.route=[x.copy() for x in fake.policy_return_route];fake.tick(fake.desired)
        fake.path_limits=lambda:reviewed_path([fake.desired,fake.desired],gripper_execution=plan['gripper_execution'])[1]
        context_path=directory/'context.json';feedback=directory/'feedback.json'
        def publish():
            value=dict(fake.state,timestamp_ns=time.time_ns(),reference_raw=fake.desired.tolist(),qvel_rad_s=[0.]*8)
            temp=directory/'feedback.tmp';temp.write_text(json.dumps(value));temp.replace(feedback)
        context_path.write_text(json.dumps(fake.context()));publish()
        consumer=DeploymentConsumer(root,plan['source_plan_run'],context_path,feedback,directory/'outbox')
        stop=threading.Event()
        def heartbeat():
            while not stop.wait(.02):publish()
        thread=threading.Thread(target=heartbeat);thread.start()
        try:
            for sequence in range(1,4):
                context_path.write_text(json.dumps(fake.context()));publish()
                np.savez(directory/f'request_{sequence}.npz',raw_motor_rad=fake.desired);np.save(directory/f'actions_{sequence}.npy',actions,allow_pickle=False)
                stamp=time.time_ns();receipt=dict(sequence=sequence,session=fake.session,generation=fake.generation,
                    observation_ns=stamp-205_000_000,received_ns=stamp,model_metadata={'checkpoint':CHECKPOINT,'num_steps':10})
                results=[];errors=[]
                def consume():
                    try:results.append(consumer.consume(directory,receipt))
                    except Exception as e:errors.append(repr(e))
                worker=threading.Thread(target=consume);worker.start();file=directory/'outbox'/f'proposal_{sequence}.json';deadline=time.monotonic()+10.
                while not file.exists() and worker.is_alive() and time.monotonic()<deadline:time.sleep(.001)
                if not file.exists():worker.join();raise ValueError('No proposal '+str(results or errors))
                proposal=json.loads(file.read_text());fake.tick(fake.desired);fake.state['qvel_rad_s']=[0.]*8
                accepted,admission=fake.accept(proposal);worker.join(timeout=10.)
                if worker.is_alive() or errors or not accepted or not results[0].get('return_bridge',{}).get('passed'):
                    raise ValueError('Recorded dispatch rejected '+str((admission,results,errors)))
                assert proposal['observation_ns']==receipt['observation_ns']
                admissions.append(admission)
                if sequence<3:fake.ready_next_cycle()
            fake.return_home();assert fake.stats['return_completed']
        finally:stop.set();thread.join(timeout=2.)
    result=dict(passed=True,hardware_control=False,can_opened=False,model_inference=False,fixture_only=True,
        saved_checkpoint_actions_sha256=digest,synthetic_dispatches=3,original_observation_timestamps_preserved=True,
        admissions=admissions,qualified_hardware_policy_actions=0)
    (output/'summary.json').write_text(json.dumps(result,indent=2));return result


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);p.add_argument('--runtime',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    with patch('openarm_can.OpenArm',side_effect=AssertionError('No CAN socket permitted')):
        print(json.dumps(qualify(a.root,a.runtime,a.output)),flush=True)
