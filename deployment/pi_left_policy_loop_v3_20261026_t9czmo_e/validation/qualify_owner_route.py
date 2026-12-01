"""Run the actual owner control tick against explicit ideal feedback fixtures.

No sockets or model inference. This is packet/guard validation, not a timing
benchmark or a claim that the physical mechanism follows the ideal fixture.
"""
import argparse,json,time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np


def qualify(root,runtime,output):
    import sys
    sys.path[:0]=[str(runtime),str(root),str(root/'pi_left_offline_adapter_20261021_v2')]
    from mission_executor import Mission,verify_plan
    from deployment_geometry import reviewed_path,qualify_path
    from gripper_execution import reference_at
    plan=json.loads((runtime/'preparation/plan.json').read_text());verify_plan(plan,runtime)
    output.mkdir(exist_ok=False);began_cpu=time.perf_counter()
    owner=Mission(SimpleNamespace(root=root,output=output,authorization_data={'expires_at_unix':time.time()+1200}),plan)
    calls=[0];clock=[0.];state=[None]
    class Arm:
        def get_arm(self):return self
        def mit_control_one(self,index,param):calls[0]+=1
    class Feedback:
        def latest(self):return dict(state[0])
        def seed(self,*a):pass
        def before_control(self):pass
        def control_sent(self):pass
    class Recorder:
        def submit(self,*a):pass
        def publish_feedback(self,*a):pass
    owner.reader=(Arm(),None);owner.feedback=Feedback();owner.read_snapshot=lambda *a:dict(state[0]);owner.recorder=Recorder()
    owner.pipe=123;owner.began=0.;owner.next_tick=0.;owner.enabled=True;owner.phase='offline_gain_ramp'
    owner.timing.begin_control();owner.returning=False;owner.return_requested=False
    Q=25/65535;profile=plan['gripper_execution'];proofs=[]
    def fixture(reference):
        actual=np.rint((np.asarray(reference)+12.5)/Q)*Q-12.5
        actual[1]+=Q
        alpha=np.clip((reference[7]-profile['closed_rad'])/(profile['open_rad']-profile['closed_rad']),0.,1.)
        grip=reference[7]+(1-alpha)*.0026703288319218643-alpha*.0030518043793392735
        actual[7]=round((grip+12.5)/Q)*Q-12.5
        return dict(timestamp_ns=time.time_ns(),qpos_rad=actual.tolist(),qvel_rad_s=[0.]*8,qtorque_nm=[0.]*8,motor_status_codes=[1]*8)
    def tick(reference,moving=False):
        clock[0]+=.05;owner.next_tick=clock[0]-.050000001;state[0]=fixture(reference)
        owner.tick(np.asarray(reference),moving)
    def hold(goal,duration):
        for _ in range(round(duration/.05)):tick(goal)
    def follow(goal,phase,hold_s=1.5):
        start=owner.desired.copy();goal=np.asarray(goal,float);owner.phase=phase
        path,limits=reviewed_path([start,goal],90.,gripper_execution=profile)
        report=qualify_path(owner.g,owner.dynamics,path,start,limits,gripper_execution=profile,
            gripper_control=plan['gripper_control'],joint2_control=plan['joint2_control'])
        if not report['passed']:raise ValueError('Offline fixture path not qualified '+phase)
        proofs.append(dict(phase=phase,passed=True,duration_s=path['duration_s']))
        owner.gripper_driver.begin(np.asarray(fixture(start)['qpos_rad']),start,goal,path,clock[0])
        if owner.bridge is not None:owner.bridge.begin_motion(goal-start)
        duration=path['duration_s']
        for step in range(1,int(round(duration/.05))+1):
            reference=reference_at(start,goal,min(step*.05,duration),duration)
            owner.gripper_driver.advance(clock[0]+.05,start,goal,owner.desired,np.asarray(fixture(reference)['qpos_rad']))
            tick(reference,np.abs(goal-start)>1e-10)
        owner.gripper_driver.end_follow()
        if owner.bridge is not None:owner.bridge.end_motion()
        if hold_s:hold(goal,hold_s);owner.gripper_driver.finish_settle()
    try:
        with patch('mission_executor.time.monotonic',side_effect=lambda:clock[0]),patch('mission_executor.os.write'):
            hold(owner.home,8.1)
            for goal in owner.knots[1:]:follow(goal,'offline_initialization')
            hold(owner.knots[-1],plan['candidate_hold_s'])
            anchor=owner.knots[-1].copy()
            for i,grip in enumerate((profile['closed_rad'],profile['open_rad'],profile['closed_rad'])):
                goal=anchor.copy();goal[1]+=np.deg2rad(.1 if i!=1 else -.1);goal[3]+=np.deg2rad(.1*(i+1));goal[7]=grip
                owner.policy_motion_deadline=clock[0]+150.;follow(goal,'offline_mixed_endpoint_fixture',5.)
            owner.returning=True
            for goal in list(reversed(owner.knots[:-1]))+[np.asarray(plan['return_home_raw'])]:follow(goal,'offline_return',0.)
            hold(owner.return_target,5.)
    finally:owner.timing.end_control()
    result=dict(passed=True,hardware_control=False,can_opened=False,model_inference=False,fixture_only=True,
        source='Actual Mission.tick with ideal tracking plus accepted static endpoint residuals; not physical or latency evidence',
        encoded_vectors=owner.stats['control_vectors'],packet_encoder_calls=calls[0],qualified_hardware_policy_actions=0,
        original_plan_sha256=plan['plan_sha256'],peak_nominal_request_nm=owner.guard.peak_nominal.tolist(),
        command_budget_nm=owner.guard.budget.tolist(),virtual_s=clock[0],cpu_elapsed_s=time.perf_counter()-began_cpu,paths=proofs)
    assert calls[0]==8*owner.stats['control_vectors']
    (output/'summary.json').write_text(json.dumps(result,indent=2));return result


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);p.add_argument('--runtime',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    with patch('openarm_can.OpenArm',side_effect=AssertionError('No CAN socket permitted')):
        print(json.dumps(qualify(a.root,a.runtime,a.output)),flush=True)
