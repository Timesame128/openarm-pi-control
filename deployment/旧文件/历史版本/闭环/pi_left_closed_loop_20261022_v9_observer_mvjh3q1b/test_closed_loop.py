"""Rolling dispatch lifecycle and cumulative bounds; no CAN sockets or model."""
import copy,json,tempfile,time,unittest
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from closed_loop_contract import policy_count,envelope_ok,observer_owner_mode,mission_passed
from deployment_contract import DeploymentContract,CHECKPOINT,canonical_hash
from deployment_geometry import reviewed_path,trajectory_record
from mission_executor import Mission,SoftReturn

class ClosedLoopTests(unittest.TestCase):
    def test_interior_gripper_preparation_preserves_arm_targets_and_strict_margin(self):
        from prepare_deployment import preserve_current_gripper
        knots=np.zeros((3,8));knots[:,3]=[.1,.3,.6];knots[:,7]=.7814526588845663
        original=np.arange(8,dtype=float)*.01;home=np.zeros(8);home[7]=.75
        result,returned=preserve_current_gripper(knots,original,home,.0249866484,.7814526588845663)
        np.testing.assert_array_equal(result[:,:7],knots[:,:7]);np.testing.assert_array_equal(returned[:7],original[:7])
        np.testing.assert_array_equal(result[:,7],np.repeat(.75,3));self.assertEqual(returned[7],.75)
        self.assertEqual(knots[0,7],.7814526588845663)
        for edge in (.0207904173,.0249866484,.7814526589,.7818341344):
            home[7]=edge
            with self.assertRaises(ValueError):preserve_current_gripper(knots,original,home,.0249866484,.7814526588845663)

    def test_cumulative_bound_is_fixed_instead_of_three_relative_half_degrees(self):
        plan={'staged_targets':[np.zeros(8).tolist()]};c=DeploymentContract()
        for degrees,allowed in ((.49,True),(.5,True),(.5001,False),(1.5,False)):
            goal=np.zeros(8);goal[3]=np.deg2rad(degrees)
            self.assertEqual(envelope_ok(plan,goal,c),allowed)
        goal=np.zeros(8);goal[7]=.001251;self.assertFalse(envelope_ok(plan,goal,c))
    def test_count_and_pass_require_all_three_measured_actions_and_return(self):
        plan={'maximum_policy_steps':3}
        for invalid in (-1,4,True,2.5):
            with self.assertRaises(ValueError):policy_count({'maximum_policy_steps':invalid})
        stats=dict(initialization_qualified=True,checkpoint_steps_dispatched=3,checkpoint_actions_executed=3,
            return_completed=True,all_left_motors_disabled_after=True,error=None)
        self.assertTrue(mission_passed(stats,plan))
        for key,value in (('checkpoint_actions_executed',2),('checkpoint_steps_dispatched',2),('return_completed',False),('all_left_motors_disabled_after',False),('error','fault')):
            self.assertFalse(mission_passed(stats|{key:value},plan))
    def test_observer_survives_motion_but_never_requests_policy_during_it(self):
        self.assertEqual(observer_owner_mode('policy_motion',True),'pause')
        self.assertEqual(observer_owner_mode('policy_motion',False),'exit')
        for phase in ('returning_home','home_hold','disabled'):
            self.assertEqual(observer_owner_mode(phase,True),'exit')
        self.assertEqual(observer_owner_mode('waiting_policy',True),'observe')

    def fixture(self,directory):
        fake=Mission.__new__(Mission);fake.a=SimpleNamespace(output=Path(directory),authorization_data={'expires_at_unix':time.time()+600})
        (fake.a.output/'outbox').mkdir()
        anchor=np.zeros(8);anchor[3]=np.deg2rad(35);anchor[7]=.78
        predecessor=anchor.copy();predecessor[3]-=np.deg2rad(2.7)
        home=anchor.copy();home[3]=0
        fake.plan=dict(plan_sha256='fixture',source_code_sha256={},maximum_policy_steps=3,
            staged_targets=[home.tolist(),predecessor.tolist(),anchor.tolist()],contract={})
        fake.session='cpu';fake.contract=DeploymentContract();fake.knots=np.asarray(fake.plan['staged_targets'])
        fake.home=home;fake.return_target=home;fake.route=[home.copy(),predecessor.copy(),anchor.copy()]
        fake.policy_return_route=[q.copy() for q in fake.route];fake.desired=anchor.copy();fake.generation=1;fake.last_sequence=-1
        fake.stats=dict(initialization_qualified=True,checkpoint_steps_dispatched=0,checkpoint_actions_executed=0)
        fake.bridge=SimpleNamespace(trim_axes=np.zeros(8,bool),trim_deadband_rad=np.repeat(np.deg2rad(.06),8));fake.phase='waiting_policy'
        fake.path_limits=lambda:None
        fake.g=SimpleNamespace(calibration=SimpleNamespace(arm_q=lambda q:np.asarray(q)[:7]),collision=lambda *args:{'passed':True})
        def tick(goal):
            fake.state=dict(timestamp_ns=time.time_ns(),session=fake.session,generation=fake.generation,phase=fake.phase,
                motor_status_codes=[1]*8,qpos_rad=np.asarray(goal).tolist(),reference_raw=np.asarray(goal).tolist())
        fake.tick=tick;fake.tick(anchor)
        fake.calls=[]
        def follow(start,goal):
            fake.calls.append(np.asarray(goal).copy());fake.desired=np.asarray(goal).copy();fake.tick(goal)
        fake.follow=follow;fake.settle=lambda *args,**kwargs:fake.tick(fake.desired)
        return fake
    def proposal(self,fake,sequence):
        start=fake.desired.copy();goal=start.copy();goal[3]-=np.deg2rad(.1)
        trajectory=trajectory_record(reviewed_path([start,goal],20)[0]);stamp=time.time_ns()
        p=dict(sequence=sequence,session=fake.session,generation=fake.generation,observation_ns=stamp-100_000_000,
            received_ns=stamp-50_000_000,model_metadata={'checkpoint':CHECKPOINT,'num_steps':10},observation_raw=start.tolist(),
            plan_sha256='fixture',source_code_sha256={},step=dict(passed=True,qualification={'passed':True},selected_policy_rows=[0],
                arm_action_scale=.02,start_raw=start.tolist(),goal_raw=goal.tolist(),trajectory=trajectory))
        p['proposal_sha256']=canonical_hash(p);return p
    def bridge(self,fake,proposal):
        start=fake.desired;goal=fake.policy_return_route[-2]
        b=dict(scope='post_policy_direct_return',session=fake.session,plan_sha256='fixture',source_code_sha256={},
            proposal_sha256=proposal['proposal_sha256'],start_raw=start.tolist(),goal_raw=goal.tolist(),
            trajectory=trajectory_record(reviewed_path([start,goal],40)[0]),
            qualification={'passed':True,'continuous':{'passed':True},'dynamics':{'passed':True}})
        b['return_bridge_sha256']=canonical_hash(b)
        (fake.a.output/'outbox'/f'return_bridge_{proposal["sequence"]}.json').write_text(json.dumps(b))

    def test_three_fresh_generations_execute_once_and_join_fixed_initial_return(self):
        with tempfile.TemporaryDirectory() as directory:
            fake=self.fixture(directory);predecessor=fake.policy_return_route[-2].copy();old=[]
            for sequence in range(1,4):
                p=self.proposal(fake,sequence);self.assertTrue(fake.accept(p)[0]);self.bridge(fake,p);old.append(p)
                self.assertEqual(fake.stats['checkpoint_actions_executed'],sequence)
                if sequence<3:
                    fake.ready_next_cycle()
                    self.assertIn('old_hold_generation',fake.accept(p)[1]['reasons'])
                    np.testing.assert_array_equal(fake.context()['return_predecessor_raw'],predecessor)
            fake.phase='waiting_policy';fake.generation+=1;fake.tick(fake.desired)
            fourth=self.proposal(fake,4)
            self.assertIn('reviewed_policy_count_exhausted',fake.accept(fourth)[1]['reasons'])
            before=len(fake.calls);fake.return_home()
            np.testing.assert_array_equal(fake.calls[before],predecessor)
            self.assertTrue(fake.stats['return_bridge_used']);self.assertTrue(fake.stats['return_completed'])
            self.assertEqual(len(fake.stats['policy_history']),3)
    def test_no_next_cycle_after_missing_exit_or_unmeasured_motion(self):
        with tempfile.TemporaryDirectory() as directory:
            fake=self.fixture(directory);p=self.proposal(fake,1);fake.accept(p)
            with self.assertRaises(SoftReturn):fake.ready_next_cycle()
            self.bridge(fake,p);fake.stats['checkpoint_motion_qualification']['passed']=False
            with self.assertRaises(SoftReturn):fake.ready_next_cycle()
    def test_owner_rejects_accumulation_even_with_valid_hash_and_relative_step(self):
        with tempfile.TemporaryDirectory() as directory:
            fake=self.fixture(directory);fake.desired[3]-=np.deg2rad(.45);fake.tick(fake.desired)
            p=self.proposal(fake,1)
            self.assertIn('outside_fixed_initialization_envelope',fake.accept(p)[1]['reasons'])
            self.assertEqual(fake.stats['checkpoint_steps_dispatched'],0)

if __name__=='__main__':unittest.main()
