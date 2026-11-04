import collections,copy,time,unittest
from types import SimpleNamespace
from unittest.mock import Mock,patch
import numpy as np
from joint2_control import PROFILE,Joint2Driver,control_profile,goal_in_scope,load_qualification,planning_start_ok
from j2_contract import PARAMETERS as P,Q
from execution_core import VectorGuard,actuator_profile,J4_35_J2_PROFILE
from gripper_control import PROFILE as GRIPPER,IntegratedGripper
from gripper_execution import endpoint_profile
from qualified_hold import QualifiedHold
from deployment_contract import DeploymentContract,CHECKPOINT
from test_gripper_execution import Mapping
from mission_executor import Mission


class Joint2IntegrationTests(unittest.TestCase):
    def plan(self):return dict(joint2_control=copy.deepcopy(PROFILE),joint2_reference_anchor_raw=0.,
        gripper_control=copy.deepcopy(GRIPPER),gripper_execution=endpoint_profile(Mapping()),session_maximum_s=900.)

    def test_joint2_budget_is_reduced_without_changing_other_axis_budgets(self):
        old,old_stop=actuator_profile('supervised_j4_3p5nm_v1');new,stop=actuator_profile(J4_35_J2_PROFILE)
        self.assertEqual(new[1],1.5);self.assertEqual(stop[1],1.7)
        np.testing.assert_array_equal(new[[0,2,3,4,5,6,7]],old[[0,2,3,4,5,6,7]])

    def test_profile_and_cumulative_j2_scope_cannot_expand(self):
        plan=self.plan();goal=np.zeros(8);goal[1]=np.deg2rad(.25)
        self.assertTrue(goal_in_scope(plan,goal));goal[1]+=.000001;self.assertFalse(goal_in_scope(plan,goal))
        plan['joint2_control']['parameters']['command_budget_nm']=3.
        with self.assertRaises(ValueError):control_profile(plan)

    def test_live_joint2_guards_keep_original_torque_velocity_and_scope_limits(self):
        driver=Joint2Driver(np.zeros(8),0.);goal=np.zeros(8)
        for field,value in [('qpos_rad',.00501),('qvel_rad_s',.151),('qtorque_nm',1.701)]:
            state={k:[0.]*8 for k in ('qpos_rad','qvel_rad_s','qtorque_nm')};state[field][1]=value
            with self.assertRaisesRegex(ValueError,'J2'):driver.feedback_ok(state,goal)

    def test_static_reference_tolerance_does_not_relax_actual_observation_drift(self):
        plan=self.plan();start=np.zeros(8);start[7]=plan['gripper_execution']['open_rad'];actual=start.copy();actual[7]-=.004
        state=dict(qpos_rad=actual.tolist(),qvel_rad_s=[0.]*8)
        self.assertTrue(planning_start_ok(plan,start,state,[actual]*20))
        self.assertFalse(planning_start_ok(plan,start,state,[]))
        state['qvel_rad_s'][7]=.051;self.assertFalse(planning_start_ok(plan,start,state,[actual]*20))
        stamp=time.time_ns();state.update(timestamp_ns=stamp,session='test',generation=1,phase='waiting_policy',motor_status_codes=[1]*8)
        proposal=dict(observation_ns=stamp-10_000_000,received_ns=stamp-5_000_000,sequence=1,session='test',generation=1,
            observation_raw=start.tolist(),model_metadata={'checkpoint':CHECKPOINT,'num_steps':10})
        self.assertIn('state_moved_since_observation',DeploymentContract().admit(proposal,state,stamp,-1,'test')['reasons'])

    def test_new_joint2_model_ceiling_is_used_in_combined_motion_proof(self):
        report=dict(passed=True,dynamics={'peak_model_torque_nm':[0.,1.3,0.,0.,0.,0.,0.]})
        self.assertFalse(load_qualification(report,PROFILE)['passed'])

    def test_joint2_wire_is_bounded_even_with_full_trim_and_an_offset_start(self):
        home=np.zeros(8);home[1]=Q;driver=Joint2Driver(home,0.)
        goal=home.copy();goal[1]+=P['delta_rad'];driver.bridge.trim[1]=P['trim_cap_rad']
        driver.bridge.last_desired=goal.copy();driver.bridge.stable_since[1]=-2.
        value,_=driver.command(goal,home,.05,np.zeros(8,bool))
        self.assertLessEqual(value,P['actual_envelope_rad']);self.assertTrue(driver.bound_limited)

    def test_actual_owner_stops_blocked_joint2_before_any_transmit_during_gripper_hold(self):
        plan=self.plan();q=np.zeros(8);q[7]=.775;target=q.copy();target[1]=P['delta_rad'];target[7]=plan['gripper_execution']['open_rad']
        state=dict(timestamp_ns=time.time_ns(),qpos_rad=q.tolist(),qvel_rad_s=[0.]*8,qtorque_nm=[0.]*8,motor_status_codes=[1]*8)
        owner=Mission.__new__(Mission);owner.plan=plan;owner.gripper_profile=plan['gripper_execution'];owner.gripper_driver=IntegratedGripper(plan)
        owner.gripper_driver.ready=True;owner.gripper_driver.gain.previous_age=9.95;owner.gripper_driver.gain.previous_kp=30.
        owner.gripper_driver.arrival=QualifiedHold(.025,float(target[7]));owner.joint2_driver=Joint2Driver(q,0.)
        owner.joint2_driver.bridge.last_age=9.95;owner.joint2_driver.last_reference=target.copy();owner.joint2_driver.last_reference[1]-=.0001
        owner.joint2_driver.progress.q=0.;owner.joint2_driver.progress.age=7.;owner.joint2_driver.progress.direction=1.
        owner.a=SimpleNamespace(authorization_data={'expires_at_unix':time.time()+600},output=SimpleNamespace())
        owner.returning=False;owner.phase='policy_motion';owner.policy_motion_deadline=1000.;owner.began=90.;owner.next_tick=99.95
        owner.timing=Mock();owner.stats={'control_vectors':10};owner.feedback=Mock();owner.feedback.latest.return_value=state
        owner.contract=DeploymentContract();owner.pipe=123;owner.reader=(Mock(),Mock());owner.desired=target.copy();owner.last_limited=np.zeros(8,bool)
        owner.g=SimpleNamespace(calibration=SimpleNamespace(arm_q=lambda v:np.asarray(v)[:7]),collision=lambda *a:{'passed':True})
        owner.path_limits=lambda:None;owner.dynamics=SimpleNamespace(gravity=lambda q:np.zeros(8))
        owner.bridge=SimpleNamespace(trim_axes=np.zeros(8,bool),trim=np.zeros(8),update=lambda *a:(target.copy(),np.zeros(8)))
        owner.samples=collections.deque((9.+i*.05,q.copy()) for i in range(20))
        owner.guard=VectorGuard(q,np.r_[np.repeat(-1.,7),.024986648355840302],np.r_[np.repeat(1.,7),.7814526588845663],
            profile=J4_35_J2_PROFILE,gripper_execution=plan['gripper_execution'])
        with patch('mission_executor.time.monotonic',return_value=100.),patch('mission_executor.os.write'):
            with self.assertRaisesRegex(ValueError,'motor 2'):owner._tick(target,np.zeros(8,bool))
        self.assertTrue(owner.gripper_driver.last['qualified_endpoint_hold'])
        owner.reader[0].get_arm().mit_control_one.assert_not_called()
