"""Check the real eight-axis progress loop, shared clock and plan gating."""
import copy,unittest
import numpy as np
from execution_core import VectorGuard
from gripper_control import PROFILE,IntegratedGripper,control_profile,clock_certificate,make_clock
from gripper_execution import endpoint_profile
from deployment_geometry import reviewed_path
from test_gripper_execution import Mapping


class IntegratedTests(unittest.TestCase):
    def plan(self):return dict(gripper_execution=endpoint_profile(Mapping()),gripper_control=copy.deepcopy(PROFILE))
    def test_gripper_holding_never_suppresses_a_stalled_arm(self):
        plan=self.plan();q=np.zeros(8);q[7]=.775;target=q.copy();target[1]=.004;target[7]=.781
        guard=VectorGuard(q,np.r_[np.repeat(-1.,7),0.],np.r_[np.repeat(1.,7),.7854],gripper_execution=plan['gripper_execution'])
        stopped=False
        for i in range(1,70):
            age=i*.05
            # High-output arm fixture and a qualified gripper holding packet.
            enc=[dict(nominal=0.,effort_limited=False) for _ in range(8)];enc[1]=dict(nominal=2.5,effort_limited=True);enc[7]=dict(nominal=.18,effort_limited=False)
            try:guard.check_progress(enc,q,target,age,np.array([False,True,False,False,False,False,False,True]),np.r_[0.,1.,np.zeros(5),1.],qualified_gripper_hold=True)
            except ValueError as e:self.assertIn('motor 2',str(e));stopped=True;break
        self.assertTrue(stopped)
        self.assertEqual(guard.progress_age[7],0.)
    def test_integrated_gain_and_hold_use_the_accepted_boundaries(self):
        plan=self.plan();driver=IntegratedGripper(plan);q=np.zeros(8);q[7]=.025;goal=q.copy();goal[7]=.7814526588845663
        path,_=reviewed_path([q,goal],90.,gripper_execution=plan['gripper_execution']);driver.begin(q,q,goal,path,0.)
        driver.clock=None;driver.ready=True
        for i in range(1,21):
            kp,arrived=driver.command(goal[7],.775,0.,i*.05,[.775]*20)
            self.assertTrue(arrived);self.assertLessEqual(driver.gain.last['pre_guard_nominal_nm'],.2+1e-10)
        self.assertLessEqual(driver.gain.last['encoded_kp'],30.)
    def test_common_clock_proves_each_arm_acceleration_and_preserves_geometry(self):
        p=self.plan()['gripper_execution'];start=np.zeros(8);start[7]=.025;goal=start.copy();goal[1]=np.deg2rad(.5);goal[7]=.7814526588845663
        path,_=reviewed_path([start,goal],90.,gripper_execution=p);proof=clock_certificate(path)
        self.assertTrue(proof['passed']);self.assertTrue(proof['geometry_reference_unchanged'])
        self.assertTrue(np.all(np.asarray(proof['acceleration_upper_bound_rad_s2'])<=proof['acceleration_ceiling_rad_s2']))
        clock=make_clock(0.,path)
        for i in range(1,100):clock.advance(i*.05,.018,True)
        self.assertLess(clock.virtual,4.95)
    def test_exception_profile_requires_explicit_mode_and_rejects_changes(self):
        self.assertIsNone(control_profile({}))
        for field in ('maximum_window_s','maximum_reference_goal_gap_rad'):
            p=self.plan();p['gripper_control']['hold'][field]*=2
            with self.assertRaises(ValueError):control_profile(p)
    def test_same_gripper_goal_or_interior_return_cannot_rearm_endpoint_exception(self):
        plan=self.plan();driver=IntegratedGripper(plan);q=np.zeros(8);q[7]=.775;goal=q.copy()
        path,_=reviewed_path([q,goal],90.,gripper_execution=plan['gripper_execution']);driver.begin(q,q,goal,path,0.)
        self.assertIsNone(driver.arrival);self.assertIsNone(driver.clock)
        goal[7]=.5;path,_=reviewed_path([q,goal],90.,gripper_execution=plan['gripper_execution']);driver.begin(q,q,goal,path,0.)
        self.assertIsNone(driver.arrival)
