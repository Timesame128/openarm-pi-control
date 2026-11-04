"""Recorded small-action regression; no CAN opened and no model inference."""
import collections
import unittest
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
from deployment_bridge import DeploymentBridge
from deployment_contract import policy_motion_result,policy_motion_feasible
from execution_core import DEG,KP,KD,VectorGuard,J4_35_PROFILE
from mission_executor import Mission,SoftReturn

Q=25/65535

class PolicySettleTests(unittest.TestCase):
    def recording(self):
        # v6 sequence 11: original endpoint test passed, motion test failed.
        start=np.zeros(8);start[3]=35*DEG;start[5]=-25*DEG;start[7]=.7509346150911735
        before=start.copy();before[3]+=.04760145312722*DEG;before[5]-=.058980396638788*DEG
        goal=start.copy();goal[3]+=.14678582035686938*DEG;goal[5]-=.142539531531508*DEG;goal[7]+=.00125
        after=before.copy();after[3]+=3*Q;after[5]-=Q
        return start,goal,before,after

    def settle_fixture(self,actual):
        fake=Mission.__new__(Mission);fake.plan={'stage_settle_timeout_s':30.}
        fake.returning=False;fake.began=0.;fake.samples=collections.deque(maxlen=50)
        now=[0.]
        def tick(goal):
            now[0]+=.05;fake.state={'qpos_rad':actual.tolist()};fake.samples.append((now[0],actual.copy()))
        fake.tick=tick
        return fake,now

    def test_recorded_no_gripper_motion_and_one_j6_count_do_not_qualify(self):
        start,goal,before,after=self.recording()
        self.assertTrue(np.max(np.abs(after[:7]-goal[:7]))<.002)
        self.assertTrue(abs(after[7]-goal[7])<.01)
        result=policy_motion_result(start,goal,before,after)
        self.assertFalse(result['passed']);self.assertIn(7,result['qualified_axes'])
        fake,now=self.settle_fixture(after)
        with patch('mission_executor.time.monotonic',side_effect=lambda:now[0]):
            with self.assertRaises(SoftReturn):fake.settle(goal,minimum=5.,motion_check=(start,before))
        self.assertLess(now[0],30.1)

    def test_original_motion_and_stability_are_both_required_before_next_cycle(self):
        start,goal,before,after=self.recording();after[5]-=Q;after[7]+=Q
        self.assertTrue(policy_motion_result(start,goal,before,after)['passed'])
        fake,now=self.settle_fixture(after)
        with patch('mission_executor.time.monotonic',side_effect=lambda:now[0]):
            fake.settle(goal,minimum=5.,motion_check=(start,before))
        self.assertGreater(now[0],5.);self.assertLess(now[0],7.)

    def test_actual_start_precheck_rejects_target_with_wrong_physical_direction(self):
        start=np.zeros(8);goal=start.copy();goal[3]=.06*DEG
        before=start.copy();before[3]=.08*DEG
        self.assertFalse(policy_motion_feasible(start,goal,before)['passed'])
        self.assertTrue(policy_motion_feasible(start,goal,start)['passed'])

    def test_finer_policy_deadband_preserves_default_and_trim_rate(self):
        zero=np.zeros(8);goal=zero.copy();goal[5]=.04*DEG
        axes=np.zeros(8,bool);axes[5]=True
        trims=[]
        for precise in (False,True):
            b=DeploymentBridge(zero,zero,zero,zero,8.,trim_axes=axes)
            b.last_desired=goal.copy();b.stable_since[:]=6.;b.quiet_since[:]=6.;b.quiet_anchor[:]=0.;b.last_trim_update[:]=6.
            if precise:b.trim_deadband_rad[5]=Q/2
            b.update(goal,zero,8.05,zero,np.zeros(8,bool),np.zeros(8,bool))
            trims.append(b.trim[5])
        self.assertEqual(trims[0],0.);self.assertGreater(trims[1],0.)
        self.assertLessEqual(trims[1],.01*DEG+1e-12)

    def test_commissioned_gripper_gain_still_has_original_encoded_torque_cap(self):
        self.assertEqual(KP[7],30.)
        q=np.zeros(8);goal=q.copy();goal[7]=.04
        guard=VectorGuard(q,np.repeat(-1.,8),np.repeat(1.,8),profile=J4_35_PROFILE)
        result=guard.encode_vector(goal,q,q,KP,KD,q,.05)
        self.assertTrue(result[7]['effort_limited']);self.assertLessEqual(abs(result[7]['nominal']),.2)
        self.assertAlmostEqual(result[7]['kp'],30.,delta=.13)

if __name__=='__main__':unittest.main()
