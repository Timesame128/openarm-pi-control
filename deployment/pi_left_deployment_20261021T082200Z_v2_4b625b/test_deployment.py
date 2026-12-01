"""New deployment contract/bridge tests; no CAN sockets, no model inference."""
from dataclasses import replace
import copy,math,tempfile,unittest
from pathlib import Path
import numpy as np
from deployment_contract import DeploymentContract,CHECKPOINT,canonical_hash,policy_motion_result
from deployment_bridge import DeploymentBridge,progress_axes
from execution_core import VectorGuard,KP,BUDGET,DEG

class ContractTests(unittest.TestCase):
    def setUp(self):
        self.c=DeploymentContract();self.now=2_000_000_000
        self.p=dict(sequence=3,session='test',generation=7,observation_ns=1_600_000_000,received_ns=1_805_000_000,
            observation_raw=[0.]*8,model_metadata={'checkpoint':CHECKPOINT,'num_steps':10})
        self.f=dict(timestamp_ns=self.now,session='test',generation=7,phase='waiting_policy',motor_status_codes=[1]*8,qpos_rad=[0.]*8)
    def admit(self):return self.c.admit(self.p,self.f,self.now,2,'test')
    def test_205ms_inference_plus_planning_is_accepted_at_400ms_total(self):
        self.assertTrue(self.admit()['passed'])
        self.assertTrue(self.c.receipt(1_400_000_000,1_605_000_000,self.now)['passed'])
    def test_original_age_expires_after_600ms_without_timestamp_refresh(self):
        self.p['observation_ns']=1_399_999_999
        self.assertIn('observation_expired',self.admit()['reasons'])
        self.assertFalse(self.c.receipt(1_600_000_000,1_805_000_000,2_201_000_000)['passed'])
    def test_late_local_feedback_is_not_covered_by_cloud_budget(self):
        self.f['timestamp_ns']=self.now-101_000_000
        self.assertIn('feedback_expired',self.admit()['reasons'])
    def test_reordered_clocks_wrong_owner_generation_replay_and_moving_are_rejected(self):
        for field,value in [('sequence',2),('session','other'),('generation',6),('observation_ns',1_900_000_000)]:
            old=self.p[field];self.p[field]=value
            self.assertFalse(self.admit()['passed']);self.p[field]=old
        self.f['phase']='policy_motion';self.assertFalse(self.admit()['passed'])
    def test_wrong_checkpoint_steps_and_state_drift_are_rejected(self):
        self.p['model_metadata']['num_steps']=5;self.assertFalse(self.admit()['passed'])
        self.p['model_metadata']['num_steps']=10;self.f['qpos_rad'][0]=.101*DEG
        self.assertIn('state_moved_since_observation',self.admit()['reasons'])
    def test_local_safety_limits_cannot_be_relaxed_with_cloud_tolerance(self):
        for kwargs in ({'feedback_max_age_s':.11},{'control_period_s':.1},{'policy_arm_step_rad':1*DEG},{'observation_max_age_s':1.1}):
            with self.assertRaises(ValueError):replace(self.c,**kwargs).validate()
    def test_command_without_encoder_motion_is_not_a_success(self):
        start=np.zeros(8);goal=start.copy();goal[3]=.2*DEG
        self.assertFalse(policy_motion_result(start,goal,start,start)['passed'])
        actual=goal.copy();self.assertTrue(policy_motion_result(start,goal,start,actual)['passed'])
        actual=-goal;self.assertFalse(policy_motion_result(start,goal,start,actual)['passed'])
    def test_large_pose_gravity_mapping_tracks_model_without_increasing_budget(self):
        initial=np.zeros(8);g0=np.zeros(8);g0[3]=.55;ff=.65*g0
        wire=initial+(g0-ff)/KP
        b=DeploymentBridge(initial,wire,g0,ff,8.)
        for age in np.arange(8.05,28.05,.05):
            g=g0.copy();g[3]+=(float(age)-8)/20*1.09
            target,actual_ff=b.update(initial,g,float(age),initial,np.zeros(8,bool))
            self.assertTrue(np.all(np.abs(actual_ff)<=BUDGET))
            nominal=KP*(target-initial)+actual_ff
            self.assertLess(abs(nominal[3]-g[3]),1e-10)
        self.assertGreater(actual_ff[3]-ff[3],.65)
    def test_high_gravity_accepted_hold_is_distinct_from_a_moving_stall(self):
        initial=np.zeros(8);desired=initial.copy();desired[3]=.08*DEG
        axes=np.zeros(8,bool);axes[3]=True
        guard=VectorGuard(initial,np.repeat(-1.,8),np.repeat(1.,8))
        encoded=[dict(nominal=0.,effort_limited=False) for _ in range(8)];encoded[3]['nominal']=1.65
        guard.check_progress(encoded,initial,desired,8.,progress_axes(axes,False,desired,initial))
        guard.check_progress(encoded,initial,desired,20.,progress_axes(axes,False,desired,initial))
        guard.check_progress(encoded,initial,desired,21.,progress_axes(axes,True,desired,initial))
        with self.assertRaises(ValueError):guard.check_progress(encoded,initial,desired,23.01,progress_axes(axes,True,desired,initial))
    def test_changed_plan_or_code_fails_source_binding(self):
        from mission_executor import verify_plan
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);(root/'one.py').write_text('pass')
            import hashlib
            value=dict(source_code_sha256={'one.py':hashlib.sha256((root/'one.py').read_bytes()).hexdigest()},source_sha256={},source_plan_run=str(root))
            value['plan_sha256']=canonical_hash(value);verify_plan(value,root)
            (root/'one.py').write_text('changed')
            with self.assertRaises(ValueError):verify_plan(value,root)
if __name__=='__main__':unittest.main(verbosity=2)

