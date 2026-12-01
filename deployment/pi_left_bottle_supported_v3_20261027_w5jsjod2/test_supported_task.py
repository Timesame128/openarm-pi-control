"""Fault injections for the newly integrated object-contact admission."""
import copy,time,unittest
from unittest.mock import patch
import numpy as np
from contact_control import ContactStop,verify_alignment
from deployment_contract import DeploymentContract,CHECKPOINT,canonical_hash
from supported_contract import alignment_gate,authorize_task,contact_intent,supported_passed
from task_profile import PROFILE


def local_evidence(stamp):
    return dict(target_id='red_capped_empty_bottle',session='test',generation=2,
        arms_held=True,target_between_fingers_verified=True,local_scene_clear_verified=True,
        palm_and_wrist_clear_verified=True,diameter_m=.065,source='operator_confirmed',observed_at_ns=stamp)


class SupportedTests(unittest.TestCase):
    def setUp(self):
        self.now=time.time_ns();self.evidence=local_evidence(self.now)
        self.response=dict(sequence=3,session='test',generation=2,observation_ns=self.now-100_000_000,
            received_ns=self.now-20_000_000,model_metadata=dict(checkpoint=CHECKPOINT,num_steps=10))
        self.feedback=dict(timestamp_ns=self.now,session='test',generation=2,phase='waiting_policy',
            motor_status_codes=[1]*8,qpos_rad=[0.]*8)
        self.actions=np.zeros((10,7));self.actions[0,6]=1.

    def intent(self):
        return contact_intent(self.response,self.actions,[0.]*8,self.feedback,DeploymentContract(),-1,'test')

    def test_operator_window_does_not_relax_perception_gate(self):
        gate=dict(self.evidence,observed_at_ns=self.now-80_000_000_000)
        alignment_gate(gate,self.now,'test',2)
        gate['source']='qualified_local_perception'
        with self.assertRaises(ContactStop):alignment_gate(gate,self.now,'test',2)

    def test_operator_window_is_fixed_and_nonrenewable(self):
        for stamp in [self.now+1,self.now-90_000_000_001]:
            with self.assertRaises(ContactStop):alignment_gate(dict(self.evidence,observed_at_ns=stamp),self.now,'test',2)

    def test_finger_alignment_cannot_exempt_palm(self):
        gate=dict(self.evidence,palm_and_wrist_clear_verified=False)
        with self.assertRaises(ContactStop):alignment_gate(gate,self.now,'test',2)

    def test_wrong_session_generation_and_target_are_refused(self):
        for change in [dict(session='old'),dict(generation=1),dict(target_id='another'),dict(diameter_m=.2)]:
            with self.subTest(change=change),self.assertRaises(ContactStop):
                alignment_gate(dict(self.evidence,**change),self.now,'test',2)

    def test_fresh_first_close_only_has_no_arm_rows(self):
        self.actions[0,:6]=[1,2,3,4,5,6]
        result=self.intent();self.assertTrue(result['passed']);self.assertEqual(result['executed_arm_rows'],[])
        self.assertEqual(result['original_first_row'][:6],[1,2,3,4,5,6])

    def test_later_close_cannot_override_first_open(self):
        self.actions[0,6]=-1;self.actions[1:,6]=1
        self.assertFalse(self.intent()['passed'])

    def test_expired_policy_cannot_reuse_long_operator_window(self):
        self.response['observation_ns']=self.now-601_000_000
        self.assertFalse(self.intent()['passed'])

    def test_feedback_and_hold_generation_cannot_be_replayed(self):
        for change in [dict(generation=1),dict(phase='returning_home'),dict(motor_status_codes=[0]*8),dict(timestamp_ns=self.now-101_000_000)]:
            original=self.feedback;self.feedback=dict(original,**change)
            self.assertFalse(self.intent()['passed']);self.feedback=original

    def test_state_drift_refuses_close(self):
        self.feedback['qpos_rad'][0]=np.deg2rad(.11)
        self.assertFalse(self.intent()['passed'])

    def test_other_checkpoint_cannot_trigger_contact(self):
        self.response['model_metadata']['checkpoint']='another'
        self.assertFalse(self.intent()['passed'])

    def test_bad_action_shape_and_nan_are_refused(self):
        for actions in [np.zeros((50,7)),np.full((10,7),np.nan)]:
            self.actions=actions
            with self.assertRaises(ValueError):self.intent()

    def test_old_empty_loop_authorization_is_insufficient(self):
        plan=dict(plan_sha256='abc',contact_profile={},joint2_control={},gripper_control={})
        with self.assertRaises(ValueError):authorize_task(plan,dict(hardware_execution_authorized=True,expires_at_unix=time.time()+60))

    def test_exact_contact_output_authorization_and_expiry(self):
        plan=dict(plan_sha256='abc',contact_profile={},joint2_control={},gripper_control={})
        auth=dict(hardware_execution_authorized=True,operator_present_and_path_clear=True,
            supported_object_contact_authorized=True,lift_authorized=False,
            increased_j1_j4_output_and_j1_trim_authorized=True,gripper_qualified_hold_authorized=True,
            plan_sha256='abc',task_profile_sha256=canonical_hash(PROFILE),
            contact_profile_sha256=canonical_hash({}),joint2_control_sha256=canonical_hash({}),
            gripper_control_sha256=canonical_hash({}),expires_at_unix=110.)
        authorize_task(plan,auth,now=100.)
        for key in ['increased_j1_j4_output_and_j1_trim_authorized','supported_object_contact_authorized']:
            with self.assertRaises(ValueError):authorize_task(plan,dict(auth,**{key:False}),now=100.)
        with self.assertRaises(ValueError):authorize_task(plan,auth,now=111.)

    def test_supported_result_needs_release_return_and_disable(self):
        stats=dict(initialization_qualified=True,fresh_policy_close_admitted=True,
            supported_contact_hold_qualified=True,contact_released=True,return_completed=True,
            all_left_motors_disabled_after=True,error=None)
        self.assertTrue(supported_passed(stats))
        for key in stats:
            changed=dict(stats,**{key:'fault' if key=='error' else False})
            self.assertFalse(supported_passed(changed))

    def test_gripper_release_precedes_any_arm_return(self):
        from supported_executor import SupportedMission
        # Pure fake owner: this calls no OpenArm constructor or socket.
        mission=SupportedMission.__new__(SupportedMission)
        mission.contact_driver=None;mission.preshape=True;mission.desired=np.array([1.,2,3,4,5,6,7,.38])
        mission.gripper_profile=dict(open_rad=.78);mission.g=type('G',(),{})()
        mission.g.task_finger_contact_authorized=True;mission.finger_contact_scope=True;mission.stats={};events=[]
        def follow(start,goal):
            np.testing.assert_array_equal(start[:7],goal[:7]);events.append('open');mission.desired=goal
        def settle(goal,**kwargs):events.append('stable')
        mission.follow=follow;mission.settle=settle
        mission.release_contact()
        self.assertEqual(events,['open','stable']);self.assertFalse(mission.finger_contact_scope)
        self.assertTrue(mission.stats['contact_released'])


if __name__=='__main__':unittest.main()
