"""Contact admission, release ordering and real frozen jaw calculations; no I/O."""
import copy
from types import SimpleNamespace
import unittest
import numpy as np
from openarm_control.runtime.grasp_task import GraspTask,ContactJaw,CarryJaw,PickBottleTask,contact_module,contact_mapping
from openarm_control.servo.persistent_gripper import PersistentGripper
import test_scoped_runtime as legacy

NS=1_800_000_000_000_000_000


class Channel:
    error=None
    alignment=None
    def publish(self,value):self.status=value


class GraspCases(unittest.TestCase):
    @classmethod
    def setUpClass(cls):legacy.ScopedCases.setUpClass.__func__(cls)
    @classmethod
    def tearDownClass(cls):legacy.ScopedCases.tearDownClass.__func__(cls)
    def setup_flow(self):
        mapping=contact_mapping(self.modules)
        jaw=PersistentGripper(self.modules,mapping.motor_for_aperture(.10),NS,'fixture')
        jaw.request_local_hold('task_configuration_hold_current')
        q=np.r_[self.scope.start[:7],jaw.reference]
        state=dict(qpos_rad=q.tolist(),qvel_rad_s=[0.]*8,qtorque_nm=[0.]*8,
            motor_status_codes=[1]*8,timestamp_ns=NS,generation=1)
        owner=SimpleNamespace(core=SimpleNamespace(gripper=jaw),session='fixture',generation=1,
            last_feedback=state,last_sample=dict(q=q[:7],velocity=np.zeros(7)),recent_feedback=[copy.deepcopy(state) for _ in range(10)])
        channel=Channel();provider=SimpleNamespace(arm_hold_requested=False,last_policy_event=None)
        flow=GraspTask(self.modules,mapping,channel)
        return flow,owner,provider,channel
    def evidence(self,owner,now):
        return dict(target_id='red_capped_empty_bottle',session=owner.session,generation=owner.generation,
            arms_held=True,target_between_fingers_verified=True,local_scene_clear_verified=True,
            diameter_m=.065,source='operator_confirmed',observed_at_ns=now,approved=True)
    def alignment_wait(self):
        f,o,p,c=self.setup_flow();f.tick(o,p,NS+60_000_000_000,NS,60.)
        self.assertTrue(p.arm_hold_requested);self.assertEqual(f.phase,'BRAKE_ARM')
        f.tick(o,p,NS+60_050_000_000,NS,60.);self.assertEqual(f.phase,'WAIT_ALIGNMENT')
        return f,o,p,c
    def test_no_close_without_local_alignment(self):
        f,o,p,c=self.alignment_wait();jaw=o.core.gripper
        p.last_policy_event=dict(session=o.session,generation=1,original_action=[0.]*6+[1.],observation_ns=NS+61_000_000_000,tick_ns=NS+61_000_000_000)
        f.tick(o,p,NS+61_000_000_000,NS,60.)
        self.assertEqual(f.phase,'WAIT_ALIGNMENT');self.assertEqual(jaw.path_starts,0)
    def test_alignment_owner_and_freshness_enforced(self):
        for change in (dict(session='other'),dict(generation=0),dict(target_between_fingers_verified=False),dict(observed_at_ns=NS-100_000_000_000)):
            f,o,p,c=self.alignment_wait();c.alignment=dict(self.evidence(o,NS+61_000_000_000),**change)
            with self.assertRaises(ValueError):f.tick(o,p,NS+61_000_000_000,NS,60.)
            self.assertNotIsInstance(o.core.gripper,ContactJaw)
    def test_rejected_alignment_opens_before_return(self):
        f,o,p,c=self.alignment_wait();c.alignment=dict(approved=False)
        self.assertFalse(f.tick(o,p,NS+61_000_000_000,NS,60.));self.assertEqual(f.phase,'BRAKE_JAW_FOR_OPEN')
        f.tick(o,p,NS+61_050_000_000,NS,60.);self.assertEqual(f.phase,'OPENING')
        self.assertFalse(f.return_requested)
        o.core.gripper.last=dict(local_move_complete=True)
        self.assertTrue(f.tick(o,p,NS+61_100_000_000,NS,60.));self.assertFalse(f.summary()['completed'])
    def test_preshape_is_bounded_local_move_and_has_no_endpoint_exception(self):
        f,o,p,c=self.alignment_wait();now=NS+61_000_000_000;c.alignment=self.evidence(o,now)
        jaw=o.core.gripper
        for n in range(1,1221):jaw.step(dict(source_kind='hold',session=o.session,sampled_ns=NS+n*50_000_000),jaw.reference,0.)
        f.tick(o,p,now,NS,60.);self.assertEqual(f.phase,'PRESHAPE');jaw=o.core.gripper
        self.assertEqual(jaw.path_starts,1);self.assertEqual(jaw.origin['source_kind'],'task_local_move')
        # Advance the real frozen progress clock with ideal feedback, not CAN.
        jaw.last_ns=now
        for i in range(1,1801):
            sample=dict(source_kind='hold',session=o.session,sampled_ns=now+i*50_000_000)
            actual=jaw.reference
            result=jaw.step(sample,actual,0.)
            self.assertLessEqual(result['kp'],15.);self.assertFalse(result['qualified_endpoint_hold'])
            if result['local_move_complete']:break
        self.assertTrue(result['local_move_complete']);self.assertLess(i,1800)
        self.assertAlmostEqual(jaw.reference,contact_mapping(self.modules).motor_for_aperture(.090))
    def test_policy_close_must_be_fresh_and_after_preshape(self):
        f,o,p,c=self.setup_flow();f.since=NS+5_000_000_000
        event=dict(session=o.session,generation=1,original_action=[0.]*6+[1.],observation_ns=NS+5_000_000_000,tick_ns=NS+5_100_000_000)
        p.last_policy_event=event;self.assertTrue(f._close_intent(p,o,NS+5_200_000_000))
        for change in (dict(generation=2),dict(tick_ns=NS),dict(observation_ns=NS),dict(original_action=[0.]*6+[-1.])):
            p.last_policy_event=dict(event,**change);self.assertFalse(f._close_intent(p,o,NS+5_200_000_000))
    def test_contact_preserves_hold_release_before_return(self):
        f,o,p,c=self.setup_flow();mapping=contact_mapping(self.modules)
        now=NS+1_000_000_000;start=mapping.motor_for_aperture(.090)
        driver=contact_module(self.modules['root']).BottleContact(mapping,start,self.evidence(o,now),now,o.session,1,operator_alignment_valid_s=90.)
        f.empty_jaw=o.core.gripper;f.arm_reference=np.array(o.last_sample['q']);f.evidence=self.evidence(o,now)
        jaw=ContactJaw(driver,start,now,o.session,1,f.arm_reference);o.core.gripper=jaw;f._phase('CONTACT',now)
        low,high=self.scope.guard_bounds(self.modules,self.bundle['g'].model)
        guard=self.modules['execution_core'].VectorGuard(np.r_[f.arm_reference,start],low,high,
            profile=self.modules['plan']['actuator_profile'],gripper_execution=self.modules['plan']['gripper_execution'])
        q=start;previous=0.;qualified=False
        for i in range(1,1701):
            stamp=now+i*50_000_000
            # A supported65mm object blocks closure; fixed feedback is explicit fixture input.
            q=max(jaw.reference,mapping.motor_for_aperture(.065))
            state=o.last_feedback;state['qpos_rad'][7]=q;state['qtorque_nm'][7]=previous;state['timestamp_ns']=stamp
            jaw.set_feedback(state,previous)
            sample=dict(sampled_ns=stamp,session=o.session,q=f.arm_reference,velocity=np.zeros(7))
            result=jaw.step(sample,q,0.)
            actual=np.r_[f.arm_reference,q];desired=np.r_[f.arm_reference,jaw.reference]
            encoded=guard.encode_vector(desired,actual,np.zeros(8),np.r_[np.zeros(7),result['kp']],
                np.r_[np.zeros(7),result['kd']],np.r_[np.zeros(7),result['feedforward_nm']],i*.05)
            guard.check_progress(encoded,actual,desired,i*.05,np.r_[np.zeros(7,dtype=bool),True],
                np.r_[np.zeros(7),np.sign(jaw.velocity)],qualified_gripper_hold=False)
            previous=encoded[7]['nominal']
            self.assertLessEqual(abs(previous),.2+1e-9)
            if result['contact_qualified']:
                qualified=True;break
        self.assertTrue(qualified);self.assertFalse(result['qualified_endpoint_hold'])
        with self.assertRaisesRegex(ValueError,'release'):jaw.request_local_hold('return')
        f.tick(o,p,stamp,NS,60.);self.assertEqual(f.phase,'CONTACT')
        f.tick(o,p,stamp+5_000_000_000,NS,60.);self.assertEqual(f.phase,'RELEASE_FORCE')
        self.assertFalse(f.return_requested)
        o.core.last_jaw_kp=14.896214896214896
        f.tick(o,p,stamp+6_400_000_000,NS,60.);self.assertEqual(f.phase,'OPENING');self.assertFalse(f.return_requested)
        self.assertEqual(o.core.gripper.control.gain.previous_age,(jaw.last_ns-o.core.gripper.start_ns)/1e9)
        self.assertEqual(o.core.gripper.control.gain.previous_kp,o.core.last_jaw_kp)
        o.core.gripper.last=dict(local_move_complete=True)
        self.assertTrue(f.tick(o,p,stamp+6_450_000_000,NS,60.));self.assertTrue(f.summary()['completed'])

    def pick_flow(self):
        _,o,p,c=self.setup_flow();c.approach_stop=False;c.lift_confirmation=None
        p.require_policy_after=lambda now:setattr(p,'policy_after_ns',now)
        p.peek=lambda now:o.last_sample
        def return_to_contact(goal,seed,state,now):
            p.setdown_seed=copy.deepcopy(seed)
            p.stage_return=SimpleNamespace(complete=False,settle_deadline_reached=False)
        p.return_to_contact=return_to_contact
        source=SimpleNamespace(prompt='Pick up the red plastic bottle.')
        f=PickBottleTask(self.modules,contact_mapping(self.modules),c,self.bundle['g'].model,self.bundle['registration'],source)
        return f,o,p,c
    def qualified_contact(self):
        f,o,p,c=self.pick_flow();mapping=contact_mapping(self.modules);start=mapping.motor_for_aperture(.09)
        driver=contact_module(self.modules['root']).BottleContact(mapping,start,self.evidence(o,NS),NS,o.session,1,
            operator_alignment_valid_s=90.)
        driver.anchor=mapping.motor_for_aperture(.065)
        jaw=ContactJaw(driver,driver.anchor,NS,o.session,1,o.last_sample['q'])
        jaw.last=dict(contact_qualified=True,feedforward_nm=-.06)
        o.last_feedback['qpos_rad'][7]=driver.anchor;o.last_feedback['qtorque_nm'][7]=-.06
        jaw.set_feedback(o.last_feedback,-.06);f.arm_reference=np.array(o.last_sample['q']);f.evidence=self.evidence(o,NS)
        f.empty_jaw=o.core.gripper;o.core.gripper=jaw;f._phase('CONTACT',NS)
        return f,o,p,c,jaw
    def test_pick_opens_before_approach_and_requires_post_open_observation(self):
        f,o,p,c=self.pick_flow();jaw=o.core.gripper
        f.tick(o,p,NS+50_000_000,NS,120.)
        self.assertEqual(f.phase,'PREOPENING');self.assertTrue(p.arm_hold_requested)
        self.assertEqual(jaw.origin['source_kind'],'task_local_move')
        self.assertAlmostEqual(jaw.path_goal[7],f.mapping.motor_for_aperture(.09))
        jaw.last=dict(local_move_complete=True)
        o.last_feedback['qpos_rad'][7]=f.mapping.motor_for_aperture(.09)
        f.tick(o,p,NS+100_000_000,NS,120.)
        self.assertEqual(f.phase,'APPROACH');self.assertFalse(p.arm_hold_requested)
        self.assertEqual(p.policy_after_ns,NS+100_000_000)
    def test_pick_reuses_existing_usable_opening_without_driving_again(self):
        f,o,p,c=self.pick_flow();o.last_feedback['qpos_rad'][7]=f.mapping.motor_for_aperture(.0883)
        f.tick(o,p,NS+50_000_000,NS,120.)
        self.assertEqual(f.phase,'APPROACH');self.assertEqual(o.core.gripper.path_starts,0)
    def test_optional_workpose_finishes_both_stable_stages_before_new_pi_observation(self):
        f,o,p,c=self.pick_flow();o.last_feedback['qpos_rad'][7]=f.mapping.motor_for_aperture(.0883)
        f.initial_arm_waypoints=[o.last_sample['q'].copy(),o.last_sample['q'].copy()]
        f.workpose_completed=False
        p.initial_or_current_reference=p.peek
        p.finish_stage_return=lambda now:setattr(p,'handoff_ns',now)
        f.tick(o,p,NS+50_000_000,NS,60.)
        self.assertEqual(f.phase,'WORKPOSE');self.assertIsNone(f.approach_start)
        p.stage_return.complete=True;o.last_sample['velocity'][0]=.001
        f.tick(o,p,NS+100_000_000,NS,60.)
        self.assertEqual(f.workpose_index,0)
        o.last_sample['velocity'][0]=0.
        f.tick(o,p,NS+150_000_000,NS,60.)
        self.assertEqual(f.workpose_index,1);self.assertEqual(f.phase,'WORKPOSE')
        self.assertFalse(p.stage_return.complete)
        p.stage_return.complete=True
        f.tick(o,p,NS+200_000_000,NS,60.)
        self.assertEqual(f.phase,'APPROACH');self.assertTrue(f.workpose_completed)
        self.assertEqual(p.policy_after_ns,NS+200_000_000)
        self.assertEqual(p.handoff_ns,p.policy_after_ns)
    def test_optional_workpose_input_failure_requests_empty_hand_return(self):
        f,o,p,c=self.pick_flow();f._phase('WORKPOSE',NS)
        p.stage_return=SimpleNamespace(complete=False,settle_deadline_reached=False)
        self.assertTrue(f.tick(o,p,NS+50_000_000,NS,60.,'input lost'))
        self.assertEqual(f.phase,'RETURN');self.assertFalse(f.summary()['completed'])
    def test_workpose_handoff_does_not_require_contact_alignment_precision(self):
        f,o,p,c=self.pick_flow();f.initial_arm_waypoints=[o.last_sample['q'].copy()]
        f.workpose_completed=False;f._phase('WORKPOSE',NS)
        p.stage_return=SimpleNamespace(complete=True,settle_deadline_reached=False)
        p.finish_stage_return=lambda now:setattr(p,'handoff_ns',now)
        for state in o.recent_feedback:state['qpos_rad'][0]-=.003
        o.last_feedback['qpos_rad'][0]-=.003
        self.assertFalse(f._stable_arm(o,p))
        # A moving measured arm still cannot hand off, even after the path ends.
        o.recent_feedback[0]['qpos_rad'][0]-=.001
        f.tick(o,p,NS+50_000_000,NS,60.);self.assertEqual(f.phase,'WORKPOSE')
        o.recent_feedback[0]['qpos_rad'][0]+=.001
        f.tick(o,p,NS+100_000_000,NS,60.)
        self.assertEqual(f.phase,'APPROACH');self.assertTrue(f.workpose_completed)
        self.assertEqual(p.policy_after_ns,NS+100_000_000)
        self.assertFalse(f._stable_arm(o,p));self.assertIsNone(c.alignment)
    def test_preshape_accepted_arrival_unloads_with_rate_bounded_move(self):
        f,o,p,c=self.pick_flow();jaw=o.core.gripper
        f._phase('PREOPENING',NS);jaw.reference=f.mapping.motor_for_aperture(.09);jaw.velocity=.0001
        o.last_feedback['qpos_rad'][7]=f.mapping.motor_for_aperture(.0883)
        jaw.last=dict(hold_metrics=dict(last_qualification=dict(passed=True)))
        f.tick(o,p,NS+50_000_000,NS,120.)
        self.assertEqual(f.phase,'PREOPEN_CAPTURE_BRAKE')
        # The existing jaw driver performs the braking; task must not zero it.
        self.assertEqual(jaw.velocity,.0001);jaw.velocity=0.
        f.tick(o,p,NS+100_000_000,NS,120.)
        self.assertEqual(f.phase,'PREOPEN_CAPTURE')
        self.assertAlmostEqual(jaw.path_start[7],f.mapping.motor_for_aperture(.09))
        self.assertAlmostEqual(jaw.path_goal[7],o.last_feedback['qpos_rad'][7])
    def test_carry_handoff_requires_qualified_contact_and_retains_original_force(self):
        f,o,p,c,jaw=self.qualified_contact();jaw.last['contact_qualified']=False
        with self.assertRaises(ValueError):CarryJaw(jaw,NS)
        jaw.last['contact_qualified']=True;carry=CarryJaw(jaw,NS)
        low,high=self.scope.guard_bounds(self.modules,self.bundle['g'].model)
        guard=self.modules['execution_core'].VectorGuard(np.r_[f.arm_reference,carry.reference],low,high,
            profile=self.modules['plan']['actuator_profile'],gripper_execution=self.modules['plan']['gripper_execution'])
        for n in range(1,12):
            stamp=NS+n*50_000_000;o.last_feedback['timestamp_ns']=stamp
            carry.set_feedback(o.last_feedback,-.06)
            moving=dict(sampled_ns=stamp,session=o.session,q=f.arm_reference+np.array([.0001*n,0,0,0,0,0,0]),velocity=np.r_[.002,np.zeros(6)])
            r=carry.step(moving,carry.reference,0.)
            self.assertTrue(r['arm_motion_authorized']);self.assertFalse(r['stationary_contact_supervisor_reused_as_moving'])
            self.assertAlmostEqual(r['feedforward_nm'],-.06);self.assertEqual(r['kp'],15.);self.assertEqual(r['kd'],.1)
            actual=np.r_[f.arm_reference,carry.reference];kp=np.r_[np.zeros(7),r['kp']];kd=np.r_[np.zeros(7),r['kd']]
            encoded=guard.encode_vector(actual,actual,np.zeros(8),kp,kd,np.r_[np.zeros(7),r['feedforward_nm']],n*.05)
            self.assertLessEqual(abs(encoded[7]['nominal']),.2+1e-9)
        self.assertTrue(r['contact_qualified'])
    def test_carry_rejects_slip_stale_feedback_and_torque(self):
        for case in ('width','stale','torque'):
            f,o,p,c,jaw=self.qualified_contact();carry=CarryJaw(jaw,NS);stamp=NS+50_000_000
            o.last_feedback['timestamp_ns']=stamp
            q=carry.reference
            if case=='width':q=f.mapping.motor_for_aperture(.069)
            if case=='stale':o.last_feedback['timestamp_ns']=stamp-101_000_000
            if case=='torque':o.last_feedback['qtorque_nm'][7]=-.351
            carry.set_feedback(o.last_feedback,-.06)
            with self.assertRaises(ValueError):carry.step(dict(sampled_ns=stamp,session=o.session),q,0.)
    def test_pick_uses_policy_lift_and_does_not_accept_tool_height_as_object_confirmation(self):
        f,o,p,c,jaw=self.qualified_contact();f.tick(o,p,NS+50_000_000,NS,120.)
        self.assertEqual(f.phase,'LIFT');self.assertIsInstance(o.core.gripper,CarryJaw)
        self.assertIn('Lift',f.source.prompt);self.assertFalse(p.arm_hold_requested)
        f._position=lambda state:f.contact_position+np.array([0.,0.,.051])
        f.tick(o,p,NS+100_000_000,NS,120.);self.assertEqual(f.phase,'BRAKE_LIFT')
        f.tick(o,p,NS+150_000_000,NS,120.);self.assertEqual(f.phase,'HOLD_LIFT')
        o.core.gripper.last['contact_qualified']=True
        f.tick(o,p,NS+200_000_000,NS,120.)
        f.tick(o,p,NS+5_200_000_000,NS,120.)
        self.assertTrue(f.lift_hold_completed);self.assertFalse(f.summary()['completed']);self.assertEqual(f.phase,'HOLD_LIFT')
        c.lift_confirmation=dict(approved=True,session=o.session,generation=1,source='operator_confirmed',
            lifted_from_table=True,held_steadily=True,observed_at_ns=NS+5_200_000_000)
        f.tick(o,p,NS+5_250_000_000,NS,120.)
        self.assertEqual(f.phase,'SETDOWN');self.assertIsNone(o.core.gripper.release_ns)
        p.stage_return.complete=True
        f.tick(o,p,NS+5_300_000_000,NS,120.)
        self.assertEqual(f.phase,'RELEASE_FORCE');self.assertIsNotNone(o.core.gripper.release_ns)
    def test_pick_input_failure_returns_contact_pose_before_releasing(self):
        f,o,p,c,jaw=self.qualified_contact();f.tick(o,p,NS+50_000_000,NS,120.)
        current=dict(q=o.last_sample['q']+.0005,velocity=np.repeat(.001,7),session=o.session)
        p.peek=lambda now:current
        f.tick(o,p,NS+100_000_000,NS,120.,'lost input')
        self.assertEqual(f.phase,'SETDOWN');self.assertIsNone(o.core.gripper.release_ns)
        np.testing.assert_array_equal(p.setdown_seed['q'],current['q'])
        np.testing.assert_array_equal(p.setdown_seed['velocity'],current['velocity'])
        self.assertFalse(f.summary()['completed']);self.assertIn('lost input',f.abort_reason)


if __name__=='__main__':unittest.main(verbosity=2)
