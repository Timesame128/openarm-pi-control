"""Endpoint interface regressions: pure CPU and SDK encoding, no CAN opened."""
import copy,json,math,tempfile,time,unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
from deployment_contract import DeploymentContract,canonical_hash,policy_motion_result,verify_return_bridge
from deployment_geometry import reviewed_path,trajectory_record
from gripper_execution import (endpoint_profile,execution_profile,intent_record,verify_intent,
    bind_mapping,reference_at,validate_policy_trajectory,authorize_endpoint_mode,endpoint_stable,observer_duration_limit,verify_endpoint_scope,endpoint_trajectory_record)
from execution_core import VectorGuard,KP,KD,J4_35_PROFILE
from deployment_bridge import DeploymentBridge
from mission_executor import Mission,SoftReturn
import test_closed_loop as legacy_tests

CLOSED=.024986648355840302
OPEN=.7814526588845663
Q=25/65535


class Mapping:
    closed=CLOSED;open=OPEN
    data={'closed_motor_rad':CLOSED,'open_motor_rad':OPEN,'fixture':'explicit_test_profile'}
    def check_position(self,q):
        if not math.isfinite(q) or not CLOSED<=q<=OPEN:raise ValueError('Outside measured stroke')
        return q


class IntentTests(unittest.TestCase):
    def setUp(self):self.m=Mapping();self.p=endpoint_profile(self.m)
    def test_model_close_is_an_endpoint_not_one_tick_or_a_motor_angle(self):
        rec=intent_record(self.m,.74368658,1.004136,self.p)
        self.assertEqual(rec['intent'],'close');self.assertEqual(rec['endpoint_rad'],CLOSED)
        self.assertNotAlmostEqual(rec['endpoint_rad'],.74368658-.00125)
    def test_open_and_hold_are_explicit_and_sign_is_never_scaled(self):
        for action,expected in [(-.00001,OPEN),(-1.,OPEN),(0.,.5),(1e-6,.5),(1.,CLOSED),(1e6,CLOSED)]:
            rec=intent_record(self.m,.5,action,self.p);self.assertEqual(rec['endpoint_rad'],expected)
            verify_intent(rec,.5,expected,self.p)
    def test_repeated_close_preserves_endpoint_instead_of_rebasing_a_microstep(self):
        for reference in (.74,.7,.5,.1,CLOSED):
            self.assertEqual(intent_record(self.m,reference,1.,self.p)['endpoint_rad'],CLOSED)
    def test_measured_profile_change_is_rejected(self):
        changed=copy.deepcopy(self.p);changed['measured_profile_sha256']='0'*64
        with self.assertRaises(ValueError):bind_mapping(changed,self.m)
    def test_stowed_raw_feedback_is_not_silently_clipped_or_rezeroed(self):
        for q in (.02040894,0.,OPEN+.0001,float('nan')):
            with self.assertRaises(ValueError):intent_record(self.m,q,1.,self.p)
    def test_unknown_scope_or_unreviewed_tuning_is_rejected(self):
        for field,value in [('mode','anything'),('speed_rad_s',.026),('no_progress_s',3.),('high_effort_nm',.2),('open_rad',float('nan'))]:
            p=copy.deepcopy(self.p);p[field]=value
            with self.assertRaises(ValueError):execution_profile({'gripper_execution':p})
        self.assertIsNone(execution_profile({}))
    def test_old_authorization_cannot_enable_endpoint_mode(self):
        plan={'gripper_execution':self.p}
        for a in ({},{'gripper_endpoint_mode_authorized':True},{'gripper_endpoint_mode_authorized':True,'gripper_execution_scope_sha256':'other'}):
            with self.assertRaises(ValueError):authorize_endpoint_mode(plan,a)
        authorize_endpoint_mode(plan,{'gripper_endpoint_mode_authorized':True,'gripper_execution_scope_sha256':canonical_hash(self.p)})
        authorize_endpoint_mode({}, {})
    def test_observer_window_requires_explicit_scope_and_keeps_legacy_limit(self):
        self.assertEqual(observer_duration_limit(None),60.)
        self.assertEqual(observer_duration_limit({}),130.)
        self.assertEqual(observer_duration_limit({'gripper_execution':self.p,'policy_window_s':260.}),265.)
        with self.assertRaises(ValueError):observer_duration_limit({'gripper_execution':self.p,'policy_window_s':361.})


class ReferenceTests(unittest.TestCase):
    def setUp(self):
        self.p=endpoint_profile(Mapping());self.start=np.zeros(8);self.start[7]=.74368658
        self.goal=self.start.copy();self.goal[7]=CLOSED
        self.path=reviewed_path([self.start,self.goal],90.,gripper_execution=self.p)[0]
    def test_full_endpoint_reference_speed_acceleration_and_no_overshoot(self):
        path=self.path
        self.assertLessEqual(path['analytic_peak_velocity_rad_s'][7],.025+1e-12)
        self.assertLessEqual(path['analytic_peak_acceleration_rad_s2'][7],.05+1e-12)
        self.assertLess(path['duration_s'],90.)
        self.assertGreater(path['duration_s'],28.)
        for t,q in zip(path['times_s'],path['positions']):
            np.testing.assert_allclose(reference_at(self.start,self.goal,t,path['duration_s']),q,atol=1e-12)
        self.assertGreaterEqual(np.min(path['positions'][:,7]),CLOSED-1e-10)
        np.testing.assert_allclose(reference_at(self.start,self.goal,100.,path['duration_s']),self.goal,atol=1e-12)
    def test_owner_uses_one_persistent_reference_despite_stalled_actual_feedback(self):
        fake=Mission.__new__(Mission);fake.plan={'gripper_execution':self.p};fake.bridge=None
        fake.state={'qpos_rad':self.start.tolist()};now=[0.];sent=[]
        def tick(q,**kw):sent.append(q.copy());now[0]+=.05
        fake.tick=tick
        with patch('mission_executor.time.monotonic',side_effect=lambda:now[0]):fake.follow(self.start,self.goal)
        self.assertGreater(len(sent),500)
        self.assertGreater(sent[0][7]-sent[-1][7],.7)
        self.assertTrue(np.all(np.diff(np.asarray(sent)[:,7])<=1e-10))
        np.testing.assert_array_equal(fake.state['qpos_rad'],self.start)
    def test_soft_return_aborts_current_reference_without_background_ticks(self):
        fake=Mission.__new__(Mission);fake.plan={'gripper_execution':self.p};fake.bridge=None
        now=[0.];sent=[]
        def tick(q,**kw):
            sent.append(q.copy());now[0]+=.05
            if len(sent)==10:raise SoftReturn('operator')
        fake.tick=tick
        with patch('mission_executor.time.monotonic',side_effect=lambda:now[0]):
            with self.assertRaises(SoftReturn):fake.follow(self.start,self.goal)
        self.assertEqual(len(sent),10)
    def test_runtime_rejects_different_reference_even_after_proposal_rehash(self):
        record=trajectory_record(self.path);validate_policy_trajectory(record,self.start,self.goal,self.p)
        for field in ('positions','times_s','analytic_peak_velocity_rad_s'):
            changed=copy.deepcopy(record)
            if field=='positions':changed[field][2][7]+=.0001
            else:changed[field][2 if field=='times_s' else 7]+=.001
            with self.assertRaises(ValueError):validate_policy_trajectory(changed,self.start,self.goal,self.p)
    def test_compact_descriptor_reconstructs_same_full_temporal_reference(self):
        record=endpoint_trajectory_record(self.path)
        self.assertEqual(len(record['positions']),2)
        self.assertEqual(record['temporal_reference_samples'],len(self.path['positions']))
        self.assertLess(len(json.dumps(record)),1200)
        validate_policy_trajectory(record,self.start,self.goal,self.p)
    def test_compact_descriptor_rejects_changed_duration_or_endpoint(self):
        for field in ('duration_s','positions','temporal_reference_samples'):
            record=endpoint_trajectory_record(self.path)
            if field=='positions':record[field][-1][7]+=.0001
            else:record[field]+=.05 if field=='duration_s' else 1
            with self.assertRaises(ValueError):validate_policy_trajectory(record,self.start,self.goal,self.p)
    def scope_fixture(self):
        anchor=self.start;prior=anchor.copy();prior[3]-=.03
        plan=dict(gripper_execution=self.p,staged_targets=[prior.tolist(),anchor.tolist()],
            gripper_speed_rad_s=.025,policy_window_s=260.)
        paths={}
        for intent,endpoint in [('close',CLOSED),('open',OPEN)]:
            target=anchor.copy();target[7]=endpoint
            for name,start,goal in [(intent,anchor,target),(intent+'_return',target,prior)]:
                paths[name]=dict(start_raw=start.tolist(),goal_raw=goal.tolist(),
                    trajectory=trajectory_record(reviewed_path([start,goal],90.,gripper_execution=self.p)[0]),
                    qualification={'passed':True,'continuous':{'passed':True},'dynamics':{'passed':True}})
        plan['gripper_scope_qualification']=dict(passed=True,execution_scope_sha256=canonical_hash(self.p),
            anchor_raw=anchor.tolist(),physical_validation_complete=False,scope='central_anchor_endpoint_sweeps_and_direct_exits',paths=paths)
        return plan
    def test_scope_requires_both_endpoints_and_exits(self):
        plan=self.scope_fixture();verify_endpoint_scope(plan)
        del plan['gripper_scope_qualification']['paths']['close_return']
        with self.assertRaises(ValueError):verify_endpoint_scope(plan)
    def test_scope_rejects_different_anchor_or_changed_speed(self):
        for field in ('anchor','speed'):
            plan=self.scope_fixture()
            if field=='anchor':plan['staged_targets'][-1][7]+=.001
            else:plan['gripper_speed_rad_s']=.002
            with self.assertRaises(ValueError):verify_endpoint_scope(plan)


class OwnerEndpointTests(unittest.TestCase):
    def fixture(self,d):
        helper=legacy_tests.ClosedLoopTests();fake=helper.fixture(d);p=endpoint_profile(Mapping())
        fake.plan['gripper_execution']=p;fake.plan['stage_settle_timeout_s']=30.
        proposal=helper.proposal(fake,1);start=np.asarray(proposal['step']['start_raw']);goal=np.asarray(proposal['step']['goal_raw'])
        goal[7]=CLOSED
        proposal['step'].update(goal_raw=goal.tolist(),
            gripper_intent=intent_record(Mapping(),start[7],1.004136,p),
            trajectory=trajectory_record(reviewed_path([start,goal],90.,gripper_execution=p)[0]))
        self.sign(proposal)
        return fake,proposal,p
    def sign(self,p):p.pop('proposal_sha256',None);p['proposal_sha256']=canonical_hash(p)
    def test_real_owner_accepts_endpoint_contract_and_keeps_original_source_time(self):
        with tempfile.TemporaryDirectory() as d:
            fake,proposal,p=self.fixture(d);stamp=proposal['observation_ns']
            self.assertTrue(fake.accept(proposal)[0]);self.assertEqual(fake.calls[-1][7],CLOSED)
            self.assertEqual(fake.stats['checkpoint_actions_executed'],1)
            record=fake.stats['gripper_transactions'][0]
            self.assertEqual(record['original_observation_ns'],stamp);self.assertTrue(record['completed'])
            self.assertFalse(record['feedback_rebased'])
    def test_legacy_owner_rejects_fullstroke_even_with_a_valid_proposal_hash(self):
        with tempfile.TemporaryDirectory() as d:
            fake,proposal,p=self.fixture(d);fake.plan.pop('gripper_execution')
            with self.assertRaises(ValueError):fake.accept(proposal)
            self.assertEqual(fake.stats['checkpoint_steps_dispatched'],0)
    def test_reversed_or_microstep_goal_cannot_masquerade_as_close_endpoint(self):
        for bad in ('intent','micro','trajectory'):
            with tempfile.TemporaryDirectory() as d:
                fake,proposal,p=self.fixture(d)
                if bad=='intent':proposal['step']['gripper_intent']['model_action']=-1.
                elif bad=='micro':proposal['step']['goal_raw'][7]=.78-.00125
                else:proposal['step']['trajectory']['positions'][2][7]+=.0001
                self.sign(proposal)
                with self.assertRaises(ValueError):fake.accept(proposal)
                self.assertEqual(fake.stats['checkpoint_steps_dispatched'],0)
    def test_endpoint_mode_does_not_relax_original_600ms_source_gate(self):
        with tempfile.TemporaryDirectory() as d:
            fake,proposal,p=self.fixture(d);proposal['observation_ns']=time.time_ns()-601_000_000
            self.sign(proposal);allowed,details=fake.accept(proposal)
            self.assertFalse(allowed);self.assertIn('observation_expired',details['reasons'])
    def test_expired_transaction_or_authorization_requests_return_before_transmit(self):
        for authorization,deadline in ((20.,9.),(9.,20.)):
            fake=Mission.__new__(Mission);fake.stats={'control_vectors':1}
            fake.feedback=SimpleNamespace(latest=lambda:{})
            fake.began=0.;fake.returning=False;fake.phase='policy_motion'
            fake.gripper_profile=endpoint_profile(Mapping());fake.policy_motion_deadline=deadline
            fake.a=SimpleNamespace(authorization_data={'expires_at_unix':authorization})
            with patch('mission_executor.time.monotonic',return_value=10.),patch('mission_executor.time.time',return_value=10.):
                with self.assertRaises(SoftReturn):fake._tick(np.zeros(8))
    def test_arm_half_degree_envelope_is_not_widened_by_endpoint_mode(self):
        with tempfile.TemporaryDirectory() as d:
            fake,proposal,p=self.fixture(d);proposal['step']['goal_raw'][0]=math.radians(.501)
            self.sign(proposal)
            with self.assertRaises(ValueError):fake.accept(proposal)
    def test_actual_fullstroke_not_one_count_is_required_to_qualify(self):
        start=np.zeros(8);start[7]=.78;goal=start.copy();goal[7]=CLOSED
        barely=start.copy();barely[7]-=Q
        self.assertFalse(policy_motion_result(start,goal,start,barely)['passed'])
        self.assertTrue(policy_motion_result(start,goal,start,goal)['passed'])
    def test_return_bridge_uses_same_scope_and_full_reference_validation(self):
        with tempfile.TemporaryDirectory() as d:
            fake,proposal,p=self.fixture(d);fake.accept(proposal)
            goal=fake.policy_return_route[-2];start=fake.desired
            record=dict(scope='post_policy_direct_return',session=fake.session,plan_sha256='fixture',source_code_sha256={},
                proposal_sha256=proposal['proposal_sha256'],start_raw=start.tolist(),goal_raw=goal.tolist(),
                trajectory=trajectory_record(reviewed_path([start,goal],90.,gripper_execution=p)[0]),
                qualification={'passed':True,'continuous':{'passed':True},'dynamics':{'passed':True}})
            record['return_bridge_sha256']=canonical_hash(record)
            self.assertTrue(verify_return_bridge(record,fake.plan,fake.session,proposal['proposal_sha256'],start,goal))
            legacy=dict(fake.plan);legacy.pop('gripper_execution')
            with self.assertRaises(ValueError):verify_return_bridge(record,legacy,fake.session,proposal['proposal_sha256'],start,goal)


class GuardTests(unittest.TestCase):
    def fixture(self):
        q=np.zeros(8);q[7]=.5
        p=endpoint_profile(Mapping())
        guard=VectorGuard(q,np.r_[np.repeat(-1.,7),CLOSED],np.r_[np.repeat(1.,7),OPEN],profile=J4_35_PROFILE,gripper_execution=p)
        return q,p,guard
    def test_sdk_command_and_feedback_caps_and_gains_are_unchanged(self):
        q,p,g=self.fixture();goal=q.copy();goal[7]-=.04
        encoded=g.encode_vector(goal,q,np.zeros(8),KP,KD,np.zeros(8),.05)
        self.assertLessEqual(abs(encoded[7]['nominal']),.2+1e-10)
        self.assertEqual(g.feedback_stop[7],.35);self.assertEqual(g.budget[3],3.5)
        self.assertEqual(KP[7],30.);self.assertEqual(KD[7],.1)
        state=dict(qpos_rad=q,qvel_rad_s=np.zeros(8),qtorque_nm=np.r_[np.zeros(7),.351],motor_status_codes=[1]*8)
        with self.assertRaises(ValueError):g.feedback_ok(state,q)
    def test_high_effort_no_progress_keeps_two_second_stop_without_trim(self):
        q,p,g=self.fixture();goal=q.copy();goal[7]-=.01
        enc=[dict(nominal=0.,effort_limited=False) for _ in range(8)];enc[7]['nominal']=-.13
        g.check_progress(enc,q,goal,1.,np.zeros(8,bool))
        g.check_progress(enc,q,goal,3.,np.zeros(8,bool))
        with self.assertRaises(ValueError):g.check_progress(enc,q,goal,3.001,np.zeros(8,bool))
    def test_directed_two_count_progress_resets_stall_timer(self):
        q,p,g=self.fixture();goal=q.copy();goal[7]-=.02
        enc=[dict(nominal=0.,effort_limited=False) for _ in range(8)];enc[7]['nominal']=-.13
        for i in range(1,20):
            actual=q.copy();actual[7]-=i*2*Q
            g.check_progress(enc,actual,goal,float(i),np.zeros(8,bool))
    def test_bridge_does_not_import_failed_micro_compensation(self):
        q,p,g=self.fixture();z=np.zeros(8);b=DeploymentBridge(q,q,z,z,8.,trim_axes=np.zeros(8,bool))
        goal=q.copy();goal[7]-=.002
        wire,ff=b.update(goal,z,8.05,q,np.zeros(8,bool))
        self.assertEqual(wire[7],goal[7]);self.assertEqual(b.trim[7],0.);self.assertEqual(ff[7],0.)
    def test_endpoint_stability_checks_gripper_in_addition_to_arm(self):
        q,p,g=self.fixture();samples=np.repeat(q[None,:],20,axis=0)
        self.assertTrue(endpoint_stable(samples,p));samples[0,7]+=.003
        self.assertFalse(endpoint_stable(samples,p))


class SpatialTests(unittest.TestCase):
    def test_spatial_selection_respects_motion_bound_and_keeps_endpoints(self):
        from endpoint_path import spatial_indices
        q=np.zeros((1501,8));q[:,7]=np.linspace(OPEN,CLOSED,len(q));q[:,3]=np.linspace(.6,.603,len(q))
        radii=np.r_[np.repeat(1.,7),.2];selected=spatial_indices(q,radii,.01)
        self.assertEqual(selected[0],0);self.assertEqual(selected[-1],len(q)-1)
        self.assertLess(len(selected),300)
        self.assertLessEqual(np.max(np.sum(np.abs(np.diff(q[selected],axis=0))*radii,axis=1)),.00075+1e-12)
        self.assertLessEqual(np.max(np.abs(np.diff(q[selected],axis=0))),.01+1e-12)
    def test_coarse_path_cannot_skip_a_gap_without_a_certificate(self):
        from endpoint_path import spatial_indices
        q=np.zeros((2,8));q[-1,7]=.5
        with self.assertRaises(ValueError):spatial_indices(q,np.repeat(1.,8),.01)
    def test_weighted_certificate_uses_twice_the_bound_for_self_collision(self):
        from endpoint_path import weighted_certificate
        from types import SimpleNamespace
        q=np.zeros((2,8));q[-1,7]=.001
        minima=dict(self_distance_m=.02,pedestal_distance_m=.03,table_height_m=.2,right_reserved_distance_m=.1)
        c=weighted_certificate(q,minima,SimpleNamespace(self_clearance_m=.005,table_clearance_m=.02),np.r_[np.repeat(1.,7),.2])
        self.assertAlmostEqual(c['continuous_lower_bounds_m']['self_distance_m'],.0196)
        self.assertAlmostEqual(c['continuous_lower_bounds_m']['pedestal_distance_m'],.0298)


if __name__=='__main__':unittest.main()
