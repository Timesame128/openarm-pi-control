"""New deployment contract/bridge tests; no CAN sockets, no model inference."""
from dataclasses import replace
import copy,math,tempfile,unittest,threading,json,collections
from unittest.mock import patch
from pathlib import Path
import numpy as np
from deployment_contract import DeploymentContract,CHECKPOINT,canonical_hash,policy_motion_result
from deployment_bridge import DeploymentBridge,progress_axes,reference_motion_axes
from execution_core import VectorGuard,KP,KD,BUDGET,FEEDBACK_STOP,DEG,J4_PROFILE,actuator_profile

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

    def test_j6_observed_gap_enters_bounded_trim_with_unchanged_torque_budget(self):
        from execution_core import PhysicalBridge
        actual=np.zeros(8);desired=actual.copy();desired[5]=-.511315*DEG
        axes=np.zeros(8,bool);axes[5]=True
        old=PhysicalBridge(actual,actual,np.zeros(8),np.zeros(8),8.,trim_axes=axes)
        new=DeploymentBridge(actual,actual,np.zeros(8),np.zeros(8),8.,trim_axes=axes)
        guard=VectorGuard(actual,np.repeat(-1.,8),np.repeat(1.,8))
        for age in np.arange(8.05,28.05,.05):
            old.update(desired,np.zeros(8),float(age),actual,np.zeros(8,bool))
            wire,ff=new.update(desired,np.zeros(8),float(age),actual,np.zeros(8,bool))
            encoded=guard.encode_vector(wire,actual,np.zeros(8),KP,KD,ff,float(age))
            self.assertLessEqual(abs(encoded[5]['nominal']),BUDGET[5])
        self.assertEqual(old.trim[5],0.)
        self.assertAlmostEqual(new.trim[5],-.7*DEG)
        self.assertAlmostEqual(old.trim_cap[5],.4*DEG)
    def test_same_direction_keeps_learned_friction_bias_and_reversal_releases_it(self):
        q=np.zeros(8);axes=np.zeros(8,bool);axes[5]=True
        b=DeploymentBridge(q,q,np.zeros(8),np.zeros(8),8.,trim_axes=axes);b.trim[5]=-.3*DEG
        previous=b.trim[5]
        for i in range(1,11):
            desired=q.copy();desired[5]=-i*.01*DEG
            b.update(desired,np.zeros(8),8.+i*.05,desired,axes)
            self.assertAlmostEqual(b.trim[5],previous)
        desired=q.copy();desired[5]=-.09*DEG
        b.update(desired,np.zeros(8),8.55,desired,axes)
        self.assertLess(abs(b.trim[5]),abs(previous))
    def test_independent_stiction_fixture_reaches_goal_with_same_torque_budget(self):
        from execution_core import PhysicalBridge
        def simulate(kind):
            q=np.zeros(8);desired=q.copy();desired[5]=-.511315*DEG
            axes=np.zeros(8,bool);axes[5]=True;b=kind(q,q,np.zeros(8),np.zeros(8),7.95,trim_axes=axes)
            velocity=0.;peak=0.
            for index in range(600):
                wire,ff=b.update(desired,np.zeros(8),8.+index*.05,q,np.zeros(8,bool))
                for _ in range(50):
                    drive=KP[5]*(wire[5]-q[5])-1.5*velocity+ff[5];peak=max(peak,abs(drive))
                    if abs(velocity)<1e-4 and abs(drive)<.30:velocity=0.
                    else:
                        friction=.22*math.copysign(1.,velocity if abs(velocity)>1e-5 else drive)
                        velocity+=(drive-friction)/.02*.001
                    q[5]+=velocity*.001
            return abs(q[5]-desired[5]),peak
        old_error,_=simulate(PhysicalBridge);new_error,peak=simulate(DeploymentBridge)
        self.assertGreater(old_error,.006)
        self.assertLess(new_error,.002)
        self.assertLessEqual(peak,BUDGET[5])

    def test_moving_bias_requires_measured_progress_and_never_increases_caps(self):
        def replay(speed,limited=False):
            q=np.zeros(8);axes=np.zeros(8,bool);axes[3]=True
            b=DeploymentBridge(q,q,np.zeros(8),np.zeros(8),8.,trim_axes=axes)
            for index in range(1,101):
                actual=q.copy();actual[3]=speed*index*.05*DEG
                desired=actual.copy();desired[3]+=.26532*DEG
                b.update(desired,np.zeros(8),8.+index*.05,actual,axes,np.repeat(limited,8))
            return b
        moving=replay(.20)
        self.assertGreater(moving.trim[3],.1*DEG)
        self.assertLessEqual(moving.trim[3],.4*DEG)
        self.assertEqual(replay(0.).trim[3],0.)
        self.assertEqual(replay(.20,True).trim[3],0.)
        self.assertEqual(replay(-.20).trim[3],0.)

    def test_stationary_obstruction_still_triggers_original_two_second_stop(self):
        q=np.zeros(8);desired=q.copy();desired[3]=.26532*DEG
        axes=np.zeros(8,bool);axes[3]=True
        b=DeploymentBridge(q,q,np.zeros(8),np.zeros(8),8.,trim_axes=axes)
        guard=VectorGuard(q,np.repeat(-1.,8),np.repeat(1.,8))
        encoded=[dict(nominal=0.,effort_limited=False) for _ in range(8)]
        encoded[3]['nominal']=1.38
        stopped=False
        for index in range(1,50):
            age=8.+index*.05
            target=desired.copy();target[3]+=index*.0001*DEG
            b.update(target,np.zeros(8),age,q,axes)
            try:guard.check_progress(encoded,q,target,age,axes)
            except ValueError:
                stopped=True;self.assertLessEqual(age,10.15);break
        self.assertTrue(stopped)
        self.assertEqual(b.trim[3],0.)

    def test_supervised_profile_changes_only_j4_and_legacy_default_is_preserved(self):
        budget,stop=actuator_profile(J4_PROFILE)
        self.assertEqual(budget[3],3.);self.assertEqual(stop[3],3.1)
        keep=np.arange(8)!=3
        np.testing.assert_array_equal(budget[keep],BUDGET[keep])
        np.testing.assert_array_equal(stop[keep],FEEDBACK_STOP[keep])
        q=np.zeros(8);g=VectorGuard(q,np.repeat(-1.,8),np.repeat(1.,8))
        self.assertEqual(g.budget[3],2.);self.assertEqual(g.feedback_stop[3],2.1)
        with self.assertRaises(ValueError):actuator_profile('arbitrary_override')

    def test_reviewed_sdk_profile_caps_actual_encoded_output_and_feedback_independently(self):
        q=np.zeros(8);target=q.copy();target[3]=3.5/KP[3]
        profiles=[]
        for name in ['commissioning_2nm',J4_PROFILE]:
            g=VectorGuard(q,np.repeat(-1.,8),np.repeat(1.,8),profile=name)
            encoded=g.encode_vector(target,q,q,KP,KD,q,8.)
            self.assertLessEqual(abs(encoded[3]['nominal']),g.budget[3]+1e-9)
            self.assertTrue(encoded[3]['effort_limited']);profiles.append(encoded[3]['nominal'])
        self.assertGreater(profiles[1],2.9);self.assertLessEqual(profiles[0],2.)
        state=dict(qpos_rad=q,qvel_rad_s=q,qtorque_nm=q.copy(),motor_status_codes=[1]*8)
        state['qtorque_nm'][3]=3.11
        with self.assertRaises(ValueError):g.feedback_ok(state,q)
        state['qtorque_nm'][3]=3.0;self.assertTrue(g.feedback_ok(state,q))

    def test_higher_budget_retains_135nm_two_second_progress_guard(self):
        q=np.zeros(8);desired=q.copy();desired[3]=.2*DEG
        g=VectorGuard(q,np.repeat(-1.,8),np.repeat(1.,8),profile=J4_PROFILE)
        encoded=[dict(nominal=0.,effort_limited=False) for _ in range(8)];encoded[3]['nominal']=1.4
        axes=np.zeros(8,bool);axes[3]=True
        g.check_progress(encoded,q,desired,8.,axes)
        with self.assertRaises(ValueError):g.check_progress(encoded,q,desired,10.01,axes)

    def test_continuous_resume_does_not_repeat_completed_stages(self):
        from prepare_deployment import resume_route
        source=np.zeros((4,8));source[:,3]=np.deg2rad([0,3,6,9]);source[:,5]=-source[:,3]*.8
        home=(source[1]+source[2])/2;home[3]-=.1*DEG
        knots,route,completed,fraction,distance=resume_route(source,home,source[0])
        self.assertEqual(completed,1);self.assertTrue(0<fraction<1)
        self.assertLess(distance,.1*DEG)
        np.testing.assert_array_equal(knots[1:],source[2:])
        np.testing.assert_array_equal(route[1],source[1])
        np.testing.assert_array_equal(route[-1],home)
        home[2]=2*DEG
        with self.assertRaises(ValueError):resume_route(source,home,source[0])

    def test_observed_j4_bias_survives_motion_to_hold_and_then_keeps_learning(self):
        q=np.zeros(8);axes=np.zeros(8,bool);axes[3]=True
        b=DeploymentBridge(q,q,np.zeros(8),np.zeros(8),8.,trim_axes=axes)
        b.trim[3]=.11588304600139965*DEG
        desired=q.copy();desired[3]=.2273534045342597*DEG
        b.update(desired,np.zeros(8),8.05,q,axes)
        previous=b.trim[3]
        for index in range(1,41):
            b.update(desired,np.zeros(8),8.05+index*.05,q,np.zeros(8,bool))
            self.assertGreaterEqual(b.trim[3],previous-1e-12)
        self.assertGreater(b.trim[3],previous+.03*DEG)
        self.assertLessEqual(b.trim[3],.4*DEG)

    def test_resume_avoids_redundant_short_stop_without_larger_joint_segments(self):
        from prepare_deployment import resume_route
        source=np.zeros((5,8));source[:,3]=np.deg2rad([0,3,6,9,12]);source[:,5]=-source[:,3]*.8
        home=source[2].copy();home[3]-=.75*DEG;home[5]+=.6*DEG
        knots,route,completed,_,_=resume_route(source,home,source[0])
        self.assertGreater(abs(knots[1,3]-home[3]),1.5*DEG)
        self.assertLessEqual(np.max(np.abs(np.diff(knots[:,:7],axis=0))),3*DEG+1e-12)
        np.testing.assert_array_equal(knots[-1],source[-1])
        np.testing.assert_array_equal(route[-1],home)

    def test_blocked_disk_never_blocks_control_submit_and_queue_stays_bounded(self):
        from telemetry_writer import TelemetryWriter
        entered=threading.Event();release=threading.Event()
        def blocked(_):entered.set();release.wait(2.)
        with tempfile.TemporaryDirectory() as directory:
            w=TelemetryWriter(directory,capacity=2,sink=blocked)
            try:
                w.submit({'sequence':0});self.assertTrue(entered.wait(1.))
                w.submit({'sequence':1});w.submit({'sequence':2})
                with self.assertRaisesRegex(RuntimeError,'queue full'):w.submit({'sequence':3})
            finally:release.set();w.close()

    def test_writer_drains_in_order_and_preserves_original_feedback_timestamps(self):
        from telemetry_writer import TelemetryWriter
        with tempfile.TemporaryDirectory() as directory:
            w=TelemetryWriter(directory)
            for index in range(5):w.submit(dict(sequence=index,feedback=dict(timestamp_ns=1000+index,phase='hold')))
            w.close();p=Path(directory)
            rows=[json.loads(s) for s in (p/'feedback_and_commands.jsonl').read_text().splitlines()]
            self.assertEqual([r['sequence'] for r in rows],list(range(5)))
            self.assertEqual(json.loads((p/'feedback_latest.json').read_text())['timestamp_ns'],1004)
            with self.assertRaisesRegex(RuntimeError,'closed'):w.submit({})

    def test_writer_surfaces_disk_failure_instead_of_silently_dropping_telemetry(self):
        from telemetry_writer import TelemetryWriter
        failed=threading.Event()
        def bad(_):failed.set();raise OSError('test disk failure')
        with tempfile.TemporaryDirectory() as directory:
            w=TelemetryWriter(directory,sink=bad);w.submit({});self.assertTrue(failed.wait(1.))
            with self.assertRaisesRegex(RuntimeError,'failed'):w.close()

    def test_observed_sub_resolution_tail_inside_original_tolerance_uses_hold_rule(self):
        q=np.zeros(8);desired=q.copy();goal=q.copy();axes=np.zeros(8,bool);axes[3]=True
        desired[3]=-.06301611845252099*DEG;goal[3]=desired[3]+.000012353808620574144*DEG
        moving=reference_motion_axes(goal,desired);self.assertFalse(moving[3])
        requested=progress_axes(axes,moving,desired,q);self.assertFalse(requested[3])
        guard=VectorGuard(q,np.repeat(-1.,8),np.repeat(1.,8),profile=J4_PROFILE)
        encoded=[dict(nominal=0.,effort_limited=False) for _ in range(8)];encoded[3]['nominal']=1.45
        guard.check_progress(encoded,q,desired,8.,requested);guard.check_progress(encoded,q,desired,18.,requested)

    def test_sub_resolution_tail_outside_original_endpoint_tolerance_still_stops(self):
        q=np.zeros(8);desired=q.copy();desired[3]=.2*DEG;goal=desired.copy()
        axes=np.zeros(8,bool);axes[3]=True
        requested=progress_axes(axes,reference_motion_axes(goal,desired),desired,q);self.assertTrue(requested[3])
        guard=VectorGuard(q,np.repeat(-1.,8),np.repeat(1.,8),profile=J4_PROFILE)
        encoded=[dict(nominal=0.,effort_limited=False) for _ in range(8)];encoded[3]['nominal']=1.4
        guard.check_progress(encoded,q,desired,8.,requested)
        with self.assertRaises(ValueError):guard.check_progress(encoded,q,desired,10.01,requested)

    def test_post_disable_recovery_is_explicit_and_preserves_return_prefix(self):
        from prepare_deployment import recovery_route
        old=np.zeros((3,8));old[:,3]=np.deg2rad([17,19.5,22]);old[:,5]=np.deg2rad([-11,-13,-15])
        prior=dict(staged_targets=old,initial_return_route=[np.zeros(8),old[0]])
        home=old[1].copy();home[3]-=2.2*DEG
        knots,route,index,error=recovery_route(prior,home,old[1])
        self.assertEqual(index,1);self.assertAlmostEqual(error,2.2*DEG)
        np.testing.assert_array_equal(knots[1:],old[1:]);np.testing.assert_array_equal(route[-2],old[0])
        np.testing.assert_array_equal(route[-1],home)
        home[3]=old[1,3]-3.01*DEG
        with self.assertRaises(ValueError):recovery_route(prior,home,old[1])
        with self.assertRaises(ValueError):recovery_route(prior,old[1],(old[0]+old[1])/2)

    def test_segment_start_also_requires_two_counts_before_demanding_motion(self):
        start=np.zeros(8);desired=start.copy();goal=start.copy();goal[3]=3*DEG
        desired[3]=.02*DEG
        self.assertFalse(reference_motion_axes(goal,desired,start)[3])
        desired[3]=.05*DEG
        self.assertTrue(reference_motion_axes(goal,desired,start)[3])
        self.assertFalse(reference_motion_axes(goal,goal,start)[3])

    def test_observed_j6_cap_residual_has_more_bias_room_with_same_sdk_output_limit(self):
        q=np.zeros(8);desired=q.copy();desired[5]=-.17361606812064315*DEG
        axes=np.zeros(8,bool);axes[5]=True
        b=DeploymentBridge(q,q,q,q,7.95,trim_axes=axes);b.trim[5]=-.4*DEG
        guard=VectorGuard(q,np.repeat(-1.,8),np.repeat(1.,8),profile=J4_PROFILE)
        for index in range(240):
            age=8.+index*.05
            wire,ff=b.update(desired,q,age,q,np.zeros(8,bool))
            encoded=guard.encode_vector(wire,q,q,KP,KD,ff,age)
            self.assertLessEqual(abs(encoded[5]['nominal']),.6)
            self.assertLessEqual(abs(b.trim[5]),.7*DEG+1e-12)
        self.assertAlmostEqual(b.trim[5],-.7*DEG)
        self.assertEqual(guard.budget[5],.6)
        self.assertEqual(guard.feedback_stop[5],.7)
        self.assertEqual(b.trim_cap[3],.6*DEG)

    def test_travel_leading_reference_counts_progress_in_planned_direction(self):
        for sign in (1.,-1.):
            q=np.zeros(8);axes=np.zeros(8,bool);axes[3]=True
            g=VectorGuard(q,np.repeat(-1.,8),np.repeat(1.,8),profile=J4_PROFILE)
            encoded=[dict(nominal=0.,effort_limited=False) for _ in range(8)];encoded[3]['nominal']=1.6
            direction=np.zeros(8);direction[3]=sign
            for i in range(101):
                actual=q.copy();actual[3]=sign*.12*DEG*i*.05
                desired=actual.copy();desired[3]-=sign*.09*DEG
                g.check_progress(encoded,actual,desired,8.+i*.05,axes,direction)
            self.assertEqual(g.progress_direction[3],sign)

    def test_planned_direction_still_stops_obstruction_or_opposite_motion(self):
        for sign in (1.,-1.):
            for opposite in (False,True):
                q=np.zeros(8);axes=np.zeros(8,bool);axes[3]=True
                g=VectorGuard(q,np.repeat(-1.,8),np.repeat(1.,8),profile=J4_PROFILE)
                encoded=[dict(nominal=0.,effort_limited=False) for _ in range(8)];encoded[3]['nominal']=1.4
                direction=np.zeros(8);direction[3]=sign
                stopped=False
                for i in range(60):
                    actual=q.copy();actual[3]=-sign*.1*DEG*i*.05 if opposite else 0.
                    desired=q.copy();desired[3]=sign*(.2+.1*i*.05)*DEG
                    try:g.check_progress(encoded,actual,desired,8.+i*.05,axes,direction)
                    except ValueError:
                        stopped=True;self.assertLessEqual(i*.05,2.1);break
                self.assertTrue(stopped)

    def test_hold_direction_remains_error_direction_after_travel(self):
        q=np.zeros(8);axes=np.zeros(8,bool);axes[3]=True
        g=VectorGuard(q,np.repeat(-1.,8),np.repeat(1.,8),profile=J4_PROFILE)
        encoded=[dict(nominal=0.,effort_limited=False) for _ in range(8)];encoded[3]['nominal']=1.4
        desired=q.copy();desired[3]=-.2*DEG
        g.check_progress(encoded,q,desired,8.,axes,np.zeros(8))
        self.assertEqual(g.progress_direction[3],-1.)
        with self.assertRaises(ValueError):g.check_progress(encoded,q,desired,10.01,axes,np.zeros(8))

    def test_new_35_profile_is_explicit_and_preserves_all_prior_limits(self):
        from execution_core import J4_35_PROFILE
        budget,stop=actuator_profile(J4_35_PROFILE)
        prior_budget,prior_stop=actuator_profile(J4_PROFILE)
        np.testing.assert_array_equal(np.delete(budget,3),np.delete(prior_budget,3))
        np.testing.assert_array_equal(np.delete(stop,3),np.delete(prior_stop,3))
        self.assertEqual(budget[3],3.5);self.assertEqual(stop[3],3.6)
        self.assertEqual(prior_budget[3],3.);self.assertEqual(prior_stop[3],3.1)
        self.assertEqual(actuator_profile('commissioning_2nm')[0][3],2.)
        self.assertEqual(VectorGuard(np.zeros(8),np.repeat(-1.,8),np.repeat(1.,8)).budget[3],2.)

    def test_new_35_profile_keeps_original_effort_stall_and_sdk_cap(self):
        from execution_core import J4_35_PROFILE
        q=np.zeros(8);target=q.copy();target[3]=1.*DEG
        guard=VectorGuard(q,np.repeat(-1.,8),np.repeat(1.,8),profile=J4_35_PROFILE)
        encoded=guard.encode_vector(target,q,q,KP,KD,q,8.)
        self.assertLessEqual(abs(encoded[3]['nominal']),3.5)
        axes=np.zeros(8,bool);axes[3]=True;direction=np.zeros(8);direction[3]=1.
        encoded[3]['nominal']=1.36;encoded[3]['effort_limited']=False
        guard.check_progress(encoded,q,target,8.,axes,direction)
        with self.assertRaises(ValueError):guard.check_progress(encoded,q,target,10.01,axes,direction)

    def test_independent_entry_segments_large_supported_fall_without_changing_old_recovery(self):
        from prepare_deployment import independent_entry_route,recovery_route
        original=np.zeros(8);goal=original.copy();goal[3]=35*DEG;goal[5]=-25*DEG
        home=goal.copy();home[3]=21.4*DEG;home[5]=-20.6*DEG
        prior=dict(staged_targets=[original,goal],initial_return_route=[original])
        knots,route,delta=independent_entry_route(prior,home,original)
        self.assertAlmostEqual(delta,13.6*DEG)
        self.assertLessEqual(np.max(np.abs(np.diff(knots[:,:7],axis=0))),3*DEG+1e-12)
        np.testing.assert_array_equal(knots[0],home);np.testing.assert_array_equal(knots[-1],goal)
        np.testing.assert_array_equal(route[0],original);np.testing.assert_array_equal(route[-1],home)
        with self.assertRaises(ValueError):recovery_route(prior,home,goal)

    def test_independent_entry_rejects_large_or_changed_gripper_scope(self):
        from prepare_deployment import independent_entry_route
        original=np.zeros(8);goal=original.copy();goal[3]=35*DEG
        prior=dict(staged_targets=[original,goal])
        home=goal.copy();home[3]-=15.01*DEG
        with self.assertRaises(ValueError):independent_entry_route(prior,home,original)
        home=goal.copy();home[7]=.0031
        with self.assertRaises(ValueError):independent_entry_route(prior,home,original)

    def test_separate_return_has_no_policy_replay_and_bounded_monotone_segments(self):
        from return_only import return_knots
        start=np.zeros(8);start[3]=34.7*DEG;start[5]=-24.7*DEG
        goal=np.zeros(8);goal[3]=3.8*DEG
        knots=return_knots(start,goal)
        np.testing.assert_array_equal(knots[0],start);np.testing.assert_array_equal(knots[-1],goal)
        self.assertLessEqual(np.max(np.abs(np.diff(knots[:,:7],axis=0))),3*DEG+1e-12)
        self.assertTrue(np.all(np.diff(knots[:,3])<=0));self.assertTrue(np.all(np.diff(knots[:,5])>=0))
        start[3]=45*DEG
        with self.assertRaises(ValueError):return_knots(start,goal)

    def test_stowed_return_changes_only_requested_gripper_goal(self):
        from return_only import return_goal
        prior={'return_home_raw':np.arange(8,dtype=float).tolist()};snapshot={'qpos_rad':[0.]*7+[.025]}
        plain=return_goal(prior,snapshot,False);stowed=return_goal(prior,snapshot,True)
        np.testing.assert_array_equal(plain[:7],stowed[:7]);self.assertEqual(plain[7],7.)
        self.assertEqual(stowed[7],.025);self.assertEqual(prior['return_home_raw'][7],7.)

    def test_raw_official_finger_geometry_does_not_extrapolate_aperture(self):
        from deployment_geometry import OfficialFingerBounds
        xml='<robot>'+''.join('<joint name="openarm_left_finger_joint'+str(i)+'"><limit lower="0" upper="0.7854"/></joint>' for i in (1,2))+'</robot>'
        g=OfficialFingerBounds(xml);self.assertEqual(g.check_position(.02079),.02079)
        self.assertFalse(hasattr(g,'aperture'))
        for value in (-.001,.8,float('nan')):
            with self.assertRaises(ValueError):g.check_position(value)
        with self.assertRaises(ValueError):OfficialFingerBounds(xml.replace('upper="0.7854"','upper="0.8"',1))

    def test_raw_geometry_mode_cannot_enable_policy_execution(self):
        from mission_executor import verify_plan
        p=dict(gripper_geometry_mode='official_motor_joints',return_only=False,maximum_policy_steps=1,
            source_code_sha256={},source_sha256={},source_plan_run='unused')
        p['plan_sha256']=canonical_hash(p)
        with self.assertRaises(ValueError):verify_plan(p,Path('.'))
        p.update(return_only=True,maximum_policy_steps=0);p.pop('plan_sha256');p['plan_sha256']=canonical_hash(p)
        verify_plan(p,Path('.'))

    def test_configured_wait_allows_late_arrival_then_original_stable_hold(self):
        from mission_executor import Mission,SoftReturn
        def run(deadline):
            fake=Mission.__new__(Mission);fake.plan={'stage_settle_timeout_s':deadline};fake.began=0.;fake.returning=False
            fake.samples=collections.deque(maxlen=50);clock=[0.]
            goal=np.zeros(8)
            def tick(_):
                clock[0]+=.05;q=goal.copy()
                if clock[0]<21.:q[5]=.2*DEG
                fake.state={'qpos_rad':q};fake.samples.append((clock[0],q))
            fake.tick=tick
            with patch('mission_executor.time.monotonic',side_effect=lambda:clock[0]):fake.settle(goal)
            self.assertGreaterEqual(clock[0],23.)
            self.assertLess(clock[0],30.)
            np.testing.assert_array_equal(fake.state['qpos_rad'],goal)
        with self.assertRaises(SoftReturn):run(20.)
        run(30.)

if __name__=='__main__':unittest.main(verbosity=2)

