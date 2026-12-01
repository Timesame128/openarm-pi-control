"""Task/commissioning separation on the same registered robot components."""
import copy
import unittest
from unittest.mock import patch
import numpy as np

from task_configuration import validate_task,task_episode,proposed_task_scope,load_runtime_scope,task_policy_frame
from runtime_scope import canonical,DEG
from episode_contract import CONTRACT,bind_episode,check_episode_reference
from runtime_core import RuntimeActuationCore
from runtime_model_guard import RuntimeModelGuard
from scoped_references import ScopedNativeProvider
import test_scoped_runtime as legacy


class TaskCases(unittest.TestCase):
    @classmethod
    def setUpClass(cls):legacy.ScopedCases.setUpClass.__func__(cls)
    @classmethod
    def tearDownClass(cls):legacy.ScopedCases.tearDownClass.__func__(cls)
    def task(self,**kw):
        return dict(schema='pi05_task_configuration_v1',name='fixture',prompt='Approach the labelled bottle.',
            maximum_policy_s=9.,maximum_requests=64,maximum_total_s=60.,gripper_mode='hold_current',finish_behavior='return_to_start',**kw)
    def value(self):
        old=self.scope.value
        return proposed_task_scope(self.modules,self.bundle['g'].model,self.bundle['registration'],self.scope.start,
            seed_sha256=old['seed_sha256'],scene_sha256=old['scene_sha256'])
    def test_longer_than_commissioning_window_uses_same_contract_binding(self):
        t=self.task();c=task_episode(t,self.modules['plan']['gripper_execution'])
        self.assertEqual(c['maximum_policy_s'],9.)
        self.assertEqual(CONTRACT['maximum_policy_s'],6.)
        s=load_runtime_scope(self.value(),self.modules)
        self.assertIn('episode_contract',bind_episode(s.bind_plan(self.modules['plan']),c))
    def test_pick_bottle_contract_explicitly_enables_contact_and_preserves_jaw_range(self):
        from episode_contract import validate_episode
        task=self.task();task['gripper_mode']='pick_bottle'
        c=task_episode(task,self.modules['plan']['gripper_execution']);validate_episode(c)
        self.assertFalse(c['no_object_contact'])
        p=self.modules['plan']['gripper_execution']
        self.assertAlmostEqual(c['maximum_gripper_excursion_rad'],p['open_rad']-p['closed_rad'])
    def test_phase_change_requires_new_policy_observation_without_altering_raw_action(self):
        s=load_runtime_scope(self.value(),self.modules)
        provider=ScopedNativeProvider(self.modules,self.bundle['g'].model,self.bundle['registration'],s,'scoped_test')
        state=legacy.ScopedCases.state(self);state['qpos_rad']=s.start.tolist()
        now=state['timestamp_ns']+1_000_000;provider.require_policy_after(now-50_000_000)
        event=legacy.ScopedCases.event(self,now);provider.offer(event);sample=provider.sample(now,state)
        self.assertEqual(sample['source_kind'],'hold')
        self.assertEqual(provider.last_policy_event['original_action'],event['original_action'])
        now+=50_000_000;state['timestamp_ns']=now-1_000_000
        event=legacy.ScopedCases.event(self,now);event['observation_ns']=now-10_000_000
        provider.offer(event);sample=provider.sample(now,state)
        self.assertEqual(sample['source_kind'],'action_shadow')
    def test_contact_setdown_uses_analytic_return_and_peek_retains_current_stage(self):
        s=load_runtime_scope(self.value(),self.modules)
        provider=ScopedNativeProvider(self.modules,self.bundle['g'].model,self.bundle['registration'],s,'scoped_test')
        now=1_800_000_000_000_000_000;contact=s.start[:7].copy();contact[0]-=.005
        lifted=contact.copy();lifted[0]-=.01
        seed=dict(q=lifted,velocity=np.zeros(7),session='scoped_test')
        provider.return_to_contact(contact,seed,legacy.ScopedCases.state(self),now)
        end=now+round((provider.stage_return.duration_s+5.1)*1e9)
        sample=provider.sample(end,legacy.ScopedCases.state(self))
        np.testing.assert_allclose(sample['q'],contact,atol=1e-12)
        np.testing.assert_allclose(provider.peek(end)['q'],contact,atol=1e-12)
        self.assertEqual(sample['source_kind'],'hold');self.assertTrue(provider.stage_return.complete)
    def test_task_cannot_redefine_robot_output_or_speed(self):
        for key in ('torque_budget','speed','reference_envelope_rad','joint2_origin_raw','joint2_reference_anchor_raw'):
            t=self.task();t[key]=123
            with self.assertRaises(ValueError):validate_task(t)
    def test_optional_workpose_is_pick_only_and_requires_finite_seven_axis_points(self):
        t=self.task();t['initial_arm_waypoints_raw']=[self.scope.start[:7].tolist()]
        with self.assertRaises(ValueError):validate_task(t)
        t['gripper_mode']='pick_bottle';validate_task(t)
        for points in ([],[0.]*7,[[0.]*6],[[float('nan')]*7]):
            t['initial_arm_waypoints_raw']=points
            with self.assertRaises(ValueError):validate_task(t)
        t.pop('initial_arm_waypoints_raw')
        for h in (-.1,float('inf'),True):
            t['policy_surface_height_m']=h
            with self.assertRaises(ValueError):validate_task(t)
    def test_working_surface_translation_matches_state_and_preserves_native_action_axes(self):
        from active_runtime import pick_observation_encoder
        from registered_calibration import RegisteredCalibration
        from cartesian_reference import native_targets
        t=self.task();t.update(gripper_mode='pick_bottle',policy_surface_height_m=.165)
        old=self.bundle['registration'];reg=task_policy_frame(t,old);raw=self.scope.start
        np.testing.assert_array_equal(reg.world_from_base[:3,:3],old.world_from_base[:3,:3])
        np.testing.assert_array_equal(reg.tcp_to_eef,old.tcp_to_eef)
        np.testing.assert_array_equal(reg.sign,old.sign);np.testing.assert_array_equal(reg.offset,old.offset)
        baseline,_=RegisteredCalibration().state(self.bundle['g'].model,raw)
        state=pick_observation_encoder(t,self.bundle['g'].model)(raw)
        np.testing.assert_allclose(state,baseline-np.r_[0.,0.,.165,np.zeros(5)],atol=1e-12)
        pose=reg.world_from_base@self.bundle['g'].model.fk(reg.model_q(raw[:7]))@reg.tcp_to_eef
        np.testing.assert_allclose(state[:3],pose[:3,3],atol=1e-12)
        for axis in range(6):
            action=np.zeros(7);action[axis]=.1
            tcp=self.bundle['g'].model.fk(old.model_q(raw[:7]))
            a=native_targets(tcp,action,old)
            b=native_targets(tcp,action,reg)
            np.testing.assert_allclose(a['base_tcp_target'],b['base_tcp_target'],atol=1e-12)
    def test_workpose_handoff_uses_stationary_reference_without_feedback_rebase(self):
        s=load_runtime_scope(self.value(),self.modules)
        provider=ScopedNativeProvider(self.modules,self.bundle['g'].model,self.bundle['registration'],s,'scoped_test')
        now=1_800_000_000_000_000_000
        seed=provider.initial_or_current_reference(now)
        np.testing.assert_array_equal(seed['q'],s.start[:7])
        goal=s.start[:7].copy();goal[0]-=.005
        state=legacy.ScopedCases.state(self)
        provider.return_to_contact(goal,seed,state,now)
        with self.assertRaises(ValueError):provider.finish_stage_return(now)
        end=now+round((provider.stage_return.duration_s+5.1)*1e9)
        provider.sample(end,state);provider.finish_stage_return(end+50_000_000)
        provider.arm_hold_requested=True;state['timestamp_ns']=end+49_000_000
        sample=provider.sample(end+50_000_000,state)
        np.testing.assert_allclose(sample['q'],goal,atol=1e-12)
        np.testing.assert_array_equal(sample['velocity'],np.zeros(7))
        np.testing.assert_array_equal(provider.planner.engine.anchor,s.start[:7])
    def test_robot_range_is_registered_model_not_half_degree_box(self):
        s=load_runtime_scope(self.value(),self.modules)
        self.assertTrue(np.all((s.upper-s.lower)[[0,2,3,4,5,6]]>DEG))
        np.testing.assert_array_equal(s.wire_speed,self.scope.wire_speed)
        np.testing.assert_array_equal(np.delete(s.value['command_budget_nm'],[0,3]),np.delete(self.scope.value['command_budget_nm'],[0,3]))
        self.assertEqual(s.value['command_budget_nm'][0],5.);self.assertEqual(s.value['command_budget_nm'][3],6.)
    def test_j2_reuses_component_range_at_query_bound_task_start(self):
        s=load_runtime_scope(self.value(),self.modules);p=self.modules['plan']
        r=p['joint2_control']['policy_cumulative_reference_rad'];anchor=s.start[1]
        self.assertAlmostEqual(s.lower[1],anchor-r);self.assertAlmostEqual(s.upper[1],anchor+r)
        plan=s.bind_plan(p)
        self.assertEqual(plan['joint2_origin_raw'],anchor);self.assertEqual(plan['joint2_reference_anchor_raw'],anchor)
        self.assertEqual(plan['joint2_control'],p['joint2_control'])
    def shifted_j2_scope(self):
        start=self.scope.start.copy();start[1]=np.deg2rad(-.798);old=self.scope.value
        value=proposed_task_scope(self.modules,self.bundle['g'].model,self.bundle['registration'],start,
            seed_sha256=old['seed_sha256'],scene_sha256=old['scene_sha256'])
        return load_runtime_scope(value,self.modules)
    def test_shifted_j2_task_start_reaches_planner_without_changing_component_parameters(self):
        s=self.shifted_j2_scope();provider=ScopedNativeProvider(self.modules,self.bundle['g'].model,self.bundle['registration'],s,'scoped_test')
        self.assertEqual(provider.planner.engine.anchor[1],s.start[1])
        np.testing.assert_allclose([s.lower[1],s.upper[1]],s.start[1]+np.array([-1.,1.])*.25*DEG)
        np.testing.assert_array_equal(s.speed,self.value()['reference_speed_rad_s'])
        bound=s.bind_plan(self.modules['plan'])
        self.assertEqual(bound['joint2_control'],self.modules['plan']['joint2_control'])
        for key in ('command_budget_nm','feedback_stop_nm'):
            np.testing.assert_array_equal(np.delete(bound[key],[0,3]),np.delete(self.modules['plan'][key],[0,3]))
    def test_shifted_j2_actual_position_and_torque_checks_remain_active(self):
        from types import SimpleNamespace
        s=self.shifted_j2_scope();state=legacy.ScopedCases.state(self);state['qpos_rad']=s.start.tolist();state['qtorque_nm']=[0.]*8
        core=RuntimeActuationCore(self.modules,self.bundle['g'].model,dict(timestamp_ns=state['timestamp_ns']+1_000_000,feedback=state),
            SimpleNamespace(gravity=lambda q:np.zeros(8)),runtime_scope=s,model_guard=object(),
            episode_contract=task_episode(self.task(),self.modules['plan']['gripper_execution']))
        core.check_actuator_feedback(state,s.start)
        self.assertEqual(core.joint2.origin,s.start[1])
        outside=copy.deepcopy(state);outside['qpos_rad'][1]+=.501*DEG
        with self.assertRaisesRegex(ValueError,'J2 actual position'):core.check_actuator_feedback(outside,s.start)
        loaded=copy.deepcopy(state);loaded['qtorque_nm'][1]=1.701
        with self.assertRaisesRegex(ValueError,'Feedback torque stop'):core.check_actuator_feedback(loaded,s.start)
    def test_task_j2_anchor_cannot_be_changed_independently_of_recorded_start(self):
        s=self.shifted_j2_scope();value=copy.deepcopy(s.value);value['joint2_reference_anchor_raw']+=DEG
        value.pop('scope_sha256');value['scope_sha256']=canonical(value)
        with self.assertRaises(ValueError):load_runtime_scope(value,self.modules)
    def test_task_reference_uses_device_rate_cap_without_micro_throttle(self):
        s=load_runtime_scope(self.value(),self.modules)
        np.testing.assert_array_equal(s.speed,s.wire_speed[:7])
        self.assertNotIn('following_governor',s.value)
    def test_task_provider_has_no_measured_error_pause_scheduler(self):
        s=load_runtime_scope(self.value(),self.modules)
        provider=ScopedNativeProvider(self.modules,self.bundle['g'].model,self.bundle['registration'],s,'scoped_test')
        config=provider.planner.engine.config
        self.assertIsNone(config.following_pause_rad)
        self.assertIsNone(config.following_resume_rad)
        self.assertFalse(any(config.following_axes))
        np.testing.assert_array_equal(config.speed_rad_s,s.wire_speed[:7])
    def test_task_reference_has_no_feedback_following_window(self):
        s=load_runtime_scope(self.value(),self.modules)
        provider=ScopedNativeProvider(self.modules,self.bundle['g'].model,self.bundle['registration'],s,'scoped_test')
        self.assertIsNone(provider.planner.engine.config.reference_lead_rad)
        self.assertNotIn('reference_lead_rad',s.value)
        value=self.value();value['reference_lead_rad']=[DEG]*7;value.pop('scope_sha256');value['scope_sha256']=canonical(value)
        with self.assertRaises(ValueError):load_runtime_scope(value,self.modules)
    def test_task_brakes_continuously_after_feedback_moves_past_old_half_degree_bound(self):
        s=load_runtime_scope(self.value(),self.modules)
        provider=ScopedNativeProvider(self.modules,self.bundle['g'].model,self.bundle['registration'],s,'scoped_test')
        engine=provider.planner.engine;engine.reference[0]+=2.*DEG;engine.velocity[0]=.1*DEG
        state=legacy.ScopedCases.state(self);state['qpos_rad']=s.start.tolist();state['qpos_rad'][0]-=.04*DEG
        now=state['timestamp_ns']+1_000_000;event=dict(kind='hold',tick_ns=now,session='scoped_test',hardware_control=False,execution_eligible=False)
        provider.offer(event);sample=provider.sample(now,state)
        self.assertAlmostEqual(sample['q'][0],s.start[0]+2.*DEG)
        self.assertGreater(sample['q'][0]-state['qpos_rad'][0],.75*DEG)
        self.assertLessEqual(abs(sample['velocity'][0]),.1*DEG+1e-12)
    def test_task_future_segment_uses_joint_bounds_without_feedback_window(self):
        s=load_runtime_scope(self.value(),self.modules)
        provider=ScopedNativeProvider(self.modules,self.bundle['g'].model,self.bundle['registration'],s,'scoped_test')
        engine=provider.planner.engine;engine.reference[0]+=2.*DEG;engine.velocity[0]=.5*DEG
        self.assertTrue(engine.config.braking_uses_fixed_joint_bounds)
        state=legacy.ScopedCases.state(self);state['qpos_rad']=s.start.tolist();now=state['timestamp_ns']+1_000_000
        provider.offer(dict(kind='hold',tick_ns=now,session='scoped_test',hardware_control=False,execution_eligible=False))
        sample=provider.sample(now,state);proposal=sample['reference_proposal']
        self.assertGreater(proposal['continuous_max_raw'][0]-s.start[0],.75*DEG)
        self.assertLessEqual(proposal['continuous_max_raw'][0],s.upper[0])
        self.assertAlmostEqual(proposal['reference_velocity_raw'][0],.3*DEG)
        np.testing.assert_array_equal(s.lower,np.asarray(s.value['reference_lower_raw']))
    def test_task_fixed_joint_boundary_still_requires_full_braking_viability(self):
        s=load_runtime_scope(self.value(),self.modules)
        provider=ScopedNativeProvider(self.modules,self.bundle['g'].model,self.bundle['registration'],s,'scoped_test')
        engine=provider.planner.engine;engine.reference[3]=.001;engine.velocity[3]=-DEG
        state=legacy.ScopedCases.state(self);state['qpos_rad']=s.start.tolist();state['qpos_rad'][3]=.001;now=state['timestamp_ns']+1_000_000
        provider.offer(dict(kind='hold',tick_ns=now,session='scoped_test',hardware_control=False,execution_eligible=False))
        with self.assertRaisesRegex(ValueError,'cannot brake'):provider.sample(now,state)
    def test_scope_tampering_or_old_authority_cannot_change_operating_profile(self):
        v=self.value();v['wire_speed_rad_s'][0]*=2;v.pop('scope_sha256');v['scope_sha256']=canonical(v)
        with self.assertRaises(ValueError):load_runtime_scope(v,self.modules)
        s=load_runtime_scope(self.value(),self.modules)
        with self.assertRaises(PermissionError):s.require_native_binding({'runtime_scope_sha256':self.scope.sha256},s.value['scene_sha256'])
    def test_prompt_is_task_data_not_robot_scope(self):
        t=self.task();s=self.value();t['prompt']='Move to the other object.'
        validate_task(t);self.assertEqual(s,self.value())
    def task_guard(self):
        scope=load_runtime_scope(self.value(),self.modules)
        guard=RuntimeModelGuard(self.modules,self.bundle['g'],self.bundle['dynamics'],scope,
            self.bundle['previous']['historical_support_residual']['maximum_abs_torque_residual_nm'])
        sample=legacy.ScopedCases.sample(self);sample['scope_sha256']=scope.sha256
        return scope,guard,sample
    def test_scene_distance_role_is_bound_and_cannot_be_silently_rewritten(self):
        value=self.value();self.assertEqual(value['scene_distance_role'],'diagnostic_only')
        value['scene_distance_role']='motion_gate';value.pop('scope_sha256');value['scope_sha256']=canonical(value)
        with self.assertRaises(ValueError):load_runtime_scope(value,self.modules)
    def test_task_load_reserve_uses_existing_budget_and_is_bound(self):
        value=self.value();self.assertEqual(value['model_load_reserve_fraction'],1.)
        for key in ('command_budget_nm','feedback_stop_nm'):
            np.testing.assert_array_equal(np.delete(value[key],[0,3]),np.delete(self.scope.value[key],[0,3]))
        value['model_load_reserve_fraction']=1.1;value.pop('scope_sha256');value['scope_sha256']=canonical(value)
        with self.assertRaises(ValueError):load_runtime_scope(value,self.modules)
    def test_recorded_j1_reserve_shortfall_admitted_within_existing_budget(self):
        scope,guard,sample=self.task_guard()
        peak=np.array([1.0320498158039435,.36127605129588963,.07143789074944021,.3613231441818338,.007989191593953473,.08459854292591816,.08674374559650563])
        bounds={k:.1 for k in guard.minimum}
        with patch('runtime_model_guard.load_at',return_value=(None,peak)),patch('runtime_model_guard.tube_clearance',return_value=bounds):
            result=guard.review(sample,{},scope.start)
        self.assertTrue(result['passed']);self.assertAlmostEqual(result['model_reserve_limit_nm'][0],5.)
        self.assertAlmostEqual(result['model_plus_residual_nm'][0],2.5626092675736634)
        commissioning=RuntimeModelGuard(self.modules,self.bundle['g'],self.bundle['dynamics'],self.scope,guard.residual)
        old=legacy.ScopedCases.sample(self)
        with patch('runtime_model_guard.load_at',return_value=(None,peak)):
            with self.assertRaisesRegex(ValueError,'load/residual'):commissioning.review(old,{},self.scope.start)
    def test_task_reserve_keeps_total_budget_and_j2_model_limit(self):
        scope,guard,sample=self.task_guard();budget=np.asarray(scope.value['command_budget_nm'])[:7]
        for index,peak_value in [(0,budget[0]+.001),(1,.85*budget[1]+.001),(3,budget[3]+.001)]:
            peak=np.zeros(7);peak[index]=peak_value
            with patch('runtime_model_guard.load_at',return_value=(None,peak)):
                with self.assertRaisesRegex(ValueError,'load/residual'):guard.review(sample,{},scope.start)
    def test_task_model_and_sdk_share_bound_shoulder_elbow_profile(self):
        scope,guard,sample=self.task_guard();peak=np.zeros(7);peak[3]=4.6
        with patch('runtime_model_guard.load_at',return_value=(None,peak)),patch('runtime_model_guard.tube_clearance',return_value={k:.1 for k in guard.minimum}):
            result=guard.review(sample,{},scope.start)
        _,core,_=self.task_feedback_core();sdk=core.guard
        self.assertTrue(result['passed']);self.assertEqual(result['model_reserve_limit_nm'][3],sdk.budget[3])
        self.assertEqual(sdk.budget[0],5.);self.assertEqual(sdk.feedback_stop[0],5.1)
        self.assertEqual(sdk.budget[3],6.);self.assertEqual(sdk.feedback_stop[3],6.1)
    def test_j4_sdk_clears_old_saturation_and_preserves_other_seven_packet_bytes(self):
        scope,core,state=self.task_feedback_core();m=self.modules['execution_core']
        legacy=m.VectorGuard(scope.start,core.guard.lower,core.guard.upper,
            profile=self.modules['plan']['actuator_profile'],gripper_execution=self.modules['plan']['gripper_execution'])
        target=scope.start.copy();target[3]+=.05;q=scope.start.copy();zero=np.zeros(8)
        args=(target,q,zero,m.KP,m.KD,zero,0.)
        old=legacy.encode_vector(*args);new=core.guard.encode_vector(*args)
        self.assertLessEqual(old[3]['nominal'],3.5);self.assertGreater(new[3]['nominal'],3.5)
        self.assertLessEqual(new[3]['nominal'],6.);self.assertTrue(new[3]['effort_limited'])
        for i in (0,1,2,4,5,6,7):self.assertEqual(bytes(old[i]['packet'].data),bytes(new[i]['packet'].data))
        requested=np.zeros(8,bool);requested[3]=True;direction=np.zeros(8);direction[3]=1.
        core.guard.check_progress(new,q,target,0.,requested,direction)
        with self.assertRaisesRegex(ValueError,'High effort without directed progress on motor 4'):
            core.guard.check_progress(new,q,target,2.01,requested,direction)
        self.assertEqual(m.actuator_profile(self.modules['plan']['actuator_profile'])[0][3],3.5)
    def test_j4_live_feedback_stop_and_profile_binding_are_enforced(self):
        scope,core,state=self.task_feedback_core();state['qtorque_nm'][3]=6.101
        with self.assertRaisesRegex(ValueError,'Feedback torque stop'):core.check_actuator_feedback(state,scope.start)
        changed=copy.deepcopy(scope.value);changed['command_budget_nm'][3]=7.;changed.pop('scope_sha256');changed['scope_sha256']=canonical(changed)
        with self.assertRaisesRegex(ValueError,'Changed task operating profile'):load_runtime_scope(changed,self.modules)
        from task_configuration import task_actuator_profile
        m=self.modules['execution_core'];types=m.TYPES.copy();types[3]=m.oa.MotorType.DM4310
        with patch.object(m,'TYPES',types):
            with self.assertRaisesRegex(ValueError,'requires installed DM4340'):task_actuator_profile(self.modules)
    def test_analytic_j4_accepted_position_does_not_require_extra_encoder_travel(self):
        scope,core,state=self.task_feedback_core();core.analytic_stage_context=True
        q=scope.start.copy();target=q.copy();target[3]+=.0015747706780567805
        moving=np.ones(8,bool);requested=core.progress_axes(moving,target,q)
        self.assertFalse(requested[3])
        encoded=[dict(nominal=0.,effort_limited=False) for _ in range(8)];encoded[3]['nominal']=3.5609287434418953
        direction=np.zeros(8);direction[3]=1.
        for age in (0.,1.,2.1):core.guard.check_progress(encoded,q,target,age,requested,direction)
        # Same position acceptance as the existing grasp waypoint. No change
        # to the reference, SDK budget, force feedback or other requested axes.
        self.assertEqual(target[3]-q[3],.0015747706780567805)
        core.analytic_stage_context=False
        original=core.progress_axes(moving,target,q)
        np.testing.assert_array_equal(requested[[0,1,2,4,5,6,7]],original[[0,1,2,4,5,6,7]])
        self.assertTrue(original[3])
    def test_analytic_j4_outside_arrival_tolerance_retains_two_second_stall_stop(self):
        scope,core,state=self.task_feedback_core();core.analytic_stage_context=True
        q=scope.start.copy();target=q.copy();target[3]+=.0021
        requested=core.progress_axes(np.ones(8,bool),target,q);self.assertTrue(requested[3])
        encoded=[dict(nominal=0.,effort_limited=False) for _ in range(8)];encoded[3]['nominal']=3.56
        direction=np.zeros(8);direction[3]=1.
        core.guard.check_progress(encoded,q,target,0.,requested,direction)
        with self.assertRaisesRegex(ValueError,'High effort without directed progress on motor 4'):
            core.guard.check_progress(encoded,q,target,2.01,requested,direction)
    def test_historical_maximum_residual_is_task_diagnostic_with_live_feedback_stop(self):
        scope,guard,sample=self.task_guard();peak=np.zeros(7);peak[0]=1.4749820275149554
        with patch('runtime_model_guard.load_at',return_value=(None,peak)),patch('runtime_model_guard.tube_clearance',return_value={k:.1 for k in guard.minimum}):
            result=guard.review(sample,{},scope.start)
        self.assertEqual(result['historical_load_residual_role'],'diagnostic_only')
        self.assertGreater(result['model_plus_residual_nm'][0],3.)
        self.assertEqual(result['checked_model_load_nm'][0],peak[0])
        low,high=scope.guard_bounds(self.modules,self.bundle['g'].model)
        vector=self.modules['execution_core'].VectorGuard(scope.start,low,high,
            profile=self.modules['plan']['actuator_profile'],gripper_execution=self.modules['plan']['gripper_execution'])
        state=legacy.ScopedCases.state(self);state['qpos_rad']=scope.start.tolist();state['qtorque_nm']=[0.]*8
        state['qtorque_nm'][0]=3.001
        with self.assertRaisesRegex(ValueError,'Feedback torque stop'):vector.feedback_ok(state,scope.start)
        value=self.value();value['historical_load_residual_role']='enforced';value.pop('scope_sha256');value['scope_sha256']=canonical(value)
        with self.assertRaises(ValueError):load_runtime_scope(value,self.modules)
    def test_support_offset_saturates_at_existing_device_limit_with_antiwindup(self):
        from types import SimpleNamespace
        start=self.scope.start.copy();start[3]=.003;old=self.scope.value
        value=proposed_task_scope(self.modules,self.bundle['g'].model,self.bundle['registration'],start,
            seed_sha256=old['seed_sha256'],scene_sha256=old['scene_sha256'])
        scope=load_runtime_scope(value,self.modules);t=1_800_000_000_000_000_000
        state=legacy.ScopedCases.state(self);state['qpos_rad']=start.tolist();state['qtorque_nm']=[0.]*8
        core=RuntimeActuationCore(self.modules,self.bundle['g'].model,dict(timestamp_ns=t,feedback=state),
            SimpleNamespace(gravity=lambda q:np.zeros(8)),runtime_scope=scope,
            model_guard=SimpleNamespace(review=lambda *a,**k:dict(passed=True)),
            episode_contract=task_episode(self.task(),self.modules['plan']['gripper_execution']))
        sample=dict(source_kind='hold',session='scoped_test',sampled_ns=t+50_000_000,published_ns=t+50_000_000,
            scope_sha256=scope.sha256,q=start[:7],velocity=np.zeros(7))
        wire=start.copy();wire[3]=-.0003988902889152379
        with patch.object(core,'command_candidates',return_value=(wire,np.zeros(8),0.)):
            result=core.encode(sample,dict(timestamp_ns=sample['sampled_ns'],feedback=state))
        self.assertEqual(result['wire_candidate_raw'][3],wire[3])
        self.assertTrue(result['wire_envelope_saturation'][3]);self.assertTrue(core.last_limited[3])
        self.assertGreaterEqual(result['packets'][3]['decoded_position_rad'],0.)
        self.assertEqual(result['sampled_reference_raw'][3],start[3])
        self.assertEqual(core.guard.lower[3],0.);self.assertEqual(core.guard.budget[3],6.)
    def task_feedback_core(self):
        from types import SimpleNamespace
        scope=load_runtime_scope(self.value(),self.modules);t=1_800_000_000_000_000_000
        state=legacy.ScopedCases.state(self);state['qpos_rad']=scope.start.tolist();state['qtorque_nm']=[0.]*8
        core=RuntimeActuationCore(self.modules,self.bundle['g'].model,dict(timestamp_ns=t,feedback=state),
            SimpleNamespace(gravity=lambda q:np.zeros(8)),runtime_scope=scope,
            model_guard=SimpleNamespace(review=lambda *a,**k:dict(passed=True)),
            episode_contract=task_episode(self.task(),self.modules['plan']['gripper_execution']))
        return scope,core,state
    def test_static_model_gate_uses_task_profile_and_preserves_commissioning_ceiling(self):
        from types import SimpleNamespace
        t=1_800_000_000_000_000_000
        for task_mode,load,accepted in [(True,2.9829,True),(True,6.001,False),(False,2.9829,False)]:
            scope=load_runtime_scope(self.value(),self.modules) if task_mode else self.scope
            state=legacy.ScopedCases.state(self);state['qpos_rad']=scope.start.tolist();state['timestamp_ns']=t-1_000_000
            dynamics=SimpleNamespace(gravity=lambda q,load=load:np.r_[0.,0.,0.,load,0.,0.,0.,0.])
            core=RuntimeActuationCore(self.modules,self.bundle['g'].model,dict(timestamp_ns=t-50_000_000,feedback=state),dynamics,
                runtime_scope=scope,model_guard=SimpleNamespace(review=lambda *a,**k:dict(passed=True)))
            sample=dict(source_kind='hold',session='scoped_test',sampled_ns=t,published_ns=t,scope_sha256=scope.sha256,q=scope.start[:7],velocity=np.zeros(7))
            row=dict(timestamp_ns=t,feedback=state)
            if accepted:
                result=core.encode(sample,row);self.assertEqual(result['static_model_ceiling_nm'][3],6.)
            else:
                with self.assertRaisesRegex(ValueError,'bound model ceiling'):core.encode(sample,row)
    def test_task_feedback_has_no_reference_relative_angle_rejection(self):
        scope,core,state=self.task_feedback_core();desired=scope.start.copy();desired[0]+=2*DEG;desired[1]+=.006
        core.check_actuator_feedback(state,desired)
        with self.assertRaisesRegex(ValueError,'Tracking error stop'):core.guard.feedback_ok(state,desired)
    def test_task_actual_torque_and_joint_position_checks_remain(self):
        scope,core,state=self.task_feedback_core();state['qtorque_nm'][0]=core.guard.feedback_stop[0]+.001
        with self.assertRaisesRegex(ValueError,'Feedback torque stop'):core.check_actuator_feedback(state,scope.start)
        state['qtorque_nm'][0]=0.;state['qpos_rad'][3]=core.guard.lower[3]-.004
        with self.assertRaisesRegex(ValueError,'outside stage envelope'):core.check_actuator_feedback(state,scope.start)
    def test_task_support_caps_survive_cold_handoff_and_are_scope_bound(self):
        scope,core,state=self.task_feedback_core()
        self.assertAlmostEqual(core.bridge.trim_cap[0],np.deg2rad(.6))
        self.assertAlmostEqual(core.bridge.trim_cap[3],np.deg2rad(1.))
        self.assertAlmostEqual(core.bridge.trim_cap[6],np.deg2rad(.6))
        with patch.object(core.joint2,'command',return_value=(scope.start[1],0.)):
            core.command_candidates(scope.start,np.zeros(8),8.,scope.start,np.zeros(8,bool))
        self.assertAlmostEqual(core.bridge.trim_cap[0],np.deg2rad(.6))
        self.assertAlmostEqual(core.bridge.trim_cap[3],np.deg2rad(1.))
        self.assertAlmostEqual(core.bridge.trim_cap[6],np.deg2rad(.6))
        self.assertEqual(core.guard.budget[3],6.);self.assertEqual(core.guard.budget[6],.6)
        changed=copy.deepcopy(scope.value);changed['native_reference_support']['joint4_trim_cap_rad']=np.deg2rad(2.)
        changed.pop('scope_sha256');changed['scope_sha256']=canonical(changed)
        with self.assertRaisesRegex(ValueError,'Changed task operating profile'):load_runtime_scope(changed,self.modules)
    def test_bound_analytic_sample_is_not_classified_as_policy_or_local_policy_hold(self):
        scope,core,state=self.task_feedback_core();now=core.start_ns+50_000_000
        state.update(timestamp_ns=now-1_000_000,axis_timestamp_ns=[now-1_000_000]*8,phase='RUNNING')
        sample=dict(source_kind='hold',session='scoped_test',sampled_ns=now,published_ns=now,
            scope_sha256=scope.sha256,q=scope.start[:7],velocity=np.zeros(7),local_reason='bottle_return_to_contact_pose',
            buffer_event=dict(kind='hold',reason='no_unused_prediction'))
        core.encode(sample,dict(timestamp_ns=now,feedback=state))
        self.assertTrue(core.analytic_stage_context);self.assertFalse(core.local_hold_context);self.assertFalse(core.fresh_policy_context)
    def test_explicit_arm_hold_requires_prior_policy_and_reuses_arrival_acceptance(self):
        from types import SimpleNamespace
        scope,core,state=self.task_feedback_core();core.analytic_stage_context=False;core.local_hold_context=True
        core.continuous_support=SimpleNamespace(accepted_reference=False,profile=dict(local_hold_requires_prior_policy=True))
        q=scope.start.copy();target=q.copy();target[3]+=.0015
        self.assertFalse(core.reviewed_local_hold());self.assertTrue(core.progress_axes(np.ones(8,bool),target,q)[3])
        core.continuous_support.accepted_reference=True
        self.assertTrue(core.reviewed_local_hold());self.assertFalse(core.progress_axes(np.ones(8,bool),target,q)[3])
        target[3]=q[3]+.0021;self.assertTrue(core.progress_axes(np.ones(8,bool),target,q)[3])
    def test_recorded_table_shortfall_and_pedestal_distance_are_diagnostics(self):
        scope,guard,sample=self.task_guard()
        bounds=dict(self_distance_m=.01,pedestal_distance_m=-.001,table_height_m=.03597017014544561,right_reserved_distance_m=.06)
        state=legacy.ScopedCases.state(self)
        with patch('runtime_model_guard.tube_clearance',return_value=bounds):
            result=guard.review(sample,dict(feedback=state),scope.start)
        self.assertTrue(result['passed']);self.assertEqual(result['scene_distance_role'],'diagnostic_only')
        self.assertEqual(result['enforced_clearance_keys'],['self_distance_m','right_reserved_distance_m'])
        self.assertEqual(set(result['diagnostic_threshold_violations_m']),{'pedestal_distance_m','table_height_m'})
        self.assertAlmostEqual(result['diagnostic_threshold_violations_m']['table_height_m']['shortfall_m'],.00002982985455439)
    def test_scene_diagnostic_shortfall_does_not_prevent_sdk_encoding(self):
        scope,guard,sample=self.task_guard();state=legacy.ScopedCases.state(self)
        row=dict(timestamp_ns=sample['sampled_ns'],feedback=state)
        initial=dict(row,timestamp_ns=sample['sampled_ns']-50_000_000)
        core=RuntimeActuationCore(self.modules,self.bundle['g'].model,initial,self.bundle['dynamics'],
            runtime_scope=scope,model_guard=guard,episode_contract=task_episode(self.task(),self.modules['plan']['gripper_execution']))
        bounds=dict(self_distance_m=.01,pedestal_distance_m=-.001,table_height_m=.03597017014544561,right_reserved_distance_m=.06)
        with patch('runtime_model_guard.tube_clearance',return_value=bounds):result=core.encode(sample,row)
        self.assertEqual(len(result['packets']),8)
        self.assertIn('table_height_m',result['model_review']['diagnostic_threshold_violations_m'])
        self.assertIsNone(core.fault)
    def test_task_self_collision_and_right_arm_region_still_reject(self):
        for key in ('self_distance_m','right_reserved_distance_m'):
            scope,guard,sample=self.task_guard();bounds={k:.1 for k in guard.minimum};bounds[key]=0.
            with self.subTest(key=key),patch('runtime_model_guard.tube_clearance',return_value=bounds):
                with self.assertRaisesRegex(ValueError,'collision bound'):guard.review(sample,{},scope.start)
    def test_commissioning_scene_gate_remains_enforced(self):
        guard=RuntimeModelGuard(self.modules,self.bundle['g'],self.bundle['dynamics'],self.scope,
            self.bundle['previous']['historical_support_residual']['maximum_abs_torque_residual_nm'])
        for key in ('pedestal_distance_m','table_height_m'):
            bounds={k:.1 for k in guard.minimum};bounds[key]=0.
            with self.subTest(key=key),patch('runtime_model_guard.tube_clearance',return_value=bounds):
                with self.assertRaisesRegex(ValueError,'collision bound'):guard.review(legacy.ScopedCases.sample(self),{},self.scope.start)
    def test_scene_diagnostics_do_not_bypass_future_reference_speed_check(self):
        scope,guard,sample=self.task_guard();sample['velocity']=scope.speed*2
        sample['polynomial_window']=[dict(duration_s=.1,coefficients=np.c_[sample['q'],sample['velocity']].tolist())]
        with self.assertRaisesRegex(ValueError,'speed/acceleration'):guard.review(sample,{},scope.start)
    def test_duration_reserves_existing_return(self):
        for key,val in [('maximum_policy_s',float('nan')),('maximum_total_s',15.),('maximum_total_s',601.)]:
            t=self.task();t[key]=val
            with self.assertRaises(ValueError):validate_task(t)
    def test_fixed_jaw_uses_existing_driver_and_ignores_close_intent(self):
        s=load_runtime_scope(self.value(),self.modules);t=1_800_000_000_000_000_000
        state=legacy.ScopedCases.state(self,False);state['qpos_rad']=s.start.tolist()
        c=task_episode(self.task(),self.modules['plan']['gripper_execution'])
        core=RuntimeActuationCore(self.modules,self.bundle['g'].model,dict(timestamp_ns=t,feedback=state),
            self.bundle['dynamics'],runtime_scope=s,model_guard=object(),episode_contract=c)
        sample=dict(source_kind='action_shadow',session='scoped_test',sequence=1,row=0,
            observation_generation=1,observation_ns=t,sampled_ns=t+50_000_000,published_ns=t+50_000_000,
            gripper_value=1.,q=s.start[:7],velocity=np.zeros(7))
        grip=core.gripper.step(sample,float(s.start[7]),0.)
        self.assertEqual(grip['intent'],'hold');self.assertEqual(grip['reference_rad'],s.start[7])
        check_episode_reference(c,s.start,s.start)
    def test_packet_gap_uses_previous_send_not_previous_cycle_start(self):
        from runtime_owner import RuntimeOwner
        from runtime_services import FakeClock
        from types import SimpleNamespace
        owner=object.__new__(RuntimeOwner);owner.clock=FakeClock();owner.clock.advance(110_000_000)
        owner.watchdog=SimpleNamespace(health=lambda:None);owner._records_healthy=lambda:None
        owner.clock_origin=None;owner.last_tick=0;owner.last_control_dispatch_started_ns=20_000_000
        state={'timestamp_ns':owner.clock.wall_ns()}
        owner._gate(state,50_000_000)  # cycle60ms, actual packet gap90ms
        owner.clock.advance(11_000_000);state['timestamp_ns']=owner.clock.wall_ns()
        with self.assertRaisesRegex(ValueError,'Actual packet interval'):
            owner._gate(state,50_000_000)  # cycle71ms, actual packet gap101ms
    def test_polynomial_extrema_optimization_matches_original_roots(self):
        from runtime_model_guard import range_times
        rng=np.random.default_rng(31)
        for _ in range(30):
            coeff=rng.normal(size=(7,6));coeff[::2,1:]=0.
            for order in (0,1,2):
                expected={0.,.1}
                for row in coeff:
                    d=np.polynomial.polynomial.polyder(row,m=order+1)
                    for root in np.polynomial.polynomial.polyroots(d):
                        if abs(root.imag)<1e-8 and 0<root.real<.1:expected.add(float(root.real))
                np.testing.assert_allclose(range_times(coeff,.1,order),sorted(expected),atol=1e-13)
    def test_runtime_restores_gc_after_error(self):
        import gc
        from runtime_services import runtime_memory_phase
        enabled=gc.isenabled()
        @runtime_memory_phase
        def exercise():
            self.assertFalse(gc.isenabled());raise ValueError('fixture')
        with self.assertRaises(ValueError):exercise()
        self.assertEqual(gc.isenabled(),enabled)


if __name__=='__main__':unittest.main(verbosity=2)
