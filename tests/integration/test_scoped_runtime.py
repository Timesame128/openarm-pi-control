from openarm_control.paths import CONFIG_ROOT
"""P1b plan identity, continuous return, generation and pre-encoding gates."""
import copy
from pathlib import Path
import unittest
import tempfile
from unittest.mock import patch
import numpy as np

from openarm_control.servo.encode_only import forbid_hardware_io
from openarm_control.servo.runtime_core import RuntimeActuationCore
from openarm_control.runtime.runtime_scope import RuntimeScope,canonical,proposed_scope
from openarm_control.motion.scoped_references import ScopedNativeProvider,ScopedReturn,polynomial_value


class ScopedCases(unittest.TestCase):
    def test_following_governor_is_plan_bound_and_excludes_joint2(self):
        old=self.scope.value
        value=proposed_scope(self.modules,old['start_raw'],seed_sha256=old['seed_sha256'],scene_sha256=old['scene_sha256'],reference_speed_deg_s=.25,following_governor=True)
        scope=RuntimeScope(value,self.modules);p=ScopedNativeProvider(self.modules,self.bundle['g'].model,self.bundle['registration'],scope,'scoped_test')
        self.assertFalse(p.planner.engine.config.following_axes[1]);self.assertAlmostEqual(p.planner.engine.config.following_pause_rad[0],.1*np.pi/180)
        value['following_governor']['pause_rad']=.2*np.pi/180;value.pop('scope_sha256');value['scope_sha256']=canonical(value)
        with self.assertRaises(ValueError):RuntimeScope(value,self.modules)
    def test_measured_following_profile_only_reduces_reference_rates(self):
        old=self.scope.value
        value=proposed_scope(self.modules,old['start_raw'],seed_sha256=old['seed_sha256'],scene_sha256=old['scene_sha256'],reference_speed_deg_s=.25,return_settle_deadline_s=10.)
        scope=RuntimeScope(value,self.modules)
        np.testing.assert_allclose(np.rad2deg(scope.speed),[.25]*7)
        np.testing.assert_allclose(np.rad2deg(scope.acceleration),[1.,.25,1.,1.,1.,1.,1.])
        np.testing.assert_array_equal(scope.wire_speed,self.scope.wire_speed)
        self.assertEqual(value['command_budget_nm'],old['command_budget_nm']);self.assertEqual(value['feedback_stop_nm'],old['feedback_stop_nm'])
        np.testing.assert_allclose(scope.upper-scope.lower,self.scope.upper-self.scope.lower)
    def test_recorded_near_boundary_reversal_cannot_overshoot_inside_the_segment(self):
        from openarm_control.motion.cartesian_reference import braking_velocity_bounds
        gap=1.2676098080366405e-6;v=4.453165329930929e-5;h=.1
        for direction in (-1,1):
            q=np.repeat(.02-gap if direction>0 else gap,7);v0=np.repeat(direction*v,7)
            lo=np.zeros(7);hi=np.repeat(.02,7);acc=np.repeat(np.deg2rad(2.),7)
            lower,upper=braking_velocity_bounds(q,v0,acc,h,lo,hi)
            v1=upper if direction>0 else lower
            t=np.linspace(0,h,4097)[:,None];dense=q+v0*t+.5*((v1-v0)/h)*t*t
            self.assertGreaterEqual(float(dense.min()),-1e-12);self.assertLessEqual(float(dense.max()),.02+1e-12)

    def test_analytic_turning_bound_covers_dense_reverse_velocity_samples(self):
        from openarm_control.motion.cartesian_reference import braking_velocity_bounds
        rng=np.random.default_rng(42);checked=0;h=.1;acc=np.repeat(np.deg2rad(2.),7)
        for direction in (-1,1):
            for _ in range(80):
                gap=float(10**rng.uniform(-7,-3));q=np.repeat(.02-gap if direction>0 else gap,7)
                speed=min(np.deg2rad(.5),float(np.sqrt(2*acc[0]*gap)*rng.uniform(.1,.95)))
                v0=np.repeat(direction*speed,7);lower,upper=braking_velocity_bounds(q,v0,acc,h,np.zeros(7),np.repeat(.02,7))
                lower=np.maximum(lower,v0-acc*h);upper=np.minimum(upper,v0+acc*h)
                if np.any(lower>upper):continue
                for fraction in (0.,.5,1.):
                    v1=lower+(upper-lower)*fraction;t=np.linspace(0,h,1025)[:,None]
                    dense=q+v0*t+.5*((v1-v0)/h)*t*t
                    self.assertGreaterEqual(float(dense.min()),-1e-11);self.assertLessEqual(float(dense.max()),.02+1e-11)
                    checked+=1
        self.assertGreater(checked,300)
    def test_extra_return_window_is_explicit_and_old_scope_identity_stays_unchanged(self):
        old=self.scope.value
        new=proposed_scope(self.modules,old['start_raw'],seed_sha256=old['seed_sha256'],scene_sha256=old['scene_sha256'],return_settle_deadline_s=10.)
        self.assertNotEqual(new['scope_sha256'],old['scope_sha256']);RuntimeScope(old,self.modules);scope=RuntimeScope(new,self.modules)
        r=ScopedReturn(scope,dict(q=scope.start[:7],velocity=np.zeros(7),session='settle'),self.state(),0)
        end=r.brake_s+r.duration_s
        r.sample(round((end+5.01)*1e9),1_800_000_000_000_000_000)
        self.assertTrue(r.complete);self.assertFalse(r.settle_deadline_reached)
        r.sample(round((end+10.01)*1e9),1_800_000_000_000_000_000);self.assertTrue(r.settle_deadline_reached)
        with self.assertRaises(ValueError):proposed_scope(self.modules,old['start_raw'],seed_sha256=old['seed_sha256'],scene_sha256=old['scene_sha256'],return_settle_deadline_s=11.)

    def test_late_j4_breakaway_waits_for_original_stability_without_false_completion(self):
        from types import SimpleNamespace
        from openarm_control.runtime.runtime_owner import RuntimeOwner
        owner=RuntimeOwner.__new__(RuntimeOwner);goal=np.zeros(8);states=[dict(qpos_rad=goal.tolist()) for _ in range(10)]
        owner.recent_feedback=states;state=states[-1]
        owner.core=SimpleNamespace(plan=dict(home_raw=goal.tolist()),arrival_ok=lambda s,rows:np.max(np.ptp([r['qpos_rad'][:7] for r in rows],axis=0))<=2*25/65535+1e-10)
        owner.return_reference=SimpleNamespace(complete=True,settle_deadline_reached=False)
        states[0]['qpos_rad'][3]=8*25/65535
        self.assertFalse(owner._return_arrived(state))
        states[0]['qpos_rad'][3]=0.;self.assertTrue(owner._return_arrived(state))
        state['qpos_rad'][3]=.0031;self.assertFalse(owner._return_arrived(state))
        owner.return_reference.settle_deadline_reached=True
        with self.assertRaisesRegex(ValueError,'not measured arrival'):owner._return_arrived(state)
        state['qpos_rad'][3]=0.;states[0]['qpos_rad'][3]=8*25/65535
        with self.assertRaisesRegex(ValueError,'stable measured arrival'):owner._return_arrived(state)
    @classmethod
    def setUpClass(cls):
        from openarm_control.runtime.bundle import load_scoped_bundle
        cls.barrier=forbid_hardware_io();cls.attempts=cls.barrier.__enter__();p=Path(__file__).parent
        cls.bundle=load_scoped_bundle(p/'baseline_manifest.json',p/'runs/p1_review_20261028_v4')
        cls.scope=cls.bundle['scope'];cls.modules=cls.bundle['modules']
    @classmethod
    def tearDownClass(cls):
        cls.barrier.__exit__(None,None,None)
        if cls.attempts:raise AssertionError(cls.attempts)
    def state(self,enabled=True):
        t=1_800_000_000_000_000_000
        return dict(timestamp_ns=t-1_000_000,axis_timestamp_ns=[t-1_000_000]*8,interface='can1',
            owner='openarm_left_runtime',session='scoped_test',generation=1 if enabled else 0,
            qpos_rad=self.scope.start.tolist(),qvel_rad_s=[0.]*8,qtorque_nm=[0.]*8,motor_status_codes=[int(enabled)]*8)
    def core(self):
        return RuntimeActuationCore(self.modules,self.bundle['g'].model,
            dict(timestamp_ns=1_800_000_000_000_000_000,feedback=self.state(False)),
            self.bundle['dynamics'],runtime_scope=self.scope,model_guard=self.bundle['guard'])
    def sample(self):
        t=1_800_000_000_050_000_000
        return dict(q=self.scope.start[:7].copy(),velocity=np.zeros(7),source_kind='hold',session='scoped_test',
            published_ns=t,sampled_ns=t,valid_until_ns=t+100_000_000,scope_sha256=self.scope.sha256)
    def event(self,now,generation=1):
        return dict(kind='action_shadow',tick_ns=now,session='scoped_test',generation=generation,sequence=1,row=0,
            observation_ns=now-100_000_000,received_ns=now-1,original_action=[.1,0.,0.,0.,0.,0.,-1.],
            native_action_scale=1.,hardware_control=False,execution_eligible=False)
    def provider(self):return ScopedNativeProvider(self.modules,self.bundle['g'].model,self.bundle['registration'],self.scope,'scoped_test')
    def test_scope_tampering_cannot_be_hidden_by_rehash(self):
        for field,value in [('wire_speed_rad_s',[1.]*8),('command_budget_nm',[9.]*8),('startup_ramp_s',1.),('hardware_approved',True)]:
            v=copy.deepcopy(self.scope.value);v[field]=value;v.pop('scope_sha256');v['scope_sha256']=canonical(v)
            with self.assertRaises(ValueError):RuntimeScope(v,self.modules)
    def test_scope_hash_detects_start_change(self):
        v=copy.deepcopy(self.scope.value);v['start_raw'][3]+=.1
        with self.assertRaisesRegex(ValueError,'hash'):RuntimeScope(v,self.modules)
    def test_new_home_is_current_seed_and_old_plan_is_preserved(self):
        old=copy.deepcopy(self.modules['plan']);core=self.core()
        np.testing.assert_array_equal(core.plan['home_raw'],self.scope.start)
        self.assertGreater(np.max(np.abs(self.scope.start-np.asarray(old['home_raw']))),.1)
        self.assertEqual(self.modules['plan'],old)
        self.assertEqual(core.plan['base_plan_sha256'],old['plan_sha256'])
        self.assertNotEqual(core.plan['plan_sha256'],old['plan_sha256'])
        check=copy.deepcopy(core.plan);digest=check.pop('plan_sha256');self.assertEqual(canonical(check),digest)
        self.assertTrue(np.all(core.guard.lower<self.scope.start));self.assertTrue(np.all(core.guard.upper>self.scope.start))
    def test_j2_speed_budget_and_zero_feedforward_contract_unchanged(self):
        core=self.core();np.testing.assert_allclose(core.guard.speed,self.scope.wire_speed)
        self.assertAlmostEqual(np.rad2deg(core.guard.speed[1]),.25)
        self.assertEqual(core.guard.budget[1],1.5);self.assertEqual(core.guard.feedback_stop[1],1.7)
        self.assertEqual(core.guard.budget[7],.2);self.assertEqual(core.gripper.m['gripper_control'],self.modules['gripper_control'])
    def test_zero_gain_preload_is_at_current_pose(self):
        core=self.core();packets=core.preload(self.state(False))
        self.assertTrue(all(p['decoded_kp']==p['decoded_kd']==0. for p in packets))
        # SDK input is placed INSIDE the selected quantization bin (.25code),
        # so compare at the real protocol resolution, not float equality.
        np.testing.assert_allclose([p['wire_requested_rad'] for p in packets],self.scope.start,atol=25/65535,rtol=0.)
    def test_readonly_generation0_and_wrong_active_generation_are_rejected(self):
        for generation in [0,2]:
            p=self.provider();s=self.state();p.offer(self.event(s['timestamp_ns']+1_000_000,generation))
            with self.assertRaisesRegex(ValueError,'generation'):p.sample(s['timestamp_ns']+1_000_000,s)
    def test_provider_forwards100ms_without_changing_original_source(self):
        p=self.provider();s=self.state();now=s['timestamp_ns']+1_000_000;e=self.event(now)
        p.offer(e);r=p.sample(now,s)
        self.assertEqual(r['observation_ns'],e['observation_ns']);self.assertEqual(r['observation_generation'],1)
        self.assertEqual(r['valid_until_ns'],now+100_000_000);self.assertEqual(r['gripper_value'],-1.)
        self.assertEqual(r['scope_sha256'],self.scope.sha256)
    def test_provider_rejects_foreign_session_and_pending_overwrite(self):
        p=self.provider();e=self.event(1_800_000_000_000_000_000);p.offer(e)
        with self.assertRaises(ValueError):p.offer(e)
        p=self.provider();e['session']='foreign';p.offer(e)
        with self.assertRaises(ValueError):p.sample(e['tick_ns'],self.state())
    def test_model_rejection_occurs_before_any_encoder_history_commit_and_latches(self):
        core=self.core();s=self.sample();state=self.state();row=dict(timestamp_ns=s['sampled_ns'],feedback=state)
        with patch.object(core.model_guard,'review',side_effect=ValueError('injected future collision')):
            with self.assertRaisesRegex(ValueError,'collision'):core.encode(s,row)
        self.assertEqual(len(core.guard.history),0)
        with self.assertRaises(RuntimeError):core.encode(s,row)
    def test_runtime_core_rejects_wrong_policy_generation_before_vector(self):
        core=self.core();s=self.sample();s.update(source_kind='action_shadow',sequence=1,row=0,
            observation_generation=2,observation_ns=s['sampled_ns']-100_000_000,gripper_value=0.)
        with self.assertRaisesRegex(ValueError,'generation'):core.encode(s,dict(timestamp_ns=s['sampled_ns'],feedback=self.state()))
        self.assertEqual(len(core.guard.history),0)
        self.assertEqual(core.gripper.fresh_rows,0)
    def return_driver(self):
        q=self.scope.start[:7].copy();q[[0,3,5]]+=np.deg2rad([.08,-.1,.08]);v=np.zeros(7);v[[0,3,5]]=np.deg2rad([.2,-.3,.2])
        return ScopedReturn(self.scope,dict(q=q,velocity=v,session='scoped_test'),self.state(),0)
    def test_return_brake_and_quintic_are_position_velocity_continuous(self):
        r=self.return_driver();eps=1e-7
        for t in [*r.stop_times,r.brake_s,r.brake_s+r.duration_s]:
            if t<=eps:continue
            before=r.sample(round((t-eps)*1e9),2_000_000_000);after=r.sample(round((t+eps)*1e9),2_000_000_000)
            self.assertLess(np.max(np.abs(after['q']-before['q'])),1e-8)
            self.assertLess(np.max(np.abs(after['velocity']-before['velocity'])),1e-7)
    def test_return_future_window_matches_independent_later_samples(self):
        r=self.return_driver()
        for elapsed in [.01,r.brake_s-.01,r.brake_s+.01,r.brake_s+r.duration_s-.05]:
            s=r.sample(round(elapsed*1e9),2_000_000_000);offset=0.
            for w in s['polynomial_window']:
                d=w['duration_s']/2;future=r.sample(round((elapsed+offset+d)*1e9),2_000_000_000)
                np.testing.assert_allclose(polynomial_value(w['coefficients'],d),future['q'],atol=1e-10)
                offset+=w['duration_s']
            self.assertAlmostEqual(offset,.1)
    def test_return_limits_and_current_start_target(self):
        r=self.return_driver()
        for elapsed in np.linspace(0,r.brake_s+r.duration_s+5.1,151):
            s=r.sample(round(elapsed*1e9),2_000_000_000)
            self.assertTrue(np.all(np.abs(s['velocity'])<=self.scope.speed+1e-9))
            self.assertTrue(np.all(np.abs(s['acceleration'])<=self.scope.acceleration+1e-9))
        self.assertTrue(r.complete);np.testing.assert_allclose(s['q'],self.scope.start[:7])
    def test_unbrakeable_return_is_rejected(self):
        seed=dict(q=self.scope.upper.copy(),velocity=self.scope.speed.copy(),session='scoped_test')
        with self.assertRaisesRegex(ValueError,'brake'):ScopedReturn(self.scope,seed,self.state(),0)
    def test_merged_braking_certificate_covers_multiple_joint_stop_times(self):
        seed=dict(q=self.scope.start[:7].copy(),velocity=self.scope.speed*np.linspace(.03,.19,7),session='scoped_test')
        r=ScopedReturn(self.scope,seed,self.state(),0);sample=r.sample(0,1_800_000_000_000_000_000)
        result=self.bundle['guard'].review(sample,dict(feedback=self.state()),self.scope.start)
        self.assertEqual(result['geometry_box_certificates'],4)
        self.assertGreater(result['polynomial_pieces'],1)
        from openarm_control.motion.geometry import tube_clearance
        for dt in np.linspace(0,.1,21):
            q=r.sample(round(dt*1e9),1_800_000_000_000_000_000)['q']
            g=self.bundle['g'];g.set_q(q,self.scope.start[7])
            exact=tube_clearance(g,self.bundle['guard'].radii,np.zeros(8))
            for k,bound in result['lower_bounds_m'].items():self.assertGreaterEqual(exact[k]+1e-9,bound)
    def test_reference_is_lower_than_wire_cap_for_compensation_headroom(self):
        self.assertAlmostEqual(np.rad2deg(self.scope.speed[0]),.5)
        self.assertAlmostEqual(np.rad2deg(self.scope.wire_speed[0]),1.)
        self.assertEqual(self.scope.value['extra_model_clearance_m'],.002)
    def test_old_native_authorization_cannot_cover_new_scope(self):
        with self.assertRaises(PermissionError):self.scope.require_native_binding({},self.scope.value['scene_sha256'])
        with self.assertRaises(PermissionError):self.scope.require_native_binding({'runtime_scope_sha256':self.scope.sha256},'0'*64)
        self.scope.require_native_binding({'runtime_scope_sha256':self.scope.sha256},self.scope.value['scene_sha256'])
    def test_in_owner_event_factory_uses_the_actual_sampling_time(self):
        p=ScopedNativeProvider(self.modules,self.bundle['g'].model,self.bundle['registration'],self.scope,'scoped_test',
            event_factory=lambda now,state:self.event(now,state['generation']))
        now=1_800_000_000_000_000_000
        sample=p.sample(now,self.state());self.assertEqual(sample['sampled_ns'],now)
        self.assertEqual(sample['buffer_event']['tick_ns'],now)
    def _planning_delay_owner(self,delay,expired):
        from openarm_control.simulation.runtime_fixture import make_owner,load_bundle,reach_ready
        from openarm_control.simulation.runtime_references import NativeFixtureProvider
        with tempfile.TemporaryDirectory() as tmp:
            bundle=load_bundle(CONFIG_ROOT/'baseline_manifest.json');owner=make_owner(Path(tmp)/'owner',bundle)
            try:
                owner.start();reach_ready(owner)
                inner=NativeFixtureProvider(bundle['modules'],bundle['model'],bundle['registration'],owner.session)
                class Delayed:
                    def sample(self,now,state):
                        sample=inner.sample(now,state)
                        if expired:sample['valid_until_ns']=now+20_000_000
                        owner.clock.advance(delay);return sample
                owner.clock.advance(50_000_000)
                if expired:
                    with self.assertRaisesRegex(ValueError,'Reference expired'):owner.step(Delayed())
                    self.assertTrue(owner.closed)
                else:
                    result=owner.step(Delayed())
                    self.assertEqual(result['timestamp_ns'],owner.last_sample['sampled_ns'])
                    self.assertEqual(owner.clock.wall_ns()-result['timestamp_ns'],delay)
            finally:
                if not owner.closed:owner.stop()
    def test_planning_elapsed_time_does_not_relabel_reference_sample(self):self._planning_delay_owner(10_000_000,False)
    def test_planning_delay_cannot_extend_the_dispatch_validity_window(self):self._planning_delay_owner(30_000_000,True)


if __name__=='__main__':unittest.main()
