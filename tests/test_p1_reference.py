"""P1 forward coverage and braking-viability regression. Pure numeric, no device."""
from dataclasses import replace
import unittest
import numpy as np
from scipy.spatial.transform import Rotation

from openarm_control.motion.cartesian_reference import Registration,braking_velocity_bounds,ContinuousReference,ReferenceConfig
from openarm_control.motion.control_clock import sample_reference
from openarm_control.motion.reference import CausalReferenceCandidate,ShadowJawReference,profile


class Model:
    lower=np.repeat(-3.,7);upper=np.repeat(3.,7)
    def check_q(self,q):return np.asarray(q)
    def fk(self,q):
        t=np.eye(4);t[:3,3]=np.asarray(q)[:3];t[:3,:3]=Rotation.from_rotvec(np.asarray(q)[3:6]).as_matrix();return t
    def fk_jacobian(self,q):return self.fk(q),np.c_[np.eye(6),np.zeros(6)]


class P1ReferenceCases(unittest.TestCase):
    def setUp(self):
        self.now=1_000_000_000;self.raw=np.r_[np.zeros(7),.5]
        self.registration=Registration(np.eye(4),np.eye(4),np.ones(7),np.zeros(7))
    def feedback(self,now):return dict(session='test',interface='can1',owner='openarm_left_runtime',
        timestamp_ns=now-1_000_000,axis_timestamp_ns=[now-1_000_000]*8,qpos_rad=self.raw.tolist())
    def event(self,now,kind='action_shadow',age=100_000_000):
        return dict(kind=kind,tick_ns=now,session='test',hardware_control=False,execution_eligible=False,
            observation_ns=now-age,received_ns=now-1,original_action=[.3,.2,.1,0.,0.,0.,-1.],native_action_scale=1.,sequence=1,row=0,generation=0)
    def planner(self):return CausalReferenceCandidate(Model(),self.registration,self.raw,'test',0.,profile(1.))
    def test_next_publication_starts_at_current_old_curve_not_old_future_endpoint(self):
        p=self.planner();first=p.publish(self.event(self.now),self.feedback(self.now));later=self.now+52_000_000
        expected=sample_reference(first,later)
        second=p.publish(self.event(later),self.feedback(later))
        np.testing.assert_allclose(second['reference']['reference_start_raw'],expected['q'],atol=1e-15)
        np.testing.assert_allclose(second['reference']['reference_velocity_start_raw'],expected['velocity'],atol=1e-15)
        self.assertGreater(np.max(np.abs(np.asarray(first['reference']['reference_raw'])-expected['q'])),1e-8)
    def test_100ms_forward_coverage_survives_real_52ms_tick_jitter(self):
        p=self.planner();first=p.publish(self.event(self.now),self.feedback(self.now))
        self.assertEqual(first['end_ns']-first['start_ns'],100_000_000)
        self.assertEqual(first['reference']['reference_interval_start_ns'],self.now)
        second=p.publish(self.event(self.now+52_000_000),self.feedback(self.now+52_000_000))
        self.assertLess(second['start_ns'],first['end_ns'])
    def test_entire_forward_policy_interval_respects_configured_900ms_gate(self):
        p=self.planner();s=p.publish(self.event(self.now,age=801_000_000),self.feedback(self.now))
        self.assertEqual(s['reference']['source_kind'],'hold')
        self.assertIsNotNone(s['source_suppression_reason'])
        self.assertEqual(s['reference']['observation_ns'],self.now-801_000_000)

    def test_800ms_source_covers_the_full100ms_forward_block(self):
        p=self.planner();event=self.event(self.now,age=800_000_000)
        segment=p.publish(event,self.feedback(self.now))
        self.assertEqual(segment['reference']['source_kind'],'action_shadow')
        self.assertEqual(segment['end_ns']-event['observation_ns'],900_000_000)
    def test_clock_gap_fault_is_latched_without_rebasing(self):
        p=self.planner();p.publish(self.event(self.now),self.feedback(self.now))
        with self.assertRaises(ValueError):p.publish(self.event(self.now+101_000_000),self.feedback(self.now+101_000_000))
        with self.assertRaises(RuntimeError):p.publish(self.event(self.now+50_000_000),self.feedback(self.now+50_000_000))
    def test_feedback_expiry_is_not_relaxed(self):
        p=self.planner();f=self.feedback(self.now);f['timestamp_ns']=self.now-101_000_000
        with self.assertRaisesRegex(ValueError,'Feedback expired'):p.publish(self.event(self.now),f)
    def test_joint2_speed_and_cumulative_scope_are_kept_in_faster_diagnostic_profiles(self):
        for speed in [.25,1.,3.]:
            cfg=profile(speed);cfg.validate()
            self.assertAlmostEqual(np.rad2deg(cfg.speed_rad_s[1]),.25)
            self.assertAlmostEqual(np.rad2deg(cfg.cumulative_rad[1]),.25)
            self.assertEqual(cfg.feedback_max_age_s,.1)
    def test_horizon_cannot_relax_original_100ms(self):
        engine=ContinuousReference(Model(),self.registration,self.raw,session='test')
        with self.assertRaisesRegex(ValueError,'horizon'):engine.step(self.event(self.now),self.feedback(self.now),self.now,forward_horizon_s=.101)
    def test_upper_boundary_braking_is_possible_after_returned_velocity(self):
        q=np.repeat(.994,7);v=np.repeat(.1,7);a=np.ones(7);low=np.zeros(7);high=np.ones(7)
        lo,hi=braking_velocity_bounds(q,v,a,.1,low,high)
        end=q+.05*(v+hi)
        self.assertTrue(np.all(end+np.maximum(hi,0)**2/2<=high+1e-12))
    def test_lower_boundary_is_symmetric(self):
        q=np.repeat(.006,7);v=np.repeat(-.1,7)
        lo,hi=braking_velocity_bounds(q,v,np.ones(7),.1,np.zeros(7),np.ones(7))
        end=q+.05*(v+lo)
        self.assertTrue(np.all(end-np.minimum(lo,0)**2/2>=-1e-12))
    def test_already_unbrakeable_state_rejected(self):
        with self.assertRaisesRegex(ValueError,'cannot brake'):
            braking_velocity_bounds(np.repeat(.999,7),np.repeat(.1,7),np.ones(7),.1,np.zeros(7),np.ones(7))
    def test_random_feasible_bounds_have_brakeable_endpoints(self):
        rng=np.random.default_rng(7)
        for _ in range(80):
            q=rng.uniform(.1,.9,7);v=rng.uniform(-.1,.1,7);a=rng.uniform(.2,2.,7);dt=rng.uniform(.05,.1)
            lo,hi=braking_velocity_bounds(q,v,a,dt,np.zeros(7),np.ones(7))
            for end_v in [lo,hi]:
                end=q+.5*(v+end_v)*dt
                self.assertTrue(np.all(end+np.maximum(end_v,0)**2/(2*a)<=1+1e-10))
                self.assertTrue(np.all(end-np.minimum(end_v,0)**2/(2*a)>=-1e-10))


class P1JawCases(unittest.TestCase):
    def event(self,t,value=None):
        return dict(kind='hold' if value is None else 'action_shadow',tick_ns=t,session='recorded',
            sequence=t//50_000_000,row=0,generation=0,observation_ns=t-100_000_000,
            original_action=[0.,0.,0.,0.,0.,0.,value or 0.])
    def test_readonly_source_identity_is_preserved_not_promoted(self):
        jaw=ShadowJawReference(.7,.025,.78145);s=jaw.publish(self.event(1_000_000_000,1.))
        self.assertEqual(s['original_source']['generation'],0)
        self.assertEqual(s['intent'],'close')
        self.assertIn('not_live_executor',s['scope'])
    def test_reversal_is_continuous_in_position_and_velocity(self):
        jaw=ShadowJawReference(.7,.025,.78145);old=jaw.publish(self.event(1_000_000_000,1.))
        s=jaw.publish(self.event(1_050_000_000,-1.))
        self.assertAlmostEqual(s['q0'],old['q0']+old['v0']*.05+.5*old['acceleration']*.05**2)
        self.assertAlmostEqual(s['v0'],old['v0']+old['acceleration']*.05)
        self.assertEqual(s['intent'],'open')
    def test_missing_prediction_preserves_local_endpoint_goal(self):
        jaw=ShadowJawReference(.7,.025,.78145);jaw.publish(self.event(1_000_000_000,1.))
        s=jaw.publish(self.event(1_050_000_000))
        self.assertEqual(s['intent'],'close');self.assertEqual(s['goal'],.025)
    def test_full_synthetic_sign_changes_obey_empty_jaw_limits(self):
        jaw=ShadowJawReference(.77,.025,.78145)
        for i in range(900):
            value=1. if i<650 else -1.
            s=jaw.publish(self.event(1_000_000_000+i*50_000_000,value))
            for dt in (0.,.05,.1):
                q=s['q0']+s['v0']*dt+.5*s['acceleration']*dt*dt
                self.assertGreaterEqual(q,.025-1e-10);self.assertLessEqual(q,.78145+1e-10)
                self.assertLessEqual(abs(s['v0']+s['acceleration']*dt),.025+1e-10)
            self.assertLessEqual(abs(s['acceleration']),.05+1e-10)


if __name__=='__main__':unittest.main()
