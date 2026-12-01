"""Geometry-driven speed control on original thresholds; no hardware I/O."""
import copy
from types import SimpleNamespace
import unittest
import numpy as np

from runtime_model_guard import geometry_velocity_limit
from scoped_references import ScopedNativeProvider
from task_configuration import load_runtime_scope
from test_task_configuration import TaskCases
import test_scoped_runtime as legacy


class GeometryVelocityCases(unittest.TestCase):
    def setUp(self):
        self.scope=SimpleNamespace(speed=np.ones(7),acceleration=np.repeat(2.,7),
            value=dict(extra_model_clearance_m=.002))
        self.coeff=np.r_[1.,np.zeros(7)]
    def limit(self,gap,v0=None,requested=None):
        return geometry_velocity_limit([('right_reserved_distance_m',gap,self.coeff)],
            np.zeros(7) if v0 is None else v0,np.repeat(.4,7) if requested is None else requested,self.scope)
    def test_far_from_boundary_keeps_requested_speed_and_original22mm(self):
        r=self.limit(1.)
        self.assertEqual(r['phase'],'NORMAL');self.assertEqual(r['speed_scale'],1.)
        self.assertAlmostEqual(r['required_clearance_m']['right_reserved_distance_m'],.022)
        np.testing.assert_allclose(r['terminal_velocity_cap'],.4)
    def test_intermediate_clearance_reduces_speed_before_hard_rejection(self):
        r=self.limit(.1)
        self.assertEqual(r['phase'],'SLOW');self.assertGreater(r['speed_scale'],0.)
        self.assertLess(r['speed_scale'],1.);self.assertGreaterEqual(r['governed_minimum_margin_m'],0.)
    def test_closer_distance_never_increases_permitted_speed(self):
        scales=[self.limit(g)['speed_scale'] for g in np.linspace(.3,.02,101)]
        self.assertTrue(all(b<=a for a,b in zip(scales,scales[1:])))
    def test_unrecoverable_forecast_demands_bounded_braking_instead_of_velocity_jump(self):
        r=self.limit(.03,v0=np.repeat(.3,7))
        self.assertEqual(r['phase'],'BRAKE');self.assertEqual(r['speed_scale'],0.)
        np.testing.assert_allclose(r['terminal_velocity_cap'],.1)
    def test_self_distance_and_right_distance_both_limit_speed(self):
        constraints=[('right_reserved_distance_m',1.,self.coeff),('self_distance_m',.08,self.coeff)]
        r=geometry_velocity_limit(constraints,np.zeros(7),np.repeat(.4,7),self.scope)
        self.assertEqual(r['limiting_key'],'self_distance_m');self.assertLess(r['speed_scale'],1.)
        self.assertAlmostEqual(r['required_clearance_m']['self_distance_m'],.004)


class GeometryProviderCases(unittest.TestCase):
    @classmethod
    def setUpClass(cls):TaskCases.setUpClass.__func__(cls)
    @classmethod
    def tearDownClass(cls):TaskCases.tearDownClass.__func__(cls)
    value=TaskCases.value
    state=legacy.ScopedCases.state
    event=legacy.ScopedCases.event
    def provider(self,governor=None):
        scope=load_runtime_scope(self.value(),self.modules)
        return ScopedNativeProvider(self.modules,self.bundle['g'].model,self.bundle['registration'],scope,
            'scoped_test',geometry_governor=governor)
    def test_full_clearance_preserves_unmodified_reference_and_source(self):
        plain=self.provider();calls=[]
        def far(proposed,state):
            calls.append(proposed['tick_ns'])
            return dict(speed_scale=1.,terminal_velocity_cap=np.abs(proposed['reference_velocity_raw']),phase='NORMAL')
        governed=self.provider(far);state=self.state();base=state['timestamp_ns']+1_000_000
        for i in range(4):
            now=base+i*50_000_000
            state.update(timestamp_ns=now-1_000_000,axis_timestamp_ns=[now-1_000_000]*8)
            event=self.event(now);event['row']=i
            for provider in [plain,governed]:provider.offer(copy.deepcopy(event))
            a=plain.sample(now,state);b=governed.sample(now,state)
            for field in ['q','velocity','acceleration']:np.testing.assert_array_equal(a[field],b[field])
            self.assertEqual(a['observation_ns'],b['observation_ns'])
            self.assertEqual(a['reference_proposal']['original_action'],b['reference_proposal']['original_action'])
        self.assertEqual(len(calls),4)
    def test_slowdown_is_committed_once_and_keeps_continuous_q_v_and_policy_action(self):
        calls=[]
        def slow(proposed,state):
            v0=np.asarray(proposed['reference_velocity_start_raw']);wanted=np.abs(proposed['reference_velocity_raw'])
            cap=np.maximum(np.maximum(0.,np.abs(v0)-self.scope.acceleration*.1),.4*wanted)
            calls.append(cap)
            return dict(speed_scale=.4,terminal_velocity_cap=cap,phase='SLOW')
        provider=self.provider(slow);state=self.state();base=state['timestamp_ns']+1_000_000;previous=None
        for i in range(3):
            now=base+i*50_000_000
            state.update(timestamp_ns=now-1_000_000,axis_timestamp_ns=[now-1_000_000]*8)
            event=self.event(now);event['row']=i;provider.offer(event)
            sample=provider.sample(now,state);ref=sample['reference_proposal']
            if previous is not None:
                q=previous['q']+previous['velocity']*.05+.5*previous['acceleration']*.05**2
                v=previous['velocity']+previous['acceleration']*.05
                np.testing.assert_allclose(sample['q'],q,atol=1e-12)
                np.testing.assert_allclose(sample['velocity'],v,atol=1e-12)
            self.assertTrue(np.all(np.abs(ref['reference_velocity_raw'])<=calls[-1]+1e-10))
            self.assertEqual(ref['original_action'],event['original_action'])
            self.assertEqual(ref['observation_ns'],event['observation_ns'])
            self.assertEqual(provider.planner.engine.last_tick,now);previous=sample
        self.assertEqual(len(calls),3)
    def test_governor_is_not_invoked_for_native_positioning_or_locally_suppressed_policy(self):
        def forbidden(*args):raise AssertionError('Local hold must not become a geometry policy solve')
        provider=self.provider(forbidden);provider.arm_hold_requested=True
        state=self.state();now=state['timestamp_ns']+1_000_000;provider.offer(self.event(now))
        sample=provider.sample(now,state)
        self.assertEqual(sample['source_kind'],'hold')
        self.assertNotIn('geometry_speed',sample['reference_proposal'])

    def test_warning_speed_zero_allows_mandatory_reverse_braking_before_j2_limit(self):
        def stop(proposal,state):return dict(speed_scale=0.,terminal_velocity_cap=np.zeros(7),phase='BRAKE')
        provider=self.provider(stop);scope=provider.scope;engine=provider.planner.engine
        engine.reference[1]=scope.upper[1]-1e-7;engine.velocity[1]=1e-5
        state=self.state();now=state['timestamp_ns']+1_000_000;provider.offer(self.event(now))
        sample=provider.sample(now,state);ref=sample['reference_proposal']
        self.assertTrue(ref['geometry_safety_override_axes'][1])
        self.assertTrue(ref['geometry_speed']['safety_override_axes'][1])
        self.assertLess(ref['reference_velocity_raw'][1],0.)
        times=np.linspace(0,.1,1001)
        positions=sample['q'][1]+sample['velocity'][1]*times+.5*sample['acceleration'][1]*times**2
        self.assertLessEqual(float(positions.max()),scope.upper[1]+1e-12)
        self.assertLessEqual(abs(sample['acceleration'][1]),scope.acceleration[1]+1e-10)
        self.assertIsNone(provider.planner.fault)

    def test_warning_cap_does_not_relax_an_empty_original_safety_interval(self):
        def stop(proposal,state):return dict(speed_scale=0.,terminal_velocity_cap=np.zeros(7),phase='BRAKE')
        provider=self.provider(stop);provider.planner.engine.reference[1]=provider.scope.upper[1]+.01
        state=self.state();now=state['timestamp_ns']+1_000_000;provider.offer(self.event(now))
        with self.assertRaises(ValueError):provider.sample(now,state)


if __name__=='__main__':unittest.main()
