"""Offline geometry-stop calculations; forbid every hardware constructor."""
import copy
import json
from pathlib import Path
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import numpy as np

from encode_only import GeometryStop
from runtime_core import FaultHoldJaw
from scoped_references import ScopedBrakeHold,accepted_brake_seed,polynomial_value
from runtime_model_guard import RuntimeModelGuard
from task_configuration import load_runtime_scope
from test_task_configuration import TaskCases
from runtime_core import RuntimeActuationCore
from runtime_fake import FakeBus,FakeLeftDevice
from runtime_fixture import reach_ready
from runtime_owner import RuntimeOwner
from runtime_services import BoundedRecorder,FakeClock


class GeometryHoldCases(unittest.TestCase):
    @classmethod
    def setUpClass(cls):TaskCases.setUpClass.__func__(cls)
    @classmethod
    def tearDownClass(cls):TaskCases.tearDownClass.__func__(cls)
    value=TaskCases.value
    task=TaskCases.task
    task_feedback_core=TaskCases.task_feedback_core

    def test_brake_reuses_accepted_curve_and_stops_without_return(self):
        scope=load_runtime_scope(self.value(),self.modules);q=scope.start[:7].copy()
        v=scope.speed*.3;v[::2]*=-1
        source=dict(q=q,velocity=v,session='hold',sampled_ns=0,
            polynomial_window=[dict(duration_s=.1,coefficients=np.c_[q,v].tolist())])
        seed=accepted_brake_seed(source,50_000_000)
        np.testing.assert_allclose(seed['q'],q+v*.05)
        brake=ScopedBrakeHold(scope,seed,{},50_000_000)
        previous=np.abs(v)
        for ns in range(50_000_000,1_000_000_001,10_000_000):
            sample=brake.sample(ns,ns)
            self.assertTrue(np.all(np.abs(sample['velocity'])<=previous+1e-12))
            self.assertTrue(np.all(sample['velocity']*v>=-1e-12))
            self.assertAlmostEqual(sum(w['duration_s'] for w in sample['polynomial_window']),.1)
            previous=np.abs(sample['velocity'])
        self.assertEqual(brake.phase,'GEOMETRY_HOLD')
        late=brake.sample(900_000_000_000,900_000_000_000)
        np.testing.assert_allclose(late['q'],seed['q']+.5*v*np.abs(v)/scope.acceleration)
        np.testing.assert_array_equal(late['velocity'],np.zeros(7))

    def test_stale_or_unreviewed_moving_seed_is_rejected(self):
        seed=dict(q=np.zeros(7),velocity=np.ones(7),session='s',sampled_ns=0)
        for ns in [-1,100_000_001,50_000_000]:
            with self.assertRaises(ValueError):accepted_brake_seed(seed,ns)

    def test_jaw_brakes_without_new_close_or_loss_of_contact_feedforward(self):
        profile=self.modules['plan']['gripper_execution'];q=(profile['open_rad']+profile['closed_rad'])/2
        accepted=dict(reference_rad=q,reference_velocity_rad_s=.01,kp=10.,kd=.5,feedforward_nm=-.1)
        jaw=FaultHoldJaw(SimpleNamespace(last_ns=0),accepted,profile)
        for i in range(1,31):
            result=jaw.step(dict(sampled_ns=i*50_000_000),q,0.)
            self.assertEqual(result['feedforward_nm'],-.1);self.assertEqual(result['kp'],10.)
        self.assertEqual(jaw.velocity,0.)
        self.assertAlmostEqual(jaw.reference,q+.01**2/(2*profile['acceleration_rad_s2']))

    def test_geometry_rejection_does_not_advance_actuator_state_or_latch_encoder(self):
        scope,core,state=self.task_feedback_core();now=core.start_ns+50_000_000
        state.update(timestamp_ns=now-1_000_000,axis_timestamp_ns=[now-1_000_000]*8,phase='RUNNING')
        sample=dict(q=scope.start[:7],velocity=np.zeros(7),source_kind='hold',session=core.session,
            sampled_ns=now,published_ns=now,scope_sha256=scope.sha256)
        jaw_clock=core.gripper.last_ns;bridge_clock=core.bridge.last_age;history=len(core.guard.history)
        with patch.object(core.model_guard,'review',side_effect=GeometryStop('geometry')):
            with self.assertRaises(GeometryStop):core.encode(sample,dict(timestamp_ns=now,feedback=state))
        self.assertEqual(core.gripper.last_ns,jaw_clock);self.assertEqual(core.bridge.last_age,bridge_clock)
        self.assertEqual(len(core.guard.history),history);self.assertIsNone(core.fault)

    def test_hold_preserves_bridge_j2_and_original_budgets(self):
        scope,core,state=self.task_feedback_core()
        core.support_ready=True;core.last_encoded=dict(persistent_gripper=dict(
            reference_rad=core.gripper.reference,reference_velocity_rad_s=0.,kp=10.,kd=.5,feedforward_nm=0.))
        bridge=core.bridge;j2=core.joint2;budget=core.guard.budget.copy();trim=bridge.trim.copy()
        core.begin_geometry_stop()
        self.assertIs(core.bridge,bridge);self.assertIs(core.joint2,j2)
        np.testing.assert_array_equal(core.guard.budget,budget);np.testing.assert_array_equal(bridge.trim,trim)
        np.testing.assert_array_equal(core.progress_axes(np.zeros(8,bool),scope.start,scope.start),np.zeros(8,bool))
        bad=copy.deepcopy(state);bad['qtorque_nm'][3]=core.guard.feedback_stop[3]+.01
        with self.assertRaisesRegex(ValueError,'torque stop'):core.check_actuator_feedback(bad,scope.start)

    def test_normal_geometry_rejects_but_stop_only_reports_same_distance(self):
        scope=load_runtime_scope(self.value(),self.modules)
        guard=RuntimeModelGuard(self.modules,self.bundle['g'],self.bundle['dynamics'],scope,np.zeros(7))
        sample=dict(q=scope.start[:7],velocity=np.zeros(7),source_kind='hold',scope_sha256=scope.sha256,
            local_reason='geometry_fault_hold')
        bounds=dict(self_distance_m=.01,pedestal_distance_m=.1,table_height_m=.2,right_reserved_distance_m=.021793078708150733)
        with patch('runtime_model_guard.tube_clearance',return_value=bounds):
            with self.assertRaises(GeometryStop):guard.review(sample,{},scope.start)
            result=guard.review(sample,{},scope.start,braking_only=True)
        self.assertIn('right_reserved_distance_m',result['stopping_clearance_violations_m'])
        self.assertTrue(result['braking_only'])

    def test_nonzero_feedforward_survives_hold_and_sdk_encoding(self):
        scope,core,state=self.task_feedback_core()
        gravity=np.zeros(8);gravity[3]=2.
        core.dynamics=SimpleNamespace(gravity=lambda q:gravity.copy())
        for i in range(1,186):
            now=core.start_ns+i*50_000_000
            state.update(timestamp_ns=now-1_000_000,axis_timestamp_ns=[now-1_000_000]*8,
                phase='RUNNING' if i<166 else 'GEOMETRY_HOLD')
            sample=dict(q=scope.start[:7],velocity=np.zeros(7),source_kind='hold',session=core.session,
                sampled_ns=now,published_ns=now,scope_sha256=scope.sha256)
            if i==166:
                before=result['packets'][3]['decoded_ff_nm'];bridge=core.bridge
                self.assertGreater(before,1.2);core.begin_geometry_stop()
            if i>=166:sample['local_reason']='geometry_fault_hold'
            result=core.encode(sample,dict(timestamp_ns=now,feedback=state))
            if i>=166:
                self.assertAlmostEqual(result['packets'][3]['decoded_ff_nm'],before)
                self.assertTrue(all(abs(p['nominal_nm'])<=b+1e-9 for p,b in zip(result['packets'],core.guard.budget)))
        self.assertIs(core.bridge,bridge)

    def test_stop_mode_rejects_new_acceleration(self):
        scope=load_runtime_scope(self.value(),self.modules)
        guard=RuntimeModelGuard(self.modules,self.bundle['g'],self.bundle['dynamics'],scope,np.zeros(7))
        q=scope.start[:7];v=scope.speed*.1;a=scope.acceleration*.1
        sample=dict(q=q,velocity=v,source_kind='hold',scope_sha256=scope.sha256,local_reason='geometry_fault_hold',
            polynomial_window=[dict(duration_s=.1,coefficients=np.c_[q,v,.5*a].tolist())])
        with self.assertRaisesRegex(ValueError,'cannot accelerate'):guard.review(sample,{},scope.start,braking_only=True)


class GeometryOwnerCases(unittest.TestCase):
    @classmethod
    def setUpClass(cls):TaskCases.setUpClass.__func__(cls)
    @classmethod
    def tearDownClass(cls):TaskCases.tearDownClass.__func__(cls)
    value=TaskCases.value

    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.root=Path(self.temp.name)
        self.scope=load_runtime_scope(self.value(),self.modules)
        self.clock=FakeClock();self.device=FakeLeftDevice(FakeBus(self.scope.start),self.clock)
        self.guard=SimpleNamespace(review=lambda *a,**kw:dict(passed=True))
        def factory(row):return RuntimeActuationCore(self.modules,self.bundle['g'].model,row,
            SimpleNamespace(gravity=lambda q:np.zeros(8)),runtime_scope=self.scope,model_guard=self.guard)
        self.owner=RuntimeOwner(device=self.device,clock=self.clock,lease_path=self.root/'owner.lock',
            recorder=BoundedRecorder(self.root/'events.jsonl'),core_factory=factory,
            preflight_review=lambda state:dict(passed=True,scope='fake_only'))
        self.owner.start();reach_ready(self.owner)
    def tearDown(self):
        if not self.owner.closed:self.owner.stop()
        self.owner.lease.release();self.temp.cleanup()

    def tick(self):
        self.clock.advance(50_000_000);result=self.owner.step();time.sleep(.001);return result
    def trigger(self):
        calls=[0]
        def review(*args,**kw):
            calls[0]+=1
            if calls[0]==1:raise GeometryStop('recorded right reserved clearance')
            return dict(passed=True)
        self.guard.review=review
        return self.tick()

    def test_geometric_rejection_keeps_owner_enabled_and_closes_policy_source(self):
        provider=SimpleNamespace(closed=False)
        provider.close=lambda:setattr(provider,'closed',True)
        provider.sample=lambda *a:self.owner.hold_sample()
        self.owner.provider=provider
        before=self.device.fake_frames;result=self.trigger()
        self.assertEqual(self.owner.phase,'GEOMETRY_HOLD');self.assertFalse(self.owner.closed)
        self.assertEqual(self.device.disable_calls,0);self.assertEqual(list(self.device.bus.enabled),[1]*8)
        self.assertEqual(self.device.fake_frames,before+8);self.assertTrue(provider.closed)
        self.assertEqual(result['reference_source_kind'],'hold');self.assertIsNotNone(self.owner.fault)
        provider.sample=lambda *a:(_ for _ in ()).throw(AssertionError('policy must not resume'))
        for _ in range(10):self.tick()
        self.assertFalse(self.owner.summary()['return_completed'])
        self.assertTrue(self.owner.summary()['geometry_hold_active'])

    def test_moving_reference_brakes_to_zero_instead_of_rejected_goal(self):
        o=self.owner;v=self.scope.speed*.1;q=np.asarray(o.last_sample['q']).copy()
        o.last_sample.update(velocity=v,polynomial_window=[dict(duration_s=.1,coefficients=np.c_[q,v].tolist())])
        self.trigger();expected=q+v*.05+.5*v*np.abs(v)/self.scope.acceleration
        self.assertEqual(o.phase,'GEOMETRY_BRAKING')
        for _ in range(8):self.tick()
        self.assertEqual(o.phase,'GEOMETRY_HOLD')
        np.testing.assert_allclose(o.last_sample['q'],expected)
        np.testing.assert_array_equal(o.last_sample['velocity'],np.zeros(7))
        self.assertEqual(self.device.disable_calls,0)

    def test_normal_stop_signals_and_original_owner_budget_do_not_release_hold(self):
        self.trigger();o=self.owner
        for reason in ['signal:SIGTERM','signal:SIGINT','user_stop']:
            o.request_stop(reason);self.tick()
            self.assertFalse(o.closed);self.assertIsNone(o.user_stop_requested)
        wall,mono=o.clock_origin;o.clock_origin=(wall-601_000_000_000,mono-601_000_000_000)
        self.tick();self.assertEqual(self.device.disable_calls,0)

    def test_release_requires_this_session_and_external_support(self):
        self.trigger();o=self.owner
        for session,supported in [('foreign',True),(o.session,False),(o.session,1)]:
            with self.assertRaises(ValueError):o.release_geometry_hold(session=session,externally_supported=supported)
        self.assertEqual(self.device.disable_calls,0)
        o.release_geometry_hold(session=o.session,externally_supported=True)
        self.assertTrue(o.closed);self.assertTrue(o.disabled_confirmed)
        self.assertFalse(o.summary()['geometry_hold_active'])

    def test_hold_feedback_failure_preserves_original_emergency_stop(self):
        self.trigger();self.device.stale=True
        with self.assertRaisesRegex(ValueError,'Feedback expired'):self.tick()
        self.assertTrue(self.owner.closed);self.assertGreater(self.device.disable_calls,0)
        self.assertEqual(list(self.device.bus.enabled),[0]*8)

    def test_non_geometry_fault_still_disables_without_entering_hold(self):
        self.guard.review=lambda *a,**k:(_ for _ in ()).throw(ValueError('Feedback torque stop'))
        with self.assertRaisesRegex(ValueError,'torque stop'):self.tick()
        self.assertTrue(self.owner.disabled_confirmed);self.assertIsNone(self.owner.geometry_stop)


class GeometryReleaseChannelCases(unittest.TestCase):
    def test_release_channel_reads_explicit_support_without_accepting_invalid_json(self):
        from grasp_task import GraspChannel
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'geometry_hold_release.json';channel=GraspChannel(tmp)
            try:
                path.write_text('{');time.sleep(.12)
                self.assertIsNone(channel.geometry_hold_release);self.assertIsNone(channel.error)
                path.write_text(json.dumps(dict(session='current',externally_supported=True)))
                deadline=time.monotonic()+1.
                while channel.geometry_hold_release is None and time.monotonic()<deadline:time.sleep(.01)
                self.assertEqual(channel.geometry_hold_release,dict(session='current',externally_supported=True))
            finally:channel.close()


if __name__=='__main__':unittest.main()
