"""Demand-driven capture and bounded local-servo continuation, fake I/O only."""
import copy,queue,tempfile,threading,time,unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
from active_policy import ActivePolicyPipeline
from continuous_support import ContinuousSupport,PROFILE,LEGACY_PROFILE
from encode_only import forbid_hardware_io,frozen_components
from runtime_core import RuntimeActuationCore
from runtime_scope import proposed_scope,RuntimeScope,canonical


class DemandCases(unittest.TestCase):
    def pipe(self):
        p=ActivePolicyPipeline.__new__(ActivePolicyPipeline)
        p.stop=threading.Event();p.capture_requested=threading.Event();p.observations=queue.Queue(1);p.published=0;p._record=lambda *a:None
        return p
    def start_producer(self,p):
        t=threading.Thread(target=p._produce);t.start()
        self.addCleanup(lambda:(p.stop.set(),t.join(1.)))
        return t
    def observation(self):
        return SimpleNamespace(identity=lambda:dict(sequence=7,observation_ns=123),payload_sha256='a'*64,input_path=Path('saved.npz'),created_ns=145,source_mode='synthetic_protocol_fixture',generation=1)
    def test_no_periodic_capture_while_no_request_is_ready(self):
        p=self.pipe();calls=[];p.source=SimpleNamespace(publish_once=lambda:calls.append(1))
        self.start_producer(p);time.sleep(.04);self.assertEqual(calls,[])
    def test_one_demand_publishes_one_unchanged_snapshot_then_parks(self):
        p=self.pipe();ob=self.observation();calls=[]
        p.source=SimpleNamespace(publish_once=lambda:(calls.append(1),ob)[1])
        self.start_producer(p);p.capture_requested.set();result=p.observations.get(timeout=1.)
        self.assertIs(result,ob);time.sleep(.04);self.assertEqual(calls,[1]);self.assertFalse(p.capture_requested.is_set())
    def test_missing_frame_keeps_demand_without_publishing_fake_time(self):
        p=self.pipe();calls=[];p.source=SimpleNamespace(publish_once=lambda:calls.append(1))
        self.start_producer(p);p.capture_requested.set();time.sleep(.055)
        self.assertTrue(p.observations.empty());self.assertEqual(p.published,0);self.assertTrue(p.capture_requested.is_set());self.assertLess(len(calls),6)
    def test_suspended_demand_never_captures(self):
        p=self.pipe();p.source=SimpleNamespace(publish_once=lambda:(_ for _ in ()).throw(AssertionError('capture after stop')))
        p.capture_requested.set();p.stop.set();p._produce()
    def test_busy_ingress_does_not_ask_for_another_capture(self):
        p=self.pipe();p.ingress=SimpleNamespace(pending=object());p.worker=SimpleNamespace(poll=lambda:None)
        p.requests=1;p.max_requests=24
        t=threading.Thread(target=p._network);t.start()
        try:time.sleep(.035);self.assertFalse(p.capture_requested.is_set())
        finally:p.stop.set();t.join(1.)
    def test_network_captures_just_before_registering_immutable_identity(self):
        p=self.pipe();ob=self.observation();p.source=SimpleNamespace(publish_once=lambda:ob)
        p.ingress=SimpleNamespace(pending=None);registered=[];sent=[]
        def register(value,now):registered.append(value);p.ingress.pending=value;return dict(observation_ns=123)
        p.ingress.register=register;p.requests=0;p.max_requests=1
        p.owner=SimpleNamespace(session='s',mailbox=SimpleNamespace(snapshot=lambda **kw:dict(phase='RUNNING',generation=1)))
        def send(request):sent.append(request);p.stop.set()
        p.worker=SimpleNamespace(poll=lambda:None,send=send)
        self.start_producer(p);p._network()
        self.assertEqual(registered,[ob]);self.assertEqual(sent,[dict(observation_ns=123)]);self.assertEqual(p.published,1)


class HoldCases(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.barrier=forbid_hardware_io();cls.attempts=cls.barrier.__enter__();cls.modules=frozen_components(Path(__file__).with_name('baseline_manifest.json'))
    @classmethod
    def tearDownClass(cls):cls.barrier.__exit__(None,None,None);assert not cls.attempts
    def bridge(self):
        return self.modules['deployment_bridge'].DeploymentBridge(np.zeros(8),np.zeros(8),np.zeros(8),np.zeros(8),0.,trim_axes=np.array([True,False,True,True,True,True,True,False]))
    def loop(self,profile=PROFILE,*,initial_policy=True,limited=False,steps=40):
        b=self.bridge();h=ContinuousSupport(b,profile=profile);q=np.zeros(8);q[3]=np.deg2rad(.09)
        for k in range(1,steps+1):h.update(q,np.zeros(8),k*.05,np.zeros(8),np.ones(8,bool),np.full(8,limited,bool),fresh_policy=k==1 and initial_policy,local_hold=k>1)
        return b,h
    def test_local_servo_can_continue_accepted_target_without_new_policy_steps(self):
        old,_=self.loop(LEGACY_PROFILE);new,h=self.loop()
        self.assertEqual(old.trim[3],0.);self.assertGreater(new.trim[3],old.trim[3]);self.assertTrue(h.last_report['qualified_local_hold'])
    def test_hold_without_prior_accepted_reference_cannot_bootstrap(self):
        b,h=self.loop(initial_policy=False);self.assertEqual(b.trim[3],0.);self.assertFalse(h.accepted_reference)
    def test_additional_hold_growth_cannot_exceed_error_or_original_cap(self):
        b,_=self.loop(steps=200);self.assertLessEqual(abs(b.trim[3]),np.deg2rad(.09)+1e-12);self.assertLessEqual(abs(b.trim[3]),b.trim_cap[3])
    def test_previous_limiter_still_blocks_extra_learning(self):
        b,_=self.loop(limited=True);np.testing.assert_array_equal(b.trim,np.zeros(8))
    def test_ineligible_context_revokes_hold_continuation_until_new_policy(self):
        b,h=self.loop();q=np.zeros(8);q[3]=np.deg2rad(.09);before=b.trim[3]
        h.update(q,np.zeros(8),2.05,np.zeros(8),np.ones(8,bool),np.zeros(8,bool),fresh_policy=False)
        self.assertFalse(h.accepted_reference)
        h.update(q,np.zeros(8),2.1,np.zeros(8),np.ones(8,bool),np.zeros(8,bool),fresh_policy=False,local_hold=True)
        self.assertFalse(h.last_report['qualified_local_hold']);self.assertLessEqual(b.trim[3],before)
    def test_joint2_and_gripper_remain_excluded(self):
        b,h=self.loop();self.assertEqual(b.trim[1],0.);self.assertEqual(b.trim[7],0.)
    def test_v1_v2_are_both_exact_bound_profiles_with_unchanged_limits(self):
        kw=dict(seed_sha256='a'*64,scene_sha256='b'*64,continuous_support=True)
        a=proposed_scope(self.modules,self.modules['plan']['home_raw'],continuous_support_version='v1',**kw)
        b=proposed_scope(self.modules,self.modules['plan']['home_raw'],**kw)
        RuntimeScope(a,self.modules);RuntimeScope(b,self.modules);self.assertNotEqual(a['scope_sha256'],b['scope_sha256'])
        for key in ('command_budget_nm','feedback_stop_nm','wire_speed_rad_s','reference_envelope_rad'):self.assertEqual(a[key],b[key])
        b['continuous_support']['update_period_s']=.1;b.pop('scope_sha256');b['scope_sha256']=canonical(b)
        with self.assertRaises(ValueError):RuntimeScope(b,self.modules)
    def test_original_two_second_guard_also_covers_small_local_hold_error(self):
        b,h=self.loop();owner=RuntimeActuationCore.__new__(RuntimeActuationCore);owner.m=self.modules;owner.bridge=b;owner.continuous_support=h;owner.local_hold_context=True
        q=np.zeros(8);desired=q.copy();desired[3]=np.deg2rad(.09);moving=np.zeros(8,bool)
        self.assertFalse(self.modules['deployment_bridge'].progress_axes(b.trim_axes,moving,desired,q)[3])
        requested=owner.progress_axes(moving,desired,q);self.assertTrue(requested[3]);self.assertFalse(requested[1])
        guard=self.modules['execution_core'].VectorGuard(q,np.repeat(-.1,8),np.repeat(.1,8))
        items=[dict(nominal=0.,effort_limited=False) for _ in range(8)];items[3]['nominal']=1.5
        guard.check_progress(items,q,desired,0.,requested)
        with self.assertRaisesRegex(ValueError,'High effort without directed progress'):guard.check_progress(items,q,desired,2.01,requested)
    def test_input_fault_and_return_never_get_local_hold_learning_context(self):
        owner=RuntimeActuationCore.__new__(RuntimeActuationCore);owner.runtime_scope=None;owner.continuous_support=None
        with patch('encode_only.EncodeOnlyOwner.encode',return_value={}):
            for phase,reason,expected in [('RUNNING','no_unused_prediction',True),('RUNNING','active_input_fault',False),('BRAKING','no_unused_prediction',False)]:
                owner.encode(dict(source_kind='hold',buffer_event=dict(kind='hold',reason=reason)),dict(feedback=dict(phase=phase)))
                self.assertEqual(owner.local_hold_context,expected)


if __name__=='__main__':unittest.main(verbosity=2)
