"""P1c cross-thread identity/admission/camera and episode gates. No devices."""
import copy
import json
from pathlib import Path
import queue
import tempfile
import threading
import unittest
from unittest.mock import patch
from types import SimpleNamespace
import numpy as np

from active_policy import ActiveRowBuffer,AdmittedPrediction,ActivePolicyPipeline,SuspendedDelivery
from buffer_binding import load_buffer
from camera_source import OwnerCameraSource
from episode_contract import CONTRACT,bind_episode,check_episode_reference
from ingress import PolicyIngress
from observations import Observation,sha256
from runtime_scope import canonical


class Recorder:
    def __init__(self):self.events=[]
    def emit(self,kind,now,data):self.events.append((kind,now,data))


class ActiveCases(unittest.TestCase):
    def test_idle_feedback_refresh_uses_wait_time_without_shifting_control_tick(self):
        from active_runtime import wait_for_control_deadline
        current=[0];calls=[]
        clock=SimpleNamespace(monotonic_ns=lambda:current[0])
        def sleep(seconds):current[0]+=round(seconds*1e9)
        def refresh(epoch,target):calls.append((epoch,target,current[0]));current[0]+=2_000_000
        device=SimpleNamespace(idle_feedback_lead_ns=lambda:20_000_000,refresh_feedback_in_idle=refresh)
        owner=SimpleNamespace(native=True,device=device,clock=clock,epoch='owned')
        wait_for_control_deadline(owner,50_500_000,sleep=sleep)
        self.assertEqual(calls,[('owned',50_500_000,30_500_000)])
        self.assertEqual(current[0],50_500_000)
        current[0]=60_000_000;calls.clear()
        wait_for_control_deadline(owner,50_500_000,sleep=sleep)
        self.assertEqual(calls,[]);self.assertEqual(current[0],60_000_000)

    def test_owner_records_handoff_queue_and_full_age_without_retimestamping(self):
        item=self.item();o=item.observation
        timing=dict(source_ns=o.observation_ns,received_ns=self.now-10_000_000,admitted_ns=self.now-1)
        self.inbox.put_nowait(AdmittedPrediction(item.chunk,o,self.now-1,timing))
        self.consumer.clock_ns=lambda:self.now+5
        event=self.consumer(self.now,self.state);measured=event['prediction_timing']
        self.assertEqual(measured['handoff_queue_ns'],6)
        self.assertEqual(measured['source_to_consumed_ns'],100_000_005)
        self.assertEqual(measured['received_to_consumed_ns'],10_000_005)
        self.assertEqual(measured['control_tick_ns'],self.now)
        self.assertEqual(event['observation_ns'],o.observation_ns)
        self.assertEqual(event['original_action'],self.actions[0])

    def test_rejected_delayed_response_still_updates_worst_latency(self):
        pipe=ActivePolicyPipeline(modules=dict(root=self.path,source=self.path),
            owner=SimpleNamespace(session='active'),geometry=self.path/'unused',output=self.path/'pipe',
            prompt='bottle',endpoint='unused',max_requests=1,stream_factory=lambda:{},encoder=lambda x:x,synthetic=True)
        o=self.observation();queued=self.now-80_000_000
        pipe.ingress.register(o,queued);pipe.renewal.dispatched(o.sequence,queued)
        response=o.identity()|dict(worker_read_ns=queued+1,before_send_ns=queued+2,received_ns=self.now+1000_000_000,
            model_metadata=dict(checkpoint='/root/autodl-tmp/openpi/checkpoints/fullft-seed42/299999',num_steps=10))
        np.save(pipe.output/'actions_1.npy',self.actions)
        values=iter([response,None]);pipe.worker=SimpleNamespace(poll=lambda:next(values,None),close=lambda:None,error=None,inflight=False)
        pipe.requests=1;original=pipe._record
        def record(kind,data):
            original(kind,data)
            if kind=='active_admission':pipe.stop.set()
        pipe._record=record
        try:
            with patch('active_policy.time.time_ns',return_value=self.now+1001_000_000):pipe._network()
            self.assertTrue(pipe.handoff.empty());self.assertEqual(pipe.ingress.rejected,1)
            self.assertEqual(pipe.renewal.snapshot['observed_dispatch_to_admitted_max_ns'],1081_000_000)
            self.assertEqual(pipe.renewal.snapshot['maximums_ns']['source_to_admitted_ns'],1101_000_000)
        finally:pipe.close()

    def test_native_positioning_defers_inference_until_fresh_approach_phase(self):
        pipe=ActivePolicyPipeline.__new__(ActivePolicyPipeline)
        pipe.stop=threading.Event();pipe.request_gate=threading.Event();called=threading.Event()
        def poll():called.set();pipe.stop.set();return None
        pipe.worker=SimpleNamespace(poll=poll);pipe.ingress=SimpleNamespace(pending=object())
        thread=threading.Thread(target=pipe._network);thread.start()
        try:
            self.assertFalse(called.wait(.06));pipe.request_gate.set()
            self.assertTrue(called.wait(1.));thread.join(1.);self.assertFalse(thread.is_alive())
        finally:pipe.stop.set();thread.join(1.)
    def test_input_threads_are_parked_before_enable_and_activation_creates_no_thread(self):
        events=[];pipe=ActivePolicyPipeline.__new__(ActivePolicyPipeline)
        pipe.stop=threading.Event();pipe.run_gate=threading.Event();pipe.thread_ready=[];pipe.threads=[];pipe.error=None;pipe.prepared=True
        pipe._produce=lambda:events.append('camera');pipe._network=lambda:events.append('network')
        state=dict(phase='READY',generation=1)
        pipe.owner=SimpleNamespace(session='active',mailbox=SimpleNamespace(snapshot=lambda **kwargs:state))
        try:
            pipe._prepare_threads();self.assertEqual(events,[]);self.assertTrue(all(e.is_set() for e in pipe.thread_ready))
            with patch('active_policy.threading.Thread',side_effect=AssertionError('Thread allocation in active activation')):pipe.start()
            for t in pipe.threads:t.join(1.)
            self.assertCountEqual(events,['camera','network'])
        finally:
            pipe.stop.set()
            for t in pipe.threads:t.join(1.)

    def test_suspended_prepared_threads_never_capture_or_request(self):
        events=[];pipe=ActivePolicyPipeline.__new__(ActivePolicyPipeline)
        pipe.stop=threading.Event();pipe.run_gate=threading.Event();pipe.thread_ready=[];pipe.threads=[];pipe.error=None
        pipe._produce=lambda:events.append('camera');pipe._network=lambda:events.append('network')
        pipe._prepare_threads();pipe.suspend()
        for t in pipe.threads:t.join(1.)
        self.assertFalse(any(t.is_alive() for t in pipe.threads));self.assertEqual(events,[])

    def test_scheduler_preserves_real_sample_spacing_after_late_provider_setup(self):
        from active_runtime import next_control_deadline
        owner=SimpleNamespace(last_tick=1_000_000_000,last_sample=dict(sampled_ns=12_020_000_000),
            _monotonic_for_wall=lambda t:t-11_000_000_000)
        target=next_control_deadline(owner)
        self.assertEqual(target,1_070_500_000)
        self.assertGreaterEqual(target-owner._monotonic_for_wall(owner.last_sample['sampled_ns']),50_000_000)
        owner.last_sample=None
        self.assertEqual(next_control_deadline(owner),1_050_500_000)

    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup);self.path=Path(self.tmp.name)
        self.now=1_000_000_000;self.inbox=queue.Queue(maxsize=1);self.log=Recorder();self.consumer=ActiveRowBuffer('active',self.inbox,self.log)
        self.state=dict(session='active',generation=1,motor_status_codes=[1]*8)
        self.actions=[[.1,.2,.3,.4,.5,.6,-1.] for _ in range(10)]
    def observation(self,generation=1):
        path=self.path/'request_1.npz'
        with path.open('xb') as f:np.savez(f,main_rgb=np.zeros((16,20,3),np.uint8),wrist_rgb=np.zeros((16,20,3),np.uint8),model_state=np.zeros(8),raw_motor_rad=np.zeros(8))
        return Observation('active',1,generation,self.now-100_000_000,self.now-90_000_000,path,sha256(path),'bottle','synthetic_protocol_fixture')
    def item(self,generation=1):
        o=self.observation(generation);chunk=load_buffer().Chunk.from_response(o.session,dict(sequence=1,observation_ns=o.observation_ns,received_ns=self.now-1),self.actions)
        return AdmittedPrediction(chunk,o,self.now-1)
    def test_owner_alone_advances_complete_chunk_without_retiming(self):
        item=self.item();self.inbox.put_nowait(item)
        out=[self.consumer(self.now+i*50_000_000,self.state) for i in range(4)]
        self.assertEqual([e['row'] for e in out],[0,1,2,3]);self.assertTrue(all(e['generation']==1 for e in out))
        self.assertEqual(out[-1]['observation_ns'],item.observation.observation_ns);self.assertEqual(out[-1]['original_action'],self.actions[3])
    def test_handoff_is_finite_and_does_not_overwrite(self):
        item=self.item();self.inbox.put_nowait(item)
        with self.assertRaises(queue.Full):self.inbox.put_nowait(item)
    def test_readonly_generation0_not_promoted(self):
        self.inbox.put_nowait(self.item(0))
        with self.assertRaisesRegex(ValueError,'epoch'):self.consumer(self.now,self.state)
    def test_foreign_owner_and_disabled_status_refused(self):
        for key,value in [('session','old'),('generation',0),('motor_status_codes',[0]*8)]:
            state=dict(self.state);state[key]=value
            with self.assertRaises(ValueError):self.consumer(self.now,state)
    def test_stale_chunk_holds_with_original_age(self):
        item=self.item();self.inbox.put_nowait(item);out=self.consumer(self.now+901_000_000,self.state)
        self.assertEqual(out['kind'],'hold');self.assertEqual(self.consumer.buffer.superseded,[(1,list(range(10)))])
    def test_input_failure_never_consumes_another_policy_row(self):
        self.consumer.fault=lambda:'camera failed';self.inbox.put_nowait(self.item())
        out=self.consumer(self.now,self.state);self.assertEqual(out['kind'],'hold');self.assertEqual(self.inbox.qsize(),1)
    def test_generation_change_cannot_reuse_active_tail(self):
        self.inbox.put_nowait(self.item());self.consumer(self.now,self.state)
        with self.assertRaises(ValueError):self.consumer(self.now+50_000_000,dict(self.state,generation=2))
    def test_background_ingress_delivers_without_advancing_control_buffer(self):
        o=self.observation();delivered=[]
        pipe=PolicyIngress('active',diagnostic_max_age_ns=600_000_000,on_admitted=lambda *args:delivered.append(args))
        pipe.register(o,o.created_ns+1)
        r=o.identity()|dict(worker_read_ns=o.created_ns+2,before_send_ns=o.created_ns+3,received_ns=self.now-1,
            model_metadata=dict(checkpoint='/root/autodl-tmp/openpi/checkpoints/fullft-seed42/299999',num_steps=10))
        pipe.accept(r,self.actions,self.now)
        self.assertEqual(len(delivered),1);self.assertIsNone(pipe.buffer.pending);self.assertIsNone(self.consumer.buffer.active)
    def camera(self,state):
        return OwnerCameraSource(root=self.path,geometry=self.path/'unused',feedback_file=self.path/'unused',directory=self.path/'obs',session='active',prompt='bottle',
            feedback_reader=lambda:copy.deepcopy(state),active_owner=True,allow_disabled_start=True,clock_ns=lambda:self.now,
            stream_factory=lambda:{},encoder=lambda q:q)
    def owner_state(self,phase='READY',generation=1,status=1):
        return dict(owner='openarm_left_runtime',interface='can1',session='active',timestamp_ns=self.now-1,
            generation=generation,qpos_rad=[0.]*8,phase=phase,motor_status_codes=[status]*8)
    def test_active_camera_reads_mailbox_without_feedback_file(self):
        state=self.owner_state();source=self.camera(state);actual,_=source.read_owner();self.assertEqual(actual,state)
    def test_camera_preparation0_is_not_publishable_generation1(self):
        source=self.camera(self.owner_state('PREFLIGHT',0,0));source.read_owner(starting=True)
        with self.assertRaises(ValueError):source.read_owner()
    def test_camera_rejects_ramping_or_returning_active_state(self):
        for phase in ['RAMPING','BRAKING','STOPPED']:
            with self.assertRaises(ValueError):self.camera(self.owner_state(phase)).read_owner()
    def test_episode_hash_is_new_and_old_plan_unmodified(self):
        old=dict(plan_sha256='a'*64,home_raw=[0.]*8);new=bind_episode(old,CONTRACT)
        self.assertEqual(old,dict(plan_sha256='a'*64,home_raw=[0.]*8));self.assertNotEqual(new['plan_sha256'],old['plan_sha256'])
        check=copy.deepcopy(new);digest=check.pop('plan_sha256');self.assertEqual(canonical(check),digest)
    def test_unreviewed_contact_or_timing_contract_rejected(self):
        for key,value in [('maximum_policy_s',60.),('no_object_contact',False),('maximum_requests',100)]:
            c=copy.deepcopy(CONTRACT);c[key]=value
            with self.assertRaises(ValueError):bind_episode({},c)
    def test_gripper_relative_bound_enforced_before_encoding(self):
        start=np.zeros(8);goal=np.zeros(8);goal[7]=.18;check_episode_reference(CONTRACT,start,goal)
        goal[7]=.1801
        with self.assertRaises(ValueError):check_episode_reference(CONTRACT,start,goal)
    def test_suspended_delivery_is_not_reported_as_admitted(self):
        pipe=ActivePolicyPipeline(modules=dict(root=self.path,source=self.path),owner=SimpleNamespace(session='active'),geometry=self.path/'unused',
            output=self.path/'pipeline',prompt='bottle',endpoint='unused',max_requests=24,synthetic=True,stream_factory=lambda:{},encoder=lambda q:q)
        try:
            o=self.observation();pipe.ingress.register(o,o.created_ns+1);pipe.suspend()
            r=o.identity()|dict(worker_read_ns=o.created_ns+2,before_send_ns=o.created_ns+3,received_ns=self.now-1,
                model_metadata=dict(checkpoint='/root/autodl-tmp/openpi/checkpoints/fullft-seed42/299999',num_steps=10))
            with self.assertRaises(SuspendedDelivery):pipe.ingress.accept(r,self.actions,self.now)
            self.assertEqual(pipe.ingress.accepted,0);self.assertTrue(pipe.handoff.empty())
        finally:pipe.close()


if __name__=='__main__':unittest.main()
