from openarm_control.paths import CONFIG_ROOT
"""P0.2 的身份、时间、载荷及真实异步进程接入测试；不运行机械臂。"""
from dataclasses import replace
import json
from pathlib import Path
import sys
import tempfile
import threading
import time
import unittest
from types import SimpleNamespace

import numpy as np
from openarm_control.policy.ingress import PolicyIngress, CHECKPOINT
from openarm_control.sensing.observations import Observation, publish_snapshot, read_published, sha256
from openarm_control.policy.shadow_pipeline import stream_observations,_shadow_buffer_drained
from openarm_control.policy.buffer_binding import load_buffer

MS = 1_000_000


class IngressCases(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.pipe = PolicyIngress('test', diagnostic_max_age_ns=600*MS)
        self.actions = [[i*.01,-.2,.3,.4,-.5,.6,-1.] for i in range(10)]

    def observation(self, sequence=1, generation=3, observation_ns=1000*MS):
        path=self.root/f'request_{sequence}.npz'
        with path.open('xb') as f:
            np.savez(f,main_rgb=np.zeros((16,20,3),np.uint8),
                     wrist_rgb=np.zeros((16,20,3),np.uint8),
                     model_state=np.arange(8,dtype=float),raw_motor_rad=np.zeros(8))
        return Observation('test',sequence,generation,observation_ns,observation_ns+10*MS,
                           path,sha256(path),'grasp the empty bottle','test_snapshot')

    def receipt(self,o,age_ms=205):
        return o.identity()|dict(worker_read_ns=o.observation_ns+25*MS,
            before_send_ns=o.observation_ns+30*MS,received_ns=o.observation_ns+age_ms*MS,
            model_metadata=dict(checkpoint=CHECKPOINT,num_steps=10))

    def register(self,o):
        return self.pipe.register(o,o.observation_ns+20*MS)

    def test_full_chunk_and_generation_survive_until_tick(self):
        o=self.observation();req=self.register(o);r=self.receipt(o)
        self.assertEqual(req['observation_ns'],1000*MS)
        self.assertTrue(self.pipe.accept(r,self.actions,r['received_ns'])['accepted_to_buffer'])
        rows=[self.pipe.tick(r['received_ns']+i*50*MS) for i in range(5)]
        self.assertEqual([x['row'] for x in rows],[0,1,2,3,4])
        self.assertTrue(all(x['generation']==3 and x['session']=='test' for x in rows))
        self.assertEqual(rows[4]['original_action'],self.actions[4])
        self.assertEqual(rows[4]['observation_ns'],o.observation_ns)
        self.assertFalse(any(x['execution_eligible'] for x in rows))

    def test_expired_active_does_not_end_run_before_fresh_pending_is_consumed(self):
        module=load_buffer();buffer=module.RollingShadow('test',diagnostic_max_age_ns=600*MS)
        chunk=lambda seq,obs,received:module.Chunk.from_response('test',dict(sequence=seq,observation_ns=obs,received_ns=received),self.actions)
        buffer.offer(chunk(1,1000*MS,1490*MS),1490*MS)
        self.assertEqual(buffer.tick(1500*MS)['row'],0)
        self.assertEqual(buffer.tick(1550*MS)['row'],1)
        buffer.offer(chunk(2,1450*MS,1570*MS),1570*MS)
        self.assertEqual(buffer.tick(1620*MS)['reason'],'source_age_exceeds_diagnostic_limit')
        self.assertIsNone(buffer.active)
        self.assertFalse(_shadow_buffer_drained(SimpleNamespace(buffer=buffer)))
        self.assertEqual(buffer.tick(1670*MS)['sequence'],2)
        self.assertEqual(buffer.row,1)

    def test_completed_or_expired_last_chunk_without_pending_can_finish(self):
        module=load_buffer();buffer=module.RollingShadow('test',diagnostic_max_age_ns=600*MS)
        chunk=module.Chunk.from_response('test',dict(sequence=1,observation_ns=1000*MS,received_ns=1490*MS),self.actions)
        buffer.offer(chunk,1490*MS);buffer.tick(1500*MS);buffer.tick(1620*MS)
        self.assertTrue(_shadow_buffer_drained(SimpleNamespace(buffer=buffer)))

    def test_cross_session_sequence_generation_and_timestamp_are_rejected(self):
        for key,value in [('session','other'),('sequence',2),('generation',4),('observation_ns',1)]:
            with self.subTest(key=key):
                p=PolicyIngress('test',diagnostic_max_age_ns=600*MS)
                o=self.observation(sequence=10+len(list(self.root.glob('request_*'))))
                p.register(o,o.observation_ns+20*MS)
                r=self.receipt(o);r[key]=value
                with self.assertRaises(ValueError):p.accept(r,self.actions,r['received_ns'])

    def test_unrequested_and_duplicate_responses_are_rejected(self):
        o=self.observation();r=self.receipt(o)
        with self.assertRaises(ValueError):self.pipe.accept(r,self.actions,r['received_ns'])
        self.register(o);self.pipe.accept(r,self.actions,r['received_ns'])
        with self.assertRaises(ValueError):self.pipe.accept(r,self.actions,r['received_ns'])

    def test_stale_result_does_not_get_a_new_observation_time(self):
        o=self.observation();self.register(o);r=self.receipt(o,age_ms=701)
        result=self.pipe.accept(r,self.actions,r['received_ns'])
        self.assertFalse(result['accepted_to_buffer'])
        self.assertEqual(result['source_age_ns'],701*MS)
        self.assertEqual(self.pipe.tick(r['received_ns'])['kind'],'hold')

    def test_only_one_request_can_be_in_flight(self):
        o=self.observation();self.register(o)
        with self.assertRaises(ValueError):self.register(self.observation(2))

    def test_source_mutation_during_inference_is_rejected(self):
        o=self.observation();self.register(o);r=self.receipt(o)
        o.input_path.write_bytes(b'changed')
        with self.assertRaises(ValueError):self.pipe.accept(r,self.actions,r['received_ns'])

    def test_bad_checkpoint_nonfinite_action_and_time_order_are_rejected(self):
        for fault in ('checkpoint','nan','time'):
            with self.subTest(fault=fault):
                p=PolicyIngress('test',diagnostic_max_age_ns=600*MS)
                o=self.observation(sequence=20+len(list(self.root.glob('request_*'))))
                p.register(o,o.observation_ns+20*MS);r=self.receipt(o)
                actions=[row[:] for row in self.actions]
                if fault=='checkpoint':r['model_metadata']['checkpoint']='wrong'
                if fault=='nan':actions[2][0]=float('nan')
                if fault=='time':r['worker_read_ns']=o.observation_ns-1
                with self.assertRaises(ValueError):p.accept(r,actions,r['received_ns'])

    def test_snapshot_uses_oldest_source_and_rejects_payload_change(self):
        frame=np.zeros((16,20,3),np.uint8)
        o=publish_snapshot(self.root/'published',session='test',sequence=1,generation=7,
            prompt='bottle',main_frame=(1000*MS,frame),wrist_frame=(1005*MS,frame),
            state_timestamp_ns=1010*MS,model_state=np.zeros(8),raw_motor_rad=np.zeros(8),created_ns=1020*MS)
        path=self.root/'published/observation_1.json'
        self.assertEqual(read_published(path).observation_ns,1000*MS)
        self.assertEqual(o.generation,7)
        o.input_path.write_bytes(b'changed')
        with self.assertRaises(ValueError):read_published(path)

    def test_float_sensor_timestamp_is_not_silently_rounded(self):
        frame=np.zeros((16,20,3),np.uint8)
        with self.assertRaises(ValueError):
            publish_snapshot(self.root/'bad',session='test',sequence=1,generation=0,
                prompt='bottle',main_frame=(1.5,frame),wrist_frame=(1,frame),
                state_timestamp_ns=1,model_state=np.zeros(8),raw_motor_rad=np.zeros(8),created_ns=10)

    def test_async_process_does_not_block_buffer_ticks(self):
        incoming=self.root/'incoming';incoming.mkdir()
        stop=threading.Event();producer_errors=[]
        frame=np.zeros((16,20,3),np.uint8)
        def producer():
            try:
                seq=1
                while not stop.is_set():
                    now=time.time_ns()
                    publish_snapshot(incoming,session='test',sequence=seq,generation=seq,
                        prompt='bottle',main_frame=(now-2*MS,frame),wrist_frame=(now-MS,frame),
                        state_timestamp_ns=now,model_state=np.r_[.123,np.zeros(7)],
                        raw_motor_rad=np.zeros(8),created_ns=time.time_ns())
                    seq+=1;stop.wait(.04)
            except Exception as exc:producer_errors.append(repr(exc))
        thread=threading.Thread(target=producer);thread.start()
        fixture=Path(__file__).parent/'fixtures/stdio_policy_fixture.py'
        output=self.root/'stream'
        try:
            result=stream_observations(manifest=CONFIG_ROOT/'baseline_manifest.json',
                observations=incoming,session='test',endpoint='test-fixture-no-network',
                output=output,duration_s=8,max_requests=2,diagnostic_max_age_ns=600*MS,
                command_factory=lambda run:[sys.executable,'-u',str(fixture),'--run',str(run)])
        finally:
            stop.set();thread.join(timeout=2)
        self.assertFalse(producer_errors)
        self.assertTrue(result['passed'],result)
        self.assertEqual(result['new_inference_requests'],2)
        self.assertEqual(result['responses'],2)
        self.assertFalse(result['worker_alive_after_close'])
        events=[json.loads(line) for line in (output/'ingress_trace.jsonl').read_text().splitlines()]
        first=next(e for e in events if e['kind']=='request_registered')
        receipt=next(e for e in events if e['kind']=='response_admission')
        intervening=[e for e in events if e['kind']=='hold' and
                     first['queued_ns']<e['tick_ns']<receipt['received_ns']]
        self.assertGreaterEqual(len(intervening),2)
        rows=[e for e in events if e['kind']=='action_shadow']
        self.assertTrue(any(e['row']>0 for e in rows))
        self.assertTrue(all(len(e['original_action'])==7 and e['generation']>=1 for e in rows))
        self.assertAlmostEqual(rows[0]['original_action'][0],.123)
        self.assertFalse(result['hardware_control'])


if __name__=='__main__':unittest.main()
