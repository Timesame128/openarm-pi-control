"""P0.6 来源链/尾段归因/事实分层测试。夹具从不请求模型或设备。"""
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from openarm_control.policy.buffer_binding import load_buffer
from openarm_control.recording.execution_journal import ExecutionJournal,verify_journal
from openarm_control.recording.execution_records import build_execution_records,reconstruct_buffer,trace_action,sha
from openarm_control.policy.ingress import CHECKPOINT,PolicyIngress
from openarm_control.sensing.observations import Observation

NS=1_000_000_000;MS=1_000_000


def write_json(path,value):path.write_text(json.dumps(value),encoding='utf-8')
def write_lines(path,values):path.write_text(''.join(json.dumps(x)+'\n' for x in values),encoding='utf-8')
def read_lines(path):return [json.loads(x) for x in path.read_text(encoding='utf-8').splitlines()]


def fixture(root):
    recording=root/'observations';recording.mkdir();controller=root/'controller';controller.mkdir()
    source=dict(session='record_fixture',sequence=42,generation=1,observation_ns=NS)
    payload=recording/'request_42.npz'
    np.savez(payload,main_rgb=np.zeros((16,16,3),np.uint8),wrist_rgb=np.zeros((16,16,3),np.uint8),
             model_state=np.zeros(8),raw_motor_rad=np.r_[np.zeros(7),.4])
    raw=np.tile([2.,-.5,0.,0.,0.,.2,-1.],(10,1));np.save(recording/'actions_42.npy',raw)
    receipt=source|dict(worker_read_ns=NS+20*MS,before_send_ns=NS+30*MS,received_ns=NS+100*MS,
        model_metadata=dict(checkpoint=CHECKPOINT,num_steps=10))
    obs=source|dict(event='observation',oldest_source_ns=NS,created_ns=NS+5*MS)
    write_json(recording/'summary.json',dict(policy_responses=[receipt],scope='synthetic_record_fixture'))
    write_lines(recording/'observation_events.jsonl',[obs])
    pipeline=PolicyIngress(source['session'],diagnostic_max_age_ns=600*MS)
    observation=Observation(**source,created_ns=NS+5*MS,input_path=payload.resolve(),payload_sha256=sha(payload),
                            prompt='synthetic recording test',source_mode='synthetic_protocol_fixture')
    request=pipeline.register(observation,NS+10*MS)
    trace=[dict(kind='request_registered',**request),pipeline.tick(NS+10*MS),pipeline.tick(NS+60*MS),
           pipeline.accept(receipt,raw.tolist(),receipt['received_ns'])]
    trace.extend(pipeline.tick(NS+110*MS+i*50*MS) for i in range(12))
    ingress=root/'ingress.jsonl';write_lines(ingress,trace)
    segments=[];commands=[];feedback=[]
    def feedback_row(now):
        return dict(timestamp_ns=now,feedback=dict(timestamp_ns=now-10*MS,axis_timestamp_ns=[now-10*MS]*8,
            session=source['session'],owner='openarm_left_runtime',interface='can1',generation=1,
            qpos_rad=[0.]*7+[.4],qvel_rad_s=[0.]*8,qtorque_nm=[0.]*8,motor_status_codes=[1]*8))
    origin=source.copy();origin['observation_generation']=origin.pop('generation');origin['row']=0
    for i in range(2):
        now=NS+(110+50*i)*MS;actual=feedback_row(now-MS);feedback.append(actual)
        r=dict(session=source['session'],source_kind='action_shadow',sequence=42,row=i,observation_generation=1,
            observation_ns=NS,feedback_ns=actual['feedback']['timestamp_ns'],feedback_age_ns=11*MS,
            reference_start_raw=[0.]*7,reference_velocity_start_raw=[.01]+[0.]*6,
            reference_acceleration_raw=[0.]*7,original_action=raw[i].tolist(),
            native_delta=[.05,-.025,0.,0.,0.,.1])
        segments.append(dict(reference=r,published_ns=now,start_ns=now,end_ns=now+50*MS,source_suppression_reason=None))
        latest=origin|dict(row=i)
        commands.append(dict(timestamp_ns=now+10*MS,reference_published_ns=now,
            reference_source_kind='action_shadow',sequence=42,row=i,sampled_reference_raw=[.0001]+[0.]*6+[.4],
            packets=[dict(motor_id=j+1,payload_hex='00'*8,nominal_nm=0.) for j in range(8)],command_budget_nm=[.2]*8,
            persistent_gripper=dict(transaction_origin=origin,latest_source=latest,fresh_rows=i+1,
                transaction_deadline_ns=NS+90*NS,endpoint_complete=True),
            frames_transmitted=0,hardware_control=False,execution_eligible=False))
        feedback.append(feedback_row(now+10*MS))
    write_lines(controller/'causal_segments.jsonl',segments);write_lines(controller/'encoded_vectors.jsonl',commands)
    feedback_path=root/'feedback.jsonl';write_lines(feedback_path,feedback)
    summary=dict(passed=True,controller_vectors=2,input_trace_sha256=sha(ingress),feedback_log_sha256=sha(feedback_path),
        source_plan_sha256='f'*64,frames_transmitted=0,hardware_control=False,execution_eligible=False,
        scope='synthetic_record_fixture')
    write_json(controller/'summary.json',summary)
    return dict(recording=recording,ingress_trace=ingress,controller_run=controller,feedback_log=feedback_path)


class JournalCases(unittest.TestCase):
    def test_parent_chain_and_source_time_preserved(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'j.jsonl';j=ExecutionJournal(p)
            a=j.append('source',20,{'value':1});j.append('child',10,{'source_time':10},[a]);j.close()
            self.assertEqual(verify_journal(p)['records'],2)
            self.assertEqual(read_lines(p)[1]['event_time_ns'],10)

    def test_parent_duplicate_and_nonfinite_rejected(self):
        with tempfile.TemporaryDirectory() as d:
            j=ExecutionJournal(Path(d)/'j.jsonl')
            with self.assertRaises(ValueError):j.append('x',0,{},['missing'])
            j.append('x',0,{})
            with self.assertRaises(ValueError):j.append('x',0,{})
            with self.assertRaises(ValueError):j.append('x',1,{'bad':float('nan')})
            j.close()

    def test_tamper_and_interrupted_tail_detected(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'j.jsonl';j=ExecutionJournal(p);j.append('x',1,{'value':1});j.close()
            original=p.read_text();p.write_text(original.replace('"value":1','"value":2'))
            with self.assertRaises(ValueError):verify_journal(p)
            p.write_text(original.rstrip('\n'))
            with self.assertRaisesRegex(ValueError,'Interrupted'):verify_journal(p)

    def test_existing_journal_not_overwritten(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'j.jsonl';p.write_text('preserve')
            with self.assertRaises(FileExistsError):ExecutionJournal(p)
            self.assertEqual(p.read_text(),'preserve')


class BufferDispositionCases(unittest.TestCase):
    def case(self,operations):
        frozen=load_buffer();b=frozen.RollingShadow('s',diagnostic_max_age_ns=600*MS)
        trace=[];chunks={}
        for operation in operations:
            if operation[0]=='offer':
                _,seq,source,now=operation
                r=dict(session='s',sequence=seq,generation=1,observation_ns=source,received_ns=now)
                actions=[[float(seq)]*7]*10;chunks[seq]=dict(receipt=r,actions=actions,payload_sha256='0'*64)
                trace.append(dict(kind='request_registered',**r))
                trace.append(dict(kind='response_admission',**r,accepted_ns=now,source_age_ns=now-source,
                    accepted_to_buffer=True,payload_sha256='0'*64,reason=None))
                b.offer(frozen.Chunk.from_response('s',r,actions),now)
            else:
                now=operation[1];result=b.tick(now)
                trace.append(result|dict(session='s',tick_ns=now,generation=1,payload_sha256='0'*64))
        return reconstruct_buffer(trace,chunks,session='s',max_age=600*MS),trace,chunks

    def test_active_and_pending_replacement_and_unused_at_end(self):
        ops=[('offer',1,0,0)]+[('tick',i*50*MS) for i in range(5)]
        ops += [('offer',2,210*MS,210*MS),('offer',3,230*MS,230*MS),('tick',250*MS),('tick',300*MS)]
        (_,rows),_,_=self.case(ops)
        self.assertEqual([rows[(1,i)]['buffer_disposition'] for i in range(5)],['consumed']*5)
        self.assertTrue(all(rows[(1,i)]['reason']=='active_tail_replaced_by_new_prediction' for i in range(5,10)))
        self.assertTrue(all(rows[(2,i)]['reason']=='pending_replaced_by_new_prediction' for i in range(10)))
        self.assertEqual(rows[(2,0)]['buffer_disposition_ns'],230*MS)
        self.assertEqual(rows[(2,0)]['buffer_cause_sequence'],3)
        self.assertTrue(all(rows[(3,i)]['reason']=='unused_at_record_end' for i in range(2,10)))

    def test_expiry_with_pending_before_five_rows_is_not_replacement(self):
        (_,rows),_,_=self.case([('offer',1,0,0),('tick',0),('offer',2,100*MS,100*MS),
                              ('tick',650*MS),('tick',700*MS),('tick',750*MS)])
        self.assertEqual(rows[(1,1)]['reason'],'unconsumed_tail_expired')
        self.assertEqual(rows[(1,1)]['buffer_disposition_ns'],650*MS)
        self.assertEqual(rows[(2,0)]['buffer_disposition'],'consumed')
        self.assertEqual(rows[(2,1)]['reason'],'unconsumed_tail_expired')

    def test_duplicate_or_modified_consumed_row_rejected(self):
        _,trace,chunks=self.case([('offer',1,0,0),('tick',0)])
        trace[-1]['original_action'][0]=99.
        with self.assertRaisesRegex(ValueError,'differs'):reconstruct_buffer(trace,chunks,session='s',max_age=600*MS)


class RecordCases(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.root=Path(self.temp.name);self.inputs=fixture(self.root)
    def tearDown(self):self.temp.cleanup()
    def build(self):return build_execution_records(**self.inputs,output=self.root/'output')
    def change(self,name,function):
        p=self.inputs['controller_run']/name;values=read_lines(p);function(values);write_lines(p,values)

    def test_all_rows_join_and_query_recovers_actual_parent_events(self):
        r=self.build();self.assertTrue(r['passed'],r['error'])
        self.assertEqual(r['original_model_rows'],10);self.assertEqual(r['encoded_vectors'],2)
        q=trace_action(self.root/'output',session='record_fixture',sequence=42,row=0)
        self.assertEqual(q['action']['raw_model_action'][0],2.)
        self.assertEqual(q['action']['native_translation_m'][0],.05)
        self.assertEqual(q['action']['gripper_model_value'],-1.)
        self.assertIn(q['action']['buffer_disposition_event_id'],{e['event_id'] for e in q['events']})
        self.assertEqual({e['kind'] for e in q['events']},
            {'observation_snapshot','model_response','response_admission','buffer_tick','historical_feedback','continuous_reference','sdk_encoding'})

    def test_encoded_and_controller_arrival_are_not_transmitted_or_achieved(self):
        self.assertTrue(self.build()['passed'])
        q=trace_action(self.root/'output',session='record_fixture',sequence=42,row=0)
        self.assertTrue(q['action']['encoded']);self.assertFalse(q['action']['transmitted'])
        self.assertIsNone(q['action']['actual_reached'])
        command=next(e['data'] for e in q['events'] if e['kind']=='sdk_encoding')
        self.assertTrue(command['command']['persistent_gripper']['endpoint_complete'])
        self.assertIsNone(command['command_facts']['actual_reached'])

    def test_partial_source_failure_is_preserved_without_failing_record_integrity(self):
        p=self.inputs['controller_run']/'summary.json';s=json.loads(p.read_text());s.update(passed=False,error='test CAN fault');write_json(p,s)
        r=self.build();self.assertTrue(r['passed']);self.assertFalse(r['source_run_passed'])
        self.assertEqual(r['source_run_error'],'test CAN fault')

    def test_failure_before_encoding_has_no_invented_commands_or_fault_time(self):
        p=self.inputs['controller_run'];write_lines(p/'encoded_vectors.jsonl',[])
        s=json.loads((p/'summary.json').read_text());s.update(passed=False,error='stopped before first packet',controller_vectors=0)
        write_json(p/'summary.json',s)
        r=self.build();self.assertTrue(r['passed'],r['error']);self.assertEqual(r['encoded_vectors'],0)
        end=read_lines(self.root/'output/execution_records.jsonl')[-1]
        self.assertEqual(end['kind'],'controller_record_end');self.assertIsNone(end['data']['fault_time_ns'])

    def test_missing_stages_in_failed_run_are_recorded_as_absent(self):
        p=self.inputs['controller_run'];(p/'encoded_vectors.jsonl').unlink();(p/'causal_segments.jsonl').unlink()
        s=json.loads((p/'summary.json').read_text());s.update(passed=False,error='initialization failed',controller_vectors=0)
        write_json(p/'summary.json',s)
        r=self.build();self.assertTrue(r['passed'],r['error']);self.assertEqual(r['reference_segments'],0)
        manifest=json.loads((self.root/'output/input_manifest.json').read_text())
        self.assertEqual(len(manifest['absent_stage_files']),2)

    def test_changed_input_hash_rejected(self):
        with self.inputs['feedback_log'].open('a') as f:f.write('\n')
        self.assertIn('hashes differ',self.build()['error'])

    def test_changed_payload_detected(self):
        path=self.inputs['recording']/'request_42.npz'
        with np.load(path) as z:values={k:z[k].copy() for k in z.files}
        values['model_state'][0]=1.;np.savez(path,**values)
        self.assertIn('payload digest mismatch',self.build()['error'])

    def test_wrong_native_unit_or_raw_values_rejected(self):
        self.change('causal_segments.jsonl',lambda a:a[0]['reference']['native_delta'].__setitem__(0,.005))
        self.assertIn('mapping mismatch',self.build()['error'])

    def test_unsupported_sending_claim_rejected(self):
        self.change('encoded_vectors.jsonl',lambda a:a[0].__setitem__('frames_transmitted',1))
        self.assertIn('not a transmit acknowledgement',self.build()['error'])

    def test_wrong_interpolation_or_source_link_rejected(self):
        self.change('encoded_vectors.jsonl',lambda a:a[0]['sampled_reference_raw'].__setitem__(0,.1))
        self.assertIn('interpolation',self.build()['error'])

    def test_missing_controller_feedback_rejected(self):
        p=self.inputs['feedback_log'];a=read_lines(p);a.pop(1);write_lines(p,a)
        s=self.inputs['controller_run']/'summary.json';m=json.loads(s.read_text());m['feedback_log_sha256']=sha(p);write_json(s,m)
        self.assertIn('exact controller feedback',self.build()['error'])

    def test_gripper_transaction_deadline_cannot_be_refreshed(self):
        self.change('encoded_vectors.jsonl',lambda a:a[1]['persistent_gripper'].__setitem__('transaction_deadline_ns',91*NS+50*MS))
        self.assertIn('renewed',self.build()['error'])

    def test_future_gripper_source_cannot_be_linked_to_past_encoding(self):
        def future(a):
            a[0]['persistent_gripper']['transaction_origin']['row']=1
            a[0]['persistent_gripper']['latest_source']['row']=1
        self.change('encoded_vectors.jsonl',future)
        self.assertIn('Future gripper source',self.build()['error'])

    def test_gripper_admission_counter_must_match_new_source(self):
        self.change('encoded_vectors.jsonl',lambda a:a[1]['persistent_gripper'].__setitem__('fresh_rows',1))
        self.assertIn('admission does not match',self.build()['error'])

    def test_unselected_model_row_query_still_has_observation_and_response(self):
        self.assertTrue(self.build()['passed'])
        q=trace_action(self.root/'output',session='record_fixture',sequence=42,row=9)
        self.assertFalse(q['action']['encoded'])
        self.assertIn('model_response',{e['kind'] for e in q['events']})

    def test_query_detects_manifest_or_journal_change(self):
        self.assertTrue(self.build()['passed']);p=self.root/'output/input_manifest.json';old=p.read_text();p.write_text(old+'\n')
        with self.assertRaisesRegex(ValueError,'manifest changed'):
            trace_action(self.root/'output',session='record_fixture',sequence=42,row=0)
        p.write_text(old);p=self.root/'output/execution_records.jsonl';p.write_text(p.read_text()+'\n')
        with self.assertRaisesRegex(ValueError,'digest mismatch'):
            trace_action(self.root/'output',session='record_fixture',sequence=42,row=0)

    def test_query_detects_changed_index(self):
        self.assertTrue(self.build()['passed']);p=self.root/'output/action_index.jsonl';p.write_text(p.read_text()+'\n')
        with self.assertRaisesRegex(ValueError,'index changed'):
            trace_action(self.root/'output',session='record_fixture',sequence=42,row=0)

    def test_query_file_created_once_and_wrong_session_rejected(self):
        self.assertTrue(self.build()['passed']);path=self.root/'query.json'
        q=trace_action(self.root/'output',session='record_fixture',sequence=42,row=0,output=path)
        self.assertEqual(q['output'],str(path));self.assertTrue(path.exists())
        with self.assertRaises(FileExistsError):trace_action(self.root/'output',session='record_fixture',sequence=42,row=0,output=path)
        with self.assertRaises(ValueError):trace_action(self.root/'output',session='foreign',sequence=42,row=0)


if __name__=='__main__':unittest.main()
