"""P0.6 将原始预测/缓冲/参考/编码/历史反馈编译成可追溯离线记录。

不重跑推理或IK，不打开CAN，不把编码、历史反馈或控制器到位谓词写成执行成功。
按来源阶段追加而非假装实时采集；每个事件保留原始可用时间。
"""
from bisect import bisect_right
from collections import Counter
import datetime
import hashlib
import json
from pathlib import Path

import numpy as np
from openarm_control.policy.limits import POLICY_MAX_AGE_NS

from openarm_control.policy.buffer_binding import load_buffer
from openarm_control.recording.execution_journal import ExecutionJournal,canonical,digest,verify_journal
from openarm_control.policy.ingress import verify_model
from openarm_control.sensing.observations import validate_payload


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def read_json(path):return json.loads(Path(path).read_text(encoding='utf-8'))
def read_lines(path):return [json.loads(x) for x in Path(path).read_text(encoding='utf-8').splitlines()]


def action_key(source,row):
    identity={k:source[k] for k in ('session','sequence','generation','observation_ns')}
    if type(row) is not int or not 0<=row<10:raise ValueError('Invalid model action row')
    return 'a_'+digest(identity|dict(row=row))


def source_from_gripper(source):
    return dict(session=source['session'],sequence=source['sequence'],
                generation=source['observation_generation'],observation_ns=source['observation_ns'])


def reconstruct_buffer(trace,chunks,*,session,max_age):
    """重放冻结纯缓冲，逐行还原未消费原因；不改动旧组件或原日志。"""
    frozen=load_buffer();buffer=frozen.RollingShadow(session,diagnostic_max_age_ns=max_age)
    rows={(seq,i):dict(buffer_disposition=None,buffer_tick_ns=None,reason=None,
                      buffer_disposition_ns=None,buffer_cause_kind=None,buffer_cause_sequence=None)
          for seq in chunks for i in range(10)}
    ticks=[];admissions=set();consumed=set();requests=set()
    for event in trace:
        if event.get('session')!=session:raise ValueError('Mixed ingress sessions')
        kind=event['kind'];drops=[]
        if kind=='request_registered':
            seq=event['sequence']
            if seq not in chunks or seq in requests:raise ValueError('Unknown/duplicate request')
            if any(event[k]!=chunks[seq]['receipt'][k] for k in ('generation','observation_ns')):
                raise ValueError('Request identity changed')
            requests.add(seq)
        elif kind=='response_admission':
            seq=event['sequence']
            if seq not in requests or seq in admissions:raise ValueError('Unrequested/duplicate admission')
            chunk=chunks[seq];receipt=chunk['receipt']
            if any(event[k]!=receipt[k] for k in ('sequence','session','generation','observation_ns','received_ns')):
                raise ValueError('Admission identity changed')
            if event['payload_sha256']!=chunk['payload_sha256']:raise ValueError('Observation payload digest mismatch')
            age=event['accepted_ns']-event['observation_ns']
            if (event['source_age_ns']!=age or event['received_ns']>event['accepted_ns']
                    or type(event['accepted_to_buffer']) is not bool
                    or event['accepted_to_buffer']!=(0<=age<=max_age)):
                raise ValueError('Admission age or decision mismatch')
            admissions.add(seq)
            if event['accepted_to_buffer']:
                pending=buffer.pending;before=len(buffer.superseded)
                c=frozen.Chunk.from_response(session,receipt,chunk['actions'])
                buffer.offer(c,event['accepted_ns'])
                drops=[(s,indices,'pending_replaced_by_new_prediction') for s,indices in buffer.superseded[before:]]
                if drops and pending is None:raise ValueError('Impossible pending replacement')
            else:drops=[(seq,list(range(10)),event['reason'])]
        elif kind in ('hold','action_shadow'):
            if event['diagnostic_age_limit_ns']!=max_age:raise ValueError('Changed source age limit')
            active=buffer.active;pending=buffer.pending;before=len(buffer.superseded)
            switched=pending is not None and (active is None or buffer.row>=5)
            expected=buffer.tick(event['tick_ns'])
            if any(event.get(k)!=v for k,v in expected.items()):raise ValueError('Recorded buffer decision differs from frozen replay')
            for seq,indices in buffer.superseded[before:]:
                replaced=switched and active is not None and seq==active.sequence
                drops.append((seq,indices,'active_tail_replaced_by_new_prediction' if replaced else 'unconsumed_tail_expired'))
            if kind=='action_shadow':
                seq=event['sequence'];i=event['row'];key=(seq,i)
                if key in consumed or key not in rows:raise ValueError('Duplicate/unknown consumed model row')
                receipt=chunks[seq]['receipt']
                if event['generation']!=receipt['generation'] or event['payload_sha256']!=chunks[seq]['payload_sha256']:
                    raise ValueError('Consumed source identity changed')
                rows[key].update(buffer_disposition='consumed',buffer_tick_ns=event['tick_ns'],
                    buffer_disposition_ns=event['tick_ns'],buffer_cause_kind='buffer_tick')
                consumed.add(key)
            ticks.append(dict(event=event,dropped_rows=drops))
        else:raise ValueError('Unknown ingress event kind')
        for seq,indices,reason in drops:
            for i in indices:
                row=rows[(seq,i)]
                if row['buffer_disposition'] is not None:raise ValueError('Model row received two terminal buffer dispositions')
                row.update(buffer_disposition='not_consumed',reason=reason,
                    buffer_disposition_ns=event['tick_ns'] if kind in ('hold','action_shadow') else event['accepted_ns'],
                    buffer_cause_kind='buffer_tick' if kind in ('hold','action_shadow') else 'response_admission',
                    buffer_cause_sequence=event.get('sequence') if kind=='response_admission' else None)
    if admissions!=set(chunks):raise ValueError('Missing model response admission')
    for row in rows.values():
        if row['buffer_disposition'] is None:
            row.update(buffer_disposition='not_consumed',reason='unused_at_record_end',
                buffer_disposition_ns=max(e.get('tick_ns',e.get('accepted_ns',e.get('queued_ns',0))) for e in trace),
                buffer_cause_kind='buffer_record_end')
    return ticks,rows


def build_execution_records(*,recording,ingress_trace,controller_run,feedback_log,output):
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    journal=None
    summary=dict(schema='pi05_execution_record_summary_v1',passed=False,
        scope='offline_counterfactual_provenance_join',recorded_at_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
        frames_transmitted=0,can_opened=False,hardware_control=False,execution_eligible=False,
        actual_reached=None,new_inference_requests=0,autodl_used=False,error=None)
    try:
        recording=Path(recording).resolve();controller_run=Path(controller_run).resolve()
        ingress_trace=Path(ingress_trace).resolve();feedback_log=Path(feedback_log).resolve()
        trace=read_lines(ingress_trace);controller=read_json(controller_run/'summary.json')
        summary.update(source_run_passed=controller['passed'],source_run_error=controller.get('error'))
        stage_files=[controller_run/n for n in ('causal_segments.jsonl','encoded_vectors.jsonl')]
        segments=read_lines(stage_files[0]) if stage_files[0].exists() else []
        commands=read_lines(stage_files[1]) if stage_files[1].exists() else []
        if controller['passed'] and (not segments or not commands):raise ValueError('Successful source lacks reference/encoded records')
        if any(controller.get(k)!=v for k,v in {'frames_transmitted':0,'hardware_control':False,'execution_eligible':False}.items()):
            raise ValueError('Offline records cannot certify a transmission')
        if controller['input_trace_sha256']!=sha(ingress_trace) or controller['feedback_log_sha256']!=sha(feedback_log):
            raise ValueError('Controller input hashes differ from selected source files')
        original=read_json(recording/'summary.json');receipts=original['policy_responses']
        if not receipts or len({r['session'] for r in receipts})!=1:raise ValueError('Single recorded model session required')
        session=receipts[0]['session'];observation_events={r['sequence']:r for r in read_lines(recording/'observation_events.jsonl') if r.get('event')=='observation'}
        requests={r['sequence']:r for r in trace if r['kind']=='request_registered'}
        chunks={};artifacts=[recording/'summary.json',recording/'observation_events.jsonl',ingress_trace,
            feedback_log,controller_run/'summary.json']+[p for p in stage_files if p.exists()]
        for receipt in receipts:
            verify_model(receipt['model_metadata']);seq=receipt['sequence'];obs=observation_events[seq];request=requests[seq]
            if seq in chunks:raise ValueError('Duplicate model response')
            if obs['oldest_source_ns']!=receipt['observation_ns']:raise ValueError('Observation source time changed')
            times=[receipt['observation_ns'],obs['created_ns'],request['queued_ns'],receipt['worker_read_ns'],receipt['before_send_ns'],receipt['received_ns']]
            if times!=sorted(times):raise ValueError('Model source clock order changed')
            payload=recording/f'request_{seq}.npz';actions_file=recording/f'actions_{seq}.npy'
            if Path(request['input_path']).resolve()!=payload.resolve():raise ValueError('Recorded request payload path changed')
            validate_payload(payload);actions=np.load(actions_file,allow_pickle=False)
            if actions.shape!=(10,7) or not np.isfinite(actions).all():raise ValueError('Expected complete finite10x7 model response')
            chunks[seq]=dict(receipt=receipt,observation=obs,request=request,actions=actions.tolist(),
                             payload=payload,payload_sha256=sha(payload),actions_file=actions_file)
            artifacts.extend([payload,actions_file])
        ages={r['diagnostic_age_limit_ns'] for r in trace if r['kind'] in ('hold','action_shadow')}
        if len(ages)!=1 or not 0<next(iter(ages))<=POLICY_MAX_AGE_NS:raise ValueError('Ambiguous/relaxed source age gate')
        ticks,dispositions=reconstruct_buffer(trace,chunks,session=session,max_age=next(iter(ages)))
        # 输入先绑定摘要；记录编译不改写任何输入，也不重做已通过的推理/IK。
        manifest=dict(schema='pi05_execution_input_manifest_v1',artifacts=[dict(path=str(p),sha256=sha(p),bytes=p.stat().st_size) for p in artifacts],
            controller_source_plan_sha256=controller['source_plan_sha256'],session=session,
            absent_stage_files=[str(p) for p in stage_files if not p.exists()],
            append_order='offline_source_stages_not_live_acquisition',feedback_relation='archived_independent_of_new_commands')
        with (output/'input_manifest.json').open('x',encoding='utf-8') as f:f.write(canonical(manifest)+'\n')
        journal=ExecutionJournal(output/'execution_records.jsonl')
        journal.append('recording_scope',0,dict(input_manifest_sha256=sha(output/'input_manifest.json'),
            session=session,clock_rule=manifest['append_order'],hardware_control=False,frames_transmitted=0,
            actual_reached=None,controller_run_passed=controller['passed']))
        source_ids={};model_ids={};row_index={};row_key={}
        for seq,chunk in chunks.items():
            receipt=chunk['receipt'];source={k:receipt[k] for k in ('session','sequence','generation','observation_ns')}
            with np.load(chunk['payload'],allow_pickle=False) as z:
                payload_state=dict(model_state=z['model_state'].tolist(),raw_motor_rad=z['raw_motor_rad'].tolist(),
                    images={k:dict(shape=list(z[k].shape),dtype=str(z[k].dtype),pixel_sha256=hashlib.sha256(z[k].tobytes()).hexdigest()) for k in ('main_rgb','wrist_rgb')})
            source_ids[seq]=journal.append('observation_snapshot',chunk['observation']['created_ns'],dict(
                identity=source,observation_metadata=chunk['observation'],payload_path=str(chunk['payload']),
                payload_sha256=chunk['payload_sha256'],payload=payload_state,request=chunk['request'],
                prompt_provenance='archived_placeholder_not_a_new_task_prompt'))
            model_ids[seq]=journal.append('model_response',receipt['received_ns'],dict(identity=source,
                receipt=receipt,raw_model_actions=chunk['actions'],actions_file_sha256=sha(chunk['actions_file']),
                checkpoint_output='already_unnormalized_no_second_denormalization'),[source_ids[seq]])
            for i,raw in enumerate(chunk['actions']):
                key=action_key(source,i);row_key[(seq,i)]=key
                clipped=np.clip(raw[:6],-1.,1.);native=(clipped*np.array([.05]*3+[.5]*3)).tolist()
                row_index[key]=dict(action_id=key,identity=source|dict(row=i),raw_model_action=raw,
                    arm_clipped_unit_action=clipped.tolist(),native_translation_m=native[:3],
                    native_left_rotation_vector_rad=native[3:],gripper_model_value=raw[6],
                    gripper_semantics='positive_close_negative_open_abs_le_1e-6_hold',
                    **dispositions[(seq,i)],reference_disposition='not_buffer_consumed',
                    buffer_event_id=None,buffer_disposition_event_id=None,response_admission_event_id=None,
                    reference_event_id=None,native_arm_encode_event_ids=[],
                    brake_encode_event_ids=[],gripper_intent_admission_event_id=None,
                    gripper_transaction_encode_event_ids=[],latest_gripper_intent_encode_event_ids=[],
                    encoded=False,transmitted=False,actual_reached=None,
                    reached_evidence='none_new_commands_were_not_executed')
        admission_ids={}
        for event in trace:
            if event['kind']!='response_admission':continue
            seq=event['sequence']
            superseded=[dict(sequence=s,row=i) for (s,i),v in dispositions.items()
                if v['reason']=='pending_replaced_by_new_prediction' and v['buffer_cause_sequence']==seq]
            parents=[model_ids[seq]]+[admission_ids[x['sequence']] for x in superseded]
            admission_ids[seq]=journal.append('response_admission',event['accepted_ns'],
                dict(original_event=event,superseded_pending_rows=superseded),parents)
        tick_ids={};tick_by_time={}
        for tick in ticks:
            event=tick['event'];t=event['tick_ns'];parents=[]
            if t in tick_ids:raise ValueError('Duplicate buffer tick')
            if event['kind']=='action_shadow':parents.append(admission_ids[event['sequence']])
            parents.extend(admission_ids[s] for s,_,_ in tick['dropped_rows'])
            identity=journal.append('buffer_tick',t,dict(original_event=event,dropped_rows=tick['dropped_rows']),parents)
            tick_ids[t]=identity;tick_by_time[t]=event
            if event['kind']=='action_shadow':row_index[row_key[(event['sequence'],event['row'])]]['buffer_event_id']=identity
        end_ns=max(e.get('tick_ns',e.get('accepted_ns',e.get('queued_ns',0))) for e in trace)
        unused=[row_key[k] for k,v in dispositions.items() if v['buffer_cause_kind']=='buffer_record_end']
        buffer_end_id=journal.append('buffer_record_end',end_ns,
            dict(unused_action_ids=unused,meaning='end_of_selected_trace_not_hardware_stop'),
            ([tick_ids[ticks[-1]['event']['tick_ns']]] if ticks else [])+
            [admission_ids[row_index[key]['identity']['sequence']] for key in unused])
        for item in row_index.values():
            item['response_admission_event_id']=admission_ids[item['identity']['sequence']]
            cause=item['buffer_cause_kind']
            item['buffer_disposition_event_id']=(tick_ids[item['buffer_disposition_ns']] if cause=='buffer_tick' else
                admission_ids[item['buffer_cause_sequence']] if cause=='response_admission' else buffer_end_id)
        # 每份反馈按原可用时间选择，最老轴时间只用于年龄检查，不冒充可用时间。
        first=min([s['published_ns'] for s in segments] or [t['event']['tick_ns'] for t in ticks])
        last=max([c['timestamp_ns'] for c in commands] or [s['published_ns'] for s in segments]
                 or [t['event']['tick_ns'] for t in ticks])
        feedback_rows=[];previous=-1
        with feedback_log.open(encoding='utf-8') as f:
            for line_number,line in enumerate(f,1):
                row=json.loads(line);now=row['timestamp_ns']
                if now<=previous:raise ValueError('Feedback availability timestamps not strictly increasing')
                previous=now
                if now>max(last,segments[-1]['end_ns'] if segments else last):break
                if now>=first-200_000_000:feedback_rows.append((row,line_number))
        available=[r['timestamp_ns'] for r,_ in feedback_rows];feedback_ids={}
        def select_feedback(now,exact=False):
            index=bisect_right(available,now)-1
            if index<0:raise ValueError('Required feedback not yet available')
            row,line=feedback_rows[index];state=row['feedback'];stamp=state['timestamp_ns']
            if exact and row['timestamp_ns']!=now:raise ValueError('Missing exact controller feedback record')
            if (state['session']!=session or state['interface']!='can1' or state['owner']!='openarm_left_runtime'
                    or not 0<=now-stamp<=100_000_000
                    or any(type(t) is not int or t>now for t in state.get('axis_timestamp_ns',[stamp]*8))):
                raise ValueError('Wrong/expired/future feedback provenance')
            for name in ('qpos_rad','qvel_rad_s','qtorque_nm'):
                values=np.asarray(state[name],float)
                if values.shape!=(8,) or not np.isfinite(values).all():raise ValueError('Invalid eight-axis feedback')
            return row,line
        needed={}
        for now,exact in [(s['published_ns'],False) for s in segments]+[(c['timestamp_ns'],True) for c in commands]:
            row,line=select_feedback(now,exact);needed[row['timestamp_ns']]=(row,line)
        for now,(row,line) in sorted(needed.items()):
            feedback_ids[now]=journal.append('historical_feedback',now,dict(state=row['feedback'],
                source_file=str(feedback_log),source_line=line,available_ns=now,
                relation_to_new_commands='independent_archive_not_result_of_new_encoding'))
        ref_ids={};publications=[]
        for segment in segments:
            now=segment['published_ns'];r=segment['reference'];event=tick_by_time[now]
            if now in ref_ids or (publications and now<=publications[-1]):raise ValueError('Reference publications unordered/duplicated')
            if segment['start_ns']!=now or segment['end_ns']<=now or r['session']!=session:raise ValueError('Invalid forward reference identity')
            feedback,_=select_feedback(now)
            if r['feedback_ns']!=feedback['feedback']['timestamp_ns'] or r['feedback_age_ns']!=now-r['feedback_ns']:
                raise ValueError('Reference feedback link mismatch')
            reason=segment.get('source_suppression_reason')
            if event['kind']=='action_shadow':
                key=row_key[(event['sequence'],event['row'])];item=row_index[key]
                if (r['sequence']!=event['sequence'] or r['row']!=event['row']
                        or r['observation_generation']!=event['generation'] or r['observation_ns']!=event['observation_ns']):
                    raise ValueError('Reference model row identity mismatch')
                if reason:
                    if (reason!='insufficient_source_age_for_entire_forward_segment' or r['source_kind']!='hold'
                            or segment['end_ns']-event['observation_ns']<=POLICY_MAX_AGE_NS):
                        raise ValueError('Unproven reference suppression reason')
                    item['reference_disposition']='suppressed_forward_age_brake_only'
                else:
                    if (r['source_kind']!='action_shadow' or r['original_action']!=item['raw_model_action']
                            or not np.allclose(r['native_delta'],item['native_translation_m']+item['native_left_rotation_vector_rad'],rtol=0,atol=1e-12)):
                        raise ValueError('Raw/native action mapping mismatch')
                    item['reference_disposition']='native_reference_generated'
            elif r['source_kind']!='hold' or reason is not None:raise ValueError('Missing prediction became a model action')
            ref_ids[now]=journal.append('continuous_reference',now,segment,
                [tick_ids[now],feedback_ids[feedback['timestamp_ns']]])
            publications.append(now)
            if event['kind']=='action_shadow':item['reference_event_id']=ref_ids[now]
        maximum_sample_error=0.;transaction_deadlines={};last_fresh=0;last_latest_key=None
        command_ids=[];native_encoded=set();brake_encoded=set()
        for command in commands:
            now=command['timestamp_ns'];j=bisect_right(publications,now)-1
            if j<0 or (command_ids and now<=last_command_time):raise ValueError('Encoding clock is unordered/future')
            segment=segments[j];r=segment['reference'];event=tick_by_time[segment['published_ns']]
            if not segment['start_ns']<=now<=segment['end_ns']:raise ValueError('Encoded reference interval expired')
            if command['reference_published_ns']!=segment['published_ns'] or command['reference_source_kind']!=r['source_kind']:
                raise ValueError('Encoding reference link mismatch')
            if command.get('sequence')!=r.get('sequence') or command.get('row')!=r.get('row'):
                raise ValueError('Encoded model row changed')
            if command.get('frames_transmitted')!=0 or command.get('hardware_control') is not False or command.get('execution_eligible') is not False:
                raise ValueError('Encoding is not a transmit acknowledgement')
            t=(now-segment['start_ns'])/1e9
            q=np.array(r['reference_start_raw'])+np.array(r['reference_velocity_start_raw'])*t+.5*np.array(r['reference_acceleration_raw'])*t*t
            error=float(np.max(np.abs(q-np.array(command['sampled_reference_raw'][:7]))));maximum_sample_error=max(maximum_sample_error,error)
            if error>1e-9:raise ValueError('Encoded arm reference differs from published interpolation')
            if len(command['packets'])!=8 or [p['motor_id'] for p in command['packets']]!=list(range(1,9)):
                raise ValueError('Incomplete SDK vector')
            for i,packet in enumerate(command['packets']):
                if len(bytes.fromhex(packet['payload_hex']))!=8 or not np.isfinite(packet['nominal_nm']):raise ValueError('Invalid SDK packet record')
                if abs(packet['nominal_nm'])>command['command_budget_nm'][i]+1e-9:raise ValueError('Recorded command exceeds budget')
            feedback,_=select_feedback(now,True);parents=[ref_ids[segment['published_ns']],feedback_ids[feedback['timestamp_ns']]]
            gripper=command.get('persistent_gripper');origin_key=latest_key=None
            if gripper:
                for field in ('transaction_origin','latest_source'):
                    source=gripper.get(field)
                    if source is not None:
                        key=action_key(source_from_gripper(source),source['row'])
                        if key not in row_index or row_index[key]['reference_disposition']!='native_reference_generated':
                            raise ValueError('Gripper intent lacks an admitted native source row')
                        if row_index[key]['buffer_tick_ns']>now:
                            raise ValueError('Future gripper source row linked to an earlier encoding')
                        parents.append(row_index[key]['buffer_event_id'])
                        if field=='transaction_origin':origin_key=key
                        else:latest_key=key
                if origin_key:
                    deadline=gripper['transaction_deadline_ns']
                    if type(deadline) is not int or not now<=deadline<=now+90_000_000_000:
                        raise ValueError('Invalid gripper transaction deadline')
                    if origin_key in transaction_deadlines and transaction_deadlines[origin_key]!=deadline:
                        raise ValueError('Repeated gripper intent renewed the same transaction')
                    transaction_deadlines[origin_key]=deadline
                if gripper['fresh_rows'] not in (last_fresh,last_fresh+1):raise ValueError('Missing gripper admission record')
                fresh=gripper['fresh_rows']>last_fresh
                current_key=row_key[(event['sequence'],event['row'])] if event['kind']=='action_shadow' else None
                if (fresh and (latest_key==last_latest_key or latest_key!=current_key or r['source_kind']!='action_shadow')
                        or not fresh and latest_key!=last_latest_key):
                    raise ValueError('Gripper admission does not match the current model row')
                if latest_key and 'latest_model_action' in gripper:
                    if gripper['latest_model_action']!=row_index[latest_key]['gripper_model_value']:
                        raise ValueError('Recorded gripper model value changed')
            record=journal.append('sdk_encoding',now,dict(command=command,
                command_facts=dict(encoded=True,transmitted=False,actual_reached=None,
                    reached_evidence=None,controller_predicate_is_not_physical_evidence=True),
                gripper_transaction_action_id=origin_key,latest_gripper_intent_action_id=latest_key),parents)
            command_ids.append(record);last_command_time=now
            if event['kind']=='action_shadow':
                key=row_key[(event['sequence'],event['row'])];item=row_index[key];item['encoded']=True
                field='native_arm_encode_event_ids' if r['source_kind']=='action_shadow' else 'brake_encode_event_ids'
                item[field].append(record)
                (native_encoded if r['source_kind']=='action_shadow' else brake_encoded).add(key)
            if origin_key:row_index[origin_key]['gripper_transaction_encode_event_ids'].append(record)
            if latest_key:
                row_index[latest_key]['latest_gripper_intent_encode_event_ids'].append(record)
                if gripper['fresh_rows']>last_fresh:
                    row_index[latest_key]['gripper_intent_admission_event_id']=record
            if gripper:last_fresh=gripper['fresh_rows'];last_latest_key=latest_key
        if controller['controller_vectors']!=len(commands):raise ValueError('Controller summary/vector count mismatch')
        for item in row_index.values():
            if item['buffer_disposition']=='consumed' and item['reference_event_id'] is None:
                item['reference_disposition']='buffer_consumed_no_reference_in_selected_run'
            item['encoding_disposition']=('native_action_encoded' if item['native_arm_encode_event_ids'] else
                'suppressed_action_only_brake_encoded' if item['brake_encode_event_ids'] else 'no_encoding_for_this_model_row')
            journal.append('model_row_disposition',item['identity']['observation_ns'],item,
                [model_ids[item['identity']['sequence']],item['buffer_disposition_event_id']]+
                ([item['reference_event_id']] if item['reference_event_id'] else []))
        journal.append('controller_record_end',last,dict(
            original_controller_passed=controller['passed'],original_controller_error=controller.get('error'),
            original_stop_context=controller.get('gripper_at_stop'),fault_time_ns=None,
            event_time_provenance='last_available_record_time_not_actual_fault_time',
            frames_transmitted=0,actual_reached=None,stop_reason_provenance='selected_controller_summary',
            record_end_does_not_imply_hardware_stopped=True),command_ids[-1:])
        journal.close();journal=None
        checked=verify_journal(output/'execution_records.jsonl')
        # 编译期间源文件也不能改变；失败时保留部分记录并明确给出failed摘要。
        if any(sha(a['path'])!=a['sha256'] for a in manifest['artifacts']):raise ValueError('Input changed during record compilation')
        with (output/'action_index.jsonl').open('x',encoding='utf-8') as f:
            for item in row_index.values():f.write(canonical(item)+'\n')
        counts=Counter(x['reason'] for x in row_index.values() if x['buffer_disposition']!='consumed')
        summary.update(passed=True,session=session,model_chunks=len(chunks),original_model_rows=len(row_index),
            buffered_rows_consumed=sum(x['buffer_disposition']=='consumed' for x in row_index.values()),
            unconsumed_row_reasons=dict(counts),native_model_rows_encoded=len(native_encoded),
            suppressed_model_rows_brake_encoded=len(brake_encoded),encoded_vectors=len(commands),
            sdk_packets_recorded=sum(len(c['packets']) for c in commands),feedback_snapshots=len(needed),
            reference_segments=len(segments),buffer_ticks=len(ticks),gripper_transactions=len(transaction_deadlines),
            gripper_intent_admissions=last_fresh,maximum_reference_join_error_rad=maximum_sample_error,
            journal=checked,records_sha256=sha(output/'execution_records.jsonl'),
            action_index_sha256=sha(output/'action_index.jsonl'),input_manifest_sha256=sha(output/'input_manifest.json'),
            source_run_passed=controller['passed'],source_run_error=controller.get('error'),
            coverage='All model rows have terminal buffer disposition; encoded/transmitted/reached kept separate',
            runtime_streaming_integrated=False)
        report=['# P0.6 离线执行记录','',
            f'记录核对通过：{len(chunks)}批/{len(row_index)}行模型原值；消费{summary["buffered_rows_consumed"]}行，原生动作编码{len(native_encoded)}行，抑制后仅制动编码{len(brake_encoded)}行。',
            f'共{len(commands)}组SDK编码、{summary["sdk_packets_recorded"]}个包；实际发送0帧，实际到位为未知（没有执行新命令的证据）。',
            '','旧反馈只作为反事实计算输入。夹爪持续事务保留原始来源，控制器到位标志不等于实机到位。',
            '','|序号|原始行数|缓冲消费|原生编码|抑制后制动编码|未消费原因|','|---|---:|---:|---:|---:|---|']
        for seq in chunks:
            items=[i for i in row_index.values() if i['identity']['sequence']==seq]
            report.append(f'|{seq}|10|{sum(i["buffer_disposition"]=="consumed" for i in items)}|{sum(bool(i["native_arm_encode_event_ids"]) for i in items)}|{sum(bool(i["brake_encode_event_ids"]) for i in items)}|{dict(Counter(i["reason"] for i in items if i["reason"]))}|')
        (output/'REPORT.md').write_text('\n'.join(report)+'\n',encoding='utf-8')
    except Exception as exc:
        summary['error']=repr(exc)
    finally:
        if journal is not None:journal.close()
        with (output/'summary.json').open('x',encoding='utf-8') as f:json.dump(summary,f,ensure_ascii=False,indent=2,allow_nan=False)
    return summary


def trace_action(records,*,session,sequence,row,output=None):
    """按原会话/序号/行查询；返回实际事件，验证摘要后不重跑控制。"""
    directory=Path(records);summary=read_json(directory/'summary.json')
    if not summary['passed']:raise ValueError('Selected record compilation did not pass')
    if sha(directory/'input_manifest.json')!=summary['input_manifest_sha256']:raise ValueError('Input manifest changed')
    if sha(directory/'action_index.jsonl')!=summary['action_index_sha256']:raise ValueError('Action index changed')
    verify_journal(directory/'execution_records.jsonl',expected_file_sha256=summary['records_sha256'])
    matches=[r for r in read_lines(directory/'action_index.jsonl') if r['identity']['session']==session
             and r['identity']['sequence']==sequence and r['identity']['row']==row]
    if len(matches)!=1:raise ValueError('Action source is absent or ambiguous')
    action=matches[0]
    events=read_lines(directory/'execution_records.jsonl');by_id={e['event_id']:e for e in events}
    wanted=set(action['native_arm_encode_event_ids']+action['brake_encode_event_ids'])
    wanted.update(x for x in [action['buffer_event_id'],action['buffer_disposition_event_id'],
        action['response_admission_event_id'],action['reference_event_id'],action['gripper_intent_admission_event_id']] if x)
    # 查询默认展开该行直接计算的父链；持久夹爪的后续700余帧仍以可索引ID保存，
    # 不把它们误写成该行臂部动作被重复消费700次。
    pending=list(wanted)
    while pending:
        current=pending.pop()
        for parent in by_id[current]['parents']:
            if parent not in wanted:wanted.add(parent);pending.append(parent)
    if not wanted:
        # 未消费行也必须能回溯观测与完整原始预测。
        for e in events:
            if e['kind']=='model_row_disposition' and e['data']['action_id']==action['action_id']:
                pending=list(e['parents']);wanted.update(pending)
                while pending:
                    for parent in by_id[pending.pop()]['parents']:
                        if parent not in wanted:wanted.add(parent);pending.append(parent)
                break
    result=dict(passed=True,action=action,events=[e for e in events if e['event_id'] in wanted],
                frames_transmitted=0,actual_reached=None)
    if output is not None:
        with Path(output).open('x',encoding='utf-8') as f:json.dump(result,f,ensure_ascii=False,indent=2,allow_nan=False)
        return dict(passed=True,output=str(output),action_id=action['action_id'],
                    related_events=len(result['events']),frames_transmitted=0,actual_reached=None)
    return result
