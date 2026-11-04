"""独立核对已完成P0.4c记录；只读文件，不访问CAN、相机、网络或推理。"""
from collections import Counter
import datetime
import hashlib
import json
from pathlib import Path

import numpy as np

from execution_journal import verify_journal
from ingress import PolicyIngress,verify_model
from observations import read_published,sha256


def audit_live_shadow(run,output):
    run=Path(run).resolve();output=Path(output).resolve();output.mkdir(parents=True,exist_ok=False)
    summary=json.loads((run/'summary.json').read_text());camera=summary['camera_pipeline'];owner=summary['query_owner']
    if not summary['passed']:raise ValueError('A failed source run cannot become passed by auditing')
    session=summary['session'];trace_path=run/'pipeline/buffer/ingress_trace.jsonl'
    trace=[json.loads(l) for l in trace_path.read_text().splitlines()]
    chain=verify_journal(run/'owner/readonly_events.jsonl')
    owner_rows=[json.loads(l) for l in (run/'owner/readonly_events.jsonl').read_text().splitlines()]
    states={r['data']['feedback']['timestamp_ns']:r['data']['feedback'] for r in owner_rows}
    assert len(states)==chain['records']==owner['distinct_snapshots']
    for state in states.values():
        assert state['session']==session and state['motor_status_codes']==[0]*8
        assert state['timestamp_ns']==min(state['axis_timestamp_ns'])
    # 核对所有生产快照，而不只核对最终被模型选中的五份。
    observations={};file_hashes={}
    for path in (run/'pipeline/observations').glob('observation_*.json'):
        observation=read_published(path);metadata=json.loads(path.read_text())
        assert observation.session==session and observation.source_mode=='owner_frame_snapshot'
        stamps=metadata['source_timestamps_ns'];feedback=states[stamps[2]]
        assert observation.observation_ns==min(stamps) and observation.generation==feedback['generation']
        with np.load(observation.input_path,allow_pickle=False) as payload:
            assert np.array_equal(payload['raw_motor_rad'],feedback['qpos_rad'])
            assert payload['main_rgb'].shape==payload['wrist_rgb'].shape==(224,224,3)
        observations[observation.sequence]=(observation,metadata)
        file_hashes[str(path.relative_to(run))]=sha256(path)
        file_hashes[str(observation.input_path.relative_to(run))]=observation.payload_sha256
    assert len(observations)==camera['producer_snapshots']
    pipeline=PolicyIngress(session,diagnostic_max_age_ns=camera['diagnostic_max_source_age_ns'])
    requests={};receipts={};admissions={};consumed=[];discards=[];ticks=[];response_stats=[]
    def capture_discards(before,stamp,cause):
        for seq,rows in pipeline.buffer.superseded[before:]:
            discards.append(dict(sequence=seq,rows=rows,event_time_ns=stamp,cause=cause))
    for event in trace:
        kind=event['kind']
        if kind=='worker_handshake':verify_model(event['metadata'])
        elif kind=='request_registered':
            seq=event['sequence'];assert seq not in requests
            observation,metadata=observations[seq]
            assert sha256(event['input_path'])==observation.payload_sha256==event['payload_sha256']
            request=pipeline.register(observation,event['queued_ns'])
            for key in observation.identity():assert request[key]==event[key]
            requests[seq]=event
            file_hashes[str(Path(event['input_path']).relative_to(run))]=observation.payload_sha256
        elif kind=='response_received':
            receipt=event['receipt'];seq=receipt['sequence'];assert seq in requests and seq not in receipts
            verify_model(receipt['model_metadata']);actions_path=run/f'pipeline/buffer/actions_{seq}.npy'
            actions=np.load(actions_path,allow_pickle=False)
            assert actions.shape==(10,7) and np.isfinite(actions).all()
            assert np.array_equal(actions,np.asarray(event['original_actions']))
            assert sha256(actions_path)==event['actions_sha256']
            source=observations[seq][0]
            for key,value in source.identity().items():assert receipt[key]==value
            times=[source.observation_ns,source.created_ns,requests[seq]['queued_ns'],
                receipt['worker_read_ns'],receipt['before_send_ns'],receipt['received_ns'],event['handled_ns']]
            assert times==sorted(times)
            assert abs(receipt['roundtrip_ms']-(receipt['received_ns']-receipt['before_send_ns'])/1e6)<1e-6
            receipts[seq]=receipt
            file_hashes[str(actions_path.relative_to(run))]=event['actions_sha256']
        elif kind=='response_admission':
            seq=event['sequence'];assert seq in receipts and seq not in admissions
            before=len(pipeline.buffer.superseded)
            rebuilt=pipeline.accept(receipts[seq],np.load(run/f'pipeline/buffer/actions_{seq}.npy').tolist(),event['accepted_ns'])
            assert rebuilt==event
            capture_discards(before,event['accepted_ns'],'pending_prediction_replaced')
            admissions[seq]=event
        elif kind in ('hold','action_shadow'):
            before=len(pipeline.buffer.superseded);inflight=pipeline.pending is not None
            rebuilt=dict(pipeline.tick(event['tick_ns']),request_inflight=inflight)
            assert rebuilt==event
            capture_discards(before,event['tick_ns'],event.get('reason','active_tail_replaced'))
            ticks.append(event)
            if kind=='action_shadow':consumed.append((event['sequence'],event['row']))
    assert len(requests)==len(receipts)==len(admissions)==camera['responses']>=3
    assert pipeline.pending is None and pipeline.accepted==camera['admitted_chunks']
    assert len(consumed)==len(set(consumed))==camera['shadow_action_rows'] and any(row>0 for _,row in consumed)
    all_rows={(seq,row) for seq in receipts for row in range(10)}
    discarded=[(d['sequence'],row) for d in discards for row in d['rows']]
    assert not set(consumed)&set(discarded)
    assert len(discarded)==len(set(discarded)) and set(consumed)|set(discarded)==all_rows
    for seq,receipt in receipts.items():
        waiting=[e for e in ticks if requests[seq]['queued_ns']<=e['tick_ns']<receipt['received_ns'] and e['request_inflight']]
        assert waiting,'No buffer ticks during an in-flight model request'
        response_stats.append(dict(sequence=seq,roundtrip_ms=receipt['roundtrip_ms'],
            server_infer_ms=receipt['server_timing']['infer_ms'],
            source_age_at_response_ms=(receipt['received_ns']-receipt['observation_ns'])/1e6,
            source_age_at_admission_ms=admissions[seq]['source_age_ns']/1e6,
            buffer_ticks_while_waiting=len(waiting),
            consumed_rows=[row for s,row in consumed if s==seq],
            discarded_rows=[row for s,row in discarded if s==seq]))
    counts=owner['frame_audit']['counts']
    assert not owner['frame_audit']['unexpected'] and not owner['frame_audit'].get('can_errors',[])
    assert sum(counts.get(k,0) for k in ['enable','disable','mit'])==summary['control_frames_transmitted']==0
    query_frames=counts['mode_query']+counts['state_query']
    assert owner['bus_after']['healthy'] and owner['bus_after']['writes_ok']==query_frames
    for direction in ('rx','tx'):
        assert owner['link_after']['stats64'][direction]['packets']-owner['link_before']['stats64'][direction]['packets']==query_frames
    assert owner['link_after']['linkinfo']['info_data']['state']=='ERROR-ACTIVE'
    assert not camera['worker_alive_after_close'] and not camera['source_errors'] and not summary['close_errors']
    assert all(s['error'] is None and s['frames']>=3 for s in camera['camera_streams'].values())
    file_hashes.update({str(path.relative_to(run)):sha256(path) for path in [run/'summary.json',trace_path,run/'owner/readonly_events.jsonl']})
    report=dict(schema='pi05_p0_4c_independent_audit_v1',passed=True,run=str(run),session=session,
        recorded_at_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
        producer_observations=len(observations),source_payloads_and_owner_stamps_verified=True,
        real_requests=len(requests),real_responses=len(receipts),original_action_rows=len(all_rows),
        consumed_rows=len(consumed),discarded_rows=len(discarded),unique_consumption=True,
        independent_buffer_replay_exact=True,discard_events=discards,per_response=response_stats,
        timing_statistics={key:dict(min=min(r[key] for r in response_stats),mean=float(np.mean([r[key] for r in response_stats])),
            max=max(r[key] for r in response_stats)) for key in ['roundtrip_ms','server_infer_ms','source_age_at_response_ms','source_age_at_admission_ms']},
        hold_reasons=dict(Counter(e['reason'] for e in ticks if e['kind']=='hold')),
        owner_journal=chain,query_frames=query_frames,control_frames=0,
        maximum_shadow_tick_gap_ms=camera['maximum_shadow_tick_gap_ms'],
        final_feedback_at_beijing=datetime.datetime.fromtimestamp(owner['final']['timestamp_ns']/1e9,datetime.timezone(datetime.timedelta(hours=8))).isoformat(),
        input_artifact_sha256=file_hashes,audit_source_sha256=sha256(__file__),
        hardware_control=False,actions_executed=0,physical_motion_qualified=False,
        source_timing_convention='row_zero_on_receipt_no_delay_compensation',
        limit_note='600ms shadow admission with unused rows discarded; no live reference/IK/actuation or grasp qualification')
    with (output/'summary.json').open('x',encoding='utf-8') as f:json.dump(report,f,ensure_ascii=False,indent=2,allow_nan=False)
    return report
