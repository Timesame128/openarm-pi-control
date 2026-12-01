"""P0.6 可复现离线验收；复用旧P0.5记录，不重新推理、IK或电机测试。"""
from contextlib import redirect_stdout
import datetime
import io
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import patch
import uuid

from encode_only import forbid_hardware_io
from execution_records import read_lines,sha
from main import main


def invoke(arguments):
    stream=io.StringIO()
    with patch.object(sys,'argv',['main.py']+arguments),redirect_stdout(stream):code=main()
    result=json.loads(stream.getvalue())
    if code or not result['passed']:raise ValueError('CLI record operation failed: '+str(result))
    return result


def verify():
    p=Path(__file__).resolve().parent;root=p.parent
    output=p/'runs'/('p0_6_final_'+datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%SZ')+'_'+uuid.uuid4().hex[:6])
    output.mkdir(parents=True,exist_ok=False)
    report=dict(schema='pi05_p0_6_offline_completion_v1',passed=False,output=str(output),
        recorded_at_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
        can_opened=False,frames_transmitted=0,new_inference_requests=0,autodl_used=False,
        physical_tracking_qualified=False,live_recording_owner_integrated=False,error=None)
    try:
        with forbid_hardware_io() as attempts:
            stream=io.StringIO();tests=unittest.defaultTestLoader.loadTestsFromNames(['test_execution_records','test_baseline'])
            result=unittest.TextTestRunner(stream=stream,verbosity=2).run(tests)
            (output/'tests.log').write_text(stream.getvalue(),encoding='utf-8')
            report.update(tests_run=result.testsRun,tests_passed=result.testsRun-len(result.errors)-len(result.failures),
                          tests_log=str(output/'tests.log'))
            if not result.wasSuccessful():raise ValueError('Tests failed; original tests.log preserved')
            records=output/'records'
            summary=invoke(['build-execution-records','--recording',str(root/'pi_left_policy_reconnect_20261027_i_58dtph/mission_20261027T013014Z_b4d3b4/observations'),
                '--ingress-trace',str(p/'runs/p0_2_final_20261027T122126Z_d16b8e/ingress_trace.jsonl'),
                '--controller-run',str(p/'runs/p0_5_final_20261027T151713Z_da3c73/historical_replay'),
                '--feedback-log',str(root/'pi_left_policy_reconnect_20261027_i_58dtph/mission_20261027T013014Z_b4d3b4/feedback_and_commands.jsonl'),
                '--output',str(records)])
            queries=[]
            for seq,row in [(358,0),(358,3),(98,0),(269,0)]:
                path=output/f'action_{seq}_{row}.json'
                invoke(['trace-action','--records',str(records),'--session',summary['session'],
                        '--sequence',str(seq),'--row',str(row),'--output',str(path)])
                value=json.loads(path.read_text());action=value['action']
                if action['buffer_disposition_event_id'] not in {e['event_id'] for e in value['events']}:
                    raise ValueError('Query does not expose the actual buffer disposition event')
                queries.append(dict(sequence=seq,row=row,query_file=str(path),related_events=len(value['events']),
                    buffer_disposition=action['buffer_disposition'],buffer_reason=action['reason'],
                    buffer_disposition_ns=action['buffer_disposition_ns'],
                    buffer_cause_kind=action['buffer_cause_kind'],
                    reference_disposition=action['reference_disposition'],encoding_disposition=action['encoding_disposition'],
                    native_arm_encodes=len(action['native_arm_encode_event_ids']),
                    gripper_transaction_encodes=len(action['gripper_transaction_encode_event_ids']),
                    transmitted=action['transmitted'],actual_reached=action['actual_reached']))
            rows=read_lines(records/'action_index.jsonl')
            if len(rows)!=50 or any(x['transmitted'] is not False or x['actual_reached'] is not None for x in rows):
                raise ValueError('Offline evidence was promoted to sent/achieved')
            if attempts:raise ValueError('Unexpected hardware I/O constructor attempt')
            report.update(passed=True,tests_scope='25 record/fault tests +7 baseline',
                records_summary=str(records/'summary.json'),records_file=str(records/'execution_records.jsonl'),
                action_index=str(records/'action_index.jsonl'),human_report=str(records/'REPORT.md'),
                input_manifest=str(records/'input_manifest.json'),record_counts=summary,
                action_query_examples=queries,all_fifty_rows_accounted=True,hardware_io_attempts=attempts,
                runtime_streaming_integrated=False,source_controller_was_not_rerun=True,
                next_step='P0.4b actual owner/lifecycle integration, offline first; keep AutoDL off until P0.4c')
    except Exception as exc:report['error']=repr(exc)
    report['source_sha256']={n:sha(p/n) for n in ['execution_journal.py','execution_records.py','main.py','test_execution_records.py','verify_p0_6.py']}
    with (output/'completion.json').open('x',encoding='utf-8') as f:json.dump(report,f,ensure_ascii=False,indent=2,allow_nan=False)
    print(json.dumps(report,ensure_ascii=False,allow_nan=False))
    return 0 if report['passed'] else 1


if __name__=='__main__':raise SystemExit(verify())
