"""Analyze this completed pre-enable failure only; never open CAN or retry."""
import argparse,json
from pathlib import Path
from collections import Counter
from observations import sha256
from execution_journal import verify_journal
from encode_only import forbid_hardware_io


def analyze(run,post,output):
    run=Path(run);post=Path(post);out=Path(output);out.mkdir(parents=True,exist_ok=False)
    with forbid_hardware_io() as attempts:
        s=json.loads((run/'summary.json').read_text());p=json.loads(post.read_text())
        journal=run/'runtime_events.jsonl';events=[json.loads(x) for x in journal.read_text().splitlines()]
        checked=verify_journal(journal);assert checked['passed']
        counts=Counter(x['kind'] for x in events);audit=s['native_audit']['counts']
        fault=next(x for x in events if x['kind']=='runtime_fault')
        phases=[x['data']['next'] for x in events if x['kind']=='lifecycle_transition']
        assert fault['data']['phase']=='WATCHDOG_READY' and 'Local feedback expired' in fault['data']['error']
        assert counts['dispatch_prepared']==counts['dispatch_result']==0
        assert not set(phases)&{'PRELOADED','ENABLING','RAMPING','READY','RUNNING'}
        assert audit.get('mit',0)==audit.get('enable',0)==s['actual_can_frames']==0
        assert audit['disable']==24 and not s['native_audit']['unexpected'] and not s['native_audit']['errors']
        assert p['passed'] and p['final']['motor_status_codes']==[0]*8 and p['control_frames_transmitted']==0
        assert s['pipeline']['requests']==s['pipeline']['responses']==0
        r=dict(analysis_completed=True,hardware_qualification_passed=False,real_policy_motion_attempted=False,
            failure_phase='WATCHDOG_READY_before_preload_and_enable',fault=fault['data']['error'],
            motion_packets=0,enable_packets=0,watchdog_disable_packets=audit['disable'],
            original_owner_stop_unconfirmed_preserved=not s['owner']['disabled_confirmed'],
            post_attempt_independent_all_eight_disabled=True,post_attempt_distinct_snapshots=p['distinct_snapshots'],
            post_attempt_maximum_feedback_age_ms=p['maximum_publish_feedback_age_ms'],
            original_query_gap_max_ms=s['native_feedback_metrics']['max_request_gap_ms'],
            camera_frame_counts={n:v['frames'] for n,v in s['pipeline']['camera_streams'].items()},
            real_policy_requests=0,original_100ms_guard_preserved=True,automatic_retry=False,
            diagnosis='Disabled cache reset clears samples but does not reject old socket frames before NativeFeedback.latest freshness validation; only IncompleteFeedback is retried. The new epoch barrier is checked too late.',
            diagnosis_basis='Recorded phase/expiry plus inspection of the executed native_can.py and frozen NativeFeedback.latest; no new hardware reproduction.',
            next_step='Repair only the disabled pre-preload epoch filter and bounded fresh-eight-axis handshake; retain original100ms on active control and all other guards. No old component reruns.',
            hardware_io_attempts=attempts,source_sha256=sha256(__file__),
            inputs_sha256={str(f):sha256(f) for f in [run/'summary.json',journal,post]},journal=checked)
    (out/'summary.json').write_text(json.dumps(r,indent=2));print(json.dumps(r))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--run',required=True);p.add_argument('--post',required=True);p.add_argument('--output',required=True)
    a=p.parse_args();analyze(a.run,a.post,a.output)
