"""Independent saved-trace continuity/limits/source audit; no live operations."""
import os
for n in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):os.environ[n] = '1'
import argparse
import json
from pathlib import Path
import numpy as np

from encode_only import forbid_hardware_io
from observations import sha256
from runtime_scope import DEG, canonical
from runtime_model_guard import range_times
from scoped_references import polynomial_value


def audit(plan_directory, output):
    p = Path(__file__).resolve().parent; d = Path(plan_directory); out = Path(output)
    out.mkdir(parents=True, exist_ok=False)
    with forbid_hardware_io() as attempts:
        s = json.loads((d/'summary.json').read_text())
        for name, digest in s['input_sha256'].items():assert sha256(name) == digest
        for name, digest in s['preserved_runtime_source_sha256'].items():assert sha256(p/name) == digest
        assert sha256(p/'task_scale_planner_20261029.py') == s['planner_sha256']
        assert sha256(p/'task_scene_refresh_20261029.py') == s['scene_update_source_sha256']
        origin = Path(next(n for n in s['input_sha256'] if n.endswith('runtime_events.jsonl')))
        for name, digest in s['action_file_sha256'].items():assert sha256(origin.parent/'pipeline'/name)==digest
        actual = [json.loads(line) for line in origin.read_text().splitlines()]
        actual = [e['data'] for e in actual if e['kind']=='dispatch_prepared' and e['data'].get('phase')=='RUNNING']
        expected = [r['sample']['buffer_event'] for r in actual]
        count = 0; failures = []
        for candidate in s['candidates']:
            f = d/candidate['trace_file']; assert sha256(f) == candidate['full_trace_sha256']
            trace = [json.loads(line) for line in f.read_text().splitlines()]
            forward = [r for r in trace if r['phase']=='FORWARD']
            returned = [r for r in trace if r['phase']=='RETURN']
            assert [r['original_buffer_event'] for r in forward] == expected
            assert candidate['native_loader_rejected'] and not candidate['physical_tracking_qualified']
            cfg = candidate['scope']; vlim=np.asarray(cfg['reference_speed_rad_s'])
            alim=np.asarray(cfg['reference_acceleration_rad_s2'])
            home=np.asarray(cfg['start_raw'])[:7]; envelope=np.asarray(cfg['reference_envelope_rad'])
            low=home-envelope; high=home+envelope
            low[1]=cfg['joint2_anchor_raw']-.25*DEG; high[1]=cfg['joint2_anchor_raw']+.25*DEG
            previous=None
            for row in trace:
                sample=row['sample']; q=np.asarray(sample['q']); v=np.asarray(sample['velocity'])
                assert row['synthetic_feedback']['synthetic']
                assert np.all(q >= low-1e-9) and np.all(q <= high+1e-9)
                assert np.all(np.abs(v) <= vlim+1e-9)
                windows=sample['polynomial_window']; assert abs(sum(w['duration_s'] for w in windows)-.1)<1e-10
                for w in windows:
                    coeff=np.asarray(w['coefficients']); duration=w['duration_s']
                    for order,lim in ((1,vlim),(2,alim)):
                        assert np.all(np.max(np.abs([polynomial_value(coeff,t,order) for t in range_times(coeff,duration,order)]),axis=0)<=lim+1e-8)
                    pos=np.asarray([polynomial_value(coeff,t) for t in range_times(coeff,duration)])
                    assert np.all(pos >= low-1e-8) and np.all(pos <= high+1e-8)
                stamp=sample['sampled_ns']
                if previous is not None:
                    old=previous['sample']; dt=(stamp-old['sampled_ns'])/1e9
                    assert 0<=dt<=.1+1e-8
                    left=dt; expected_q=None; expected_v=None
                    for w in old['polynomial_window']:
                        used=min(left,w['duration_s']); coeff=np.asarray(w['coefficients'])
                        expected_q=polynomial_value(coeff,used); expected_v=polynomial_value(coeff,used,1)
                        left-=used
                        if left<=1e-10:break
                    assert np.max(np.abs(expected_q-q))<1e-8
                    assert np.max(np.abs(expected_v-v))<1e-8
                previous=row;count+=1
            assert np.max(np.abs(np.asarray(returned[-1]['sample']['q'])-home))<1e-10
            bad=sum(not r['model_review']['passed'] for r in trace)
            assert bad==candidate['failed_windows'] and candidate['all_windows_model_passed']==(bad==0)
            failures.append(dict(speed_deg_s=candidate['speed_deg_s'],envelope_deg=candidate['envelope_deg'],failed_model_windows=bad))
        assert s['selected_offline_candidate'] is None  # Preserves rejection; never replaces it with a sampled pose.
        assert not s['exploratory_scene_update']['physical_scene_validated']
        assert s['new_CAN_queries']==s['new_control_frames']==s['new_inference_requests']==0
        result=dict(passed=True,source_event_clocks_and_actions_identical=True,
                    polynomial_continuity_limits_and_complete_returns_verified=True,
                    candidates=len(s['candidates']),checked_windows=count,
                    updated_scene_rejections_preserved=True,model_failures=failures,
                    physical_scene_released=False,actual_task_execution=False,
                    hardware_io_attempts=attempts,new_control_frames=0,
                    plan_summary_sha256=sha256(d/'summary.json'),auditor_sha256=sha256(__file__))
    with (out/'summary.json').open('x') as f:json.dump(result,f,indent=2)
    print(json.dumps(result))


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--plan',required=True);parser.add_argument('--output',required=True)
    a=parser.parse_args();audit(a.plan,a.output)
