"""Only saved current-run evidence: explain almost-zero motion, never retry.

The runner's encoder-range flag is weaker than the independent policy-motion
criterion. Preserve both original files; final physical qualification is false.
"""
import os
for n in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):os.environ[n]='1'
import argparse,json
from collections import Counter
from pathlib import Path
import numpy as np
from encode_only import forbid_hardware_io
from execution_journal import verify_journal
from observations import sha256


def stat(a):
    a=np.asarray(a,float)
    return dict(minimum=float(a.min()),median=float(np.median(a)),mean=float(a.mean()),maximum=float(a.max()))


def run(output):
    root=Path(__file__).resolve().parent;out=Path(output);out.mkdir(parents=True,exist_ok=False)
    prep=root/'runs/p2b_direct_policy_preparation_20261029_v1/preparation.json'
    path=root/'runs/p2b_direct_policy_hardware_20261029_v1'
    audit=root/'runs/p2b_direct_policy_hardware_audit_20261029_v1/summary.json'
    r=json.loads((path/'summary.json').read_text());a=json.loads(audit.read_text())
    assert r['owner']['disabled_confirmed'] and r['owner']['return_completed']
    assert not a['passed'] and 'No measured motion in the direction' in a['error']
    files=[prep,path/'summary.json',audit,path/'runtime_events.jsonl',path/'pipeline/pipeline_events.jsonl']
    with forbid_hardware_io() as attempts:
        from active_runtime import load_preparation
        p,b=load_preparation(prep)
        journals=[verify_journal(path/n) for n in ('runtime_events.jsonl','pipeline/pipeline_events.jsonl')]
        assert all(j['passed'] for j in journals)
        ev=[json.loads(x) for x in (path/'runtime_events.jsonl').read_text().splitlines()]
        pe=[json.loads(x) for x in (path/'pipeline/pipeline_events.jsonl').read_text().splitlines()]
        rows=[e['data'] for e in ev if e['kind']=='dispatch_prepared' and e['data']['phase']=='RUNNING']
        original_actions=[z for z in rows if z['sample']['buffer_event']['kind']=='action_shadow']
        effective=[z for z in rows if z['sample']['source_kind']=='action_shadow']
        refs=np.array([z['encoded']['sampled_reference_raw'] for z in rows]);actual=np.array([z['feedback']['qpos_rad'] for z in rows])
        wire=np.array([z['encoded']['wire_raw'] for z in rows]);trim=np.array([z['encoded']['body_trim_rad'] for z in rows])
        claims=np.array([z['sample']['reference_proposal']['following_paused_axes'] for z in rows])
        effref=np.array([z['encoded']['sampled_reference_raw'] for z in effective]);effactual=np.array([z['feedback']['qpos_rad'] for z in effective])
        same=[];step=25/65535
        for axis in (0,2,3,4,5,6):
            x=effactual[:,axis]-effactual[0,axis];y=effref[:,axis]-effref[0,axis]
            if np.any((x*y>0)&(np.minimum(abs(x),abs(y))>=2*step-1e-10)):same.append(axis+1)
        assert same==[]
        fk=lambda q:b['g'].model.fk(b['registration'].model_q(q[:7]))[:3,3]
        tcp_ref=np.array([fk(q) for q in refs]);tcp_actual=np.array([fk(q) for q in actual])
        responses=[e['data']['receipt'] for e in pe if e['kind'] in ('active_response','active_response_after_suspend')]
        props=[z['sample']['reference_proposal'] for z in effective]
        translation=[np.linalg.norm(np.array(x['native_delta'])[:3])*1000 for x in props]
        projection=[x['task_twist_projection_fraction'] for x in props]
        usages=np.max(abs(refs[:,:7]-np.array(p['scope']['start_raw'])[:7]),axis=0)/np.array(p['scope']['reference_envelope_rad'])
        result=dict(analysis_completed=True,scope='current actual run motion-effectiveness diagnosis only',
            hardware_qualification_passed=False,independent_effective_motion_criterion_passed=False,
            original_runner_passed_preserved=r['passed'],original_auditor_error_preserved=a['error'],
            human_observation='正常，但是手臂几乎没动',human_confirmation_source='Direct response call_c02561024da44f3ea9a49178e8a75c85',
            returned=True,all_eight_disabled=True,real_responses=len(responses),actual_mit_packets=r['actual_can_frames'],
            active_observations=r['pipeline']['published'],running_ticks=len(rows),consumed_buffer_rows=len(original_actions),
            effective_arm_policy_ticks=len(effective),hold_ticks=len(rows)-len(effective),
            suppressed_for_forward_source_age=sum(z['encoded']['policy_suppression_reason']=='insufficient_source_age_for_entire_forward_segment' for z in rows),
            following_pause_tick_counts=claims.sum(0).tolist(),
            reference_peak_to_peak_deg=np.rad2deg(np.ptp(refs,axis=0)).tolist(),
            actual_peak_to_peak_deg=np.rad2deg(np.ptp(actual,axis=0)).tolist(),
            encoded_wire_peak_to_peak_deg=np.rad2deg(np.ptp(wire,axis=0)).tolist(),
            body_trim_max_abs_deg=np.rad2deg(np.max(abs(trim),axis=0)).tolist(),
            nominal_FK_actual_TCP_max_distance_from_first_mm=float(np.linalg.norm(tcp_actual-tcp_actual[0],axis=1).max()*1000),
            nominal_FK_reference_TCP_max_distance_from_first_mm=float(np.linalg.norm(tcp_ref-tcp_ref[0],axis=1).max()*1000),
            nominal_FK_is_not_external_metrology=True,maximum_reference_envelope_usage_fraction=usages.tolist(),
            native_effective_translation_target_mm=stat(translation),weighted_twist_projection_fraction=stat(projection),
            maximum_arm_tracking_deg=float(np.rad2deg(np.max(r['maximum_tracking_error_rad'][:7]))),
            inference_RTT_ms=stat([(x['received_ns']-x['before_send_ns'])/1e6 for x in responses]),
            source_to_response_ms=stat([(x['received_ns']-x['observation_ns'])/1e6 for x in responses]),
            qualified_same_direction_axes=same,journals=journals,
            interpretation=['Policy targets are millimetres, references remain around one tenth degree; native scale is still 1.',
                '38 consumed rows become braking because their full 100ms future window would exceed the original 600ms source-age gate.',
                'J3/J7 following gates pause while measured movement remains at encoder resolution; logged body trim is zero.',
                'Cumulative envelope was not reached, so enlarging that box alone does not solve this recording.',
                'Static-friction insufficiency is a control hypothesis, not an identified physical friction coefficient.',
                'Do not repeat the same6s or add camera measurements; next address continuous reference/actuator support and task-scale admissibility offline.'],
            new_hardware_commands=0,new_inference_requests=0,can_opened=False,camera_opened=False,hardware_io_attempts=attempts,
            source_sha256=sha256(__file__),input_sha256={str(f):sha256(f) for f in files})
    (out/'summary.json').write_text(json.dumps(result,indent=2,ensure_ascii=False,allow_nan=False));print(json.dumps(result,ensure_ascii=False))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);run(p.parse_args().output)
