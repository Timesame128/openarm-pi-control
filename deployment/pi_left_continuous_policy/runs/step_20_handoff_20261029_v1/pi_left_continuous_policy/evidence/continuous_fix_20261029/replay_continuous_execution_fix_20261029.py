"""Causal original-clock A/B replay, real SDK encoding, hardware I/O forbidden.

baseline must reproduce all executed bytes. Candidate references/commands are
counterfactual: recorded feedback does NOT become a new physical trajectory.
"""
import os
for n in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):os.environ[n]='1'
import argparse,json,sys,copy
from pathlib import Path
from collections import Counter


def replay(variant,output):
    root=Path(__file__).resolve().parent;out=Path(output);out.mkdir(parents=True,exist_ok=False)
    prep=root/'runs/p2b_direct_policy_preparation_20261029_v1/preparation.json'
    run=root/'runs/p2b_direct_policy_hardware_20261029_v1'
    if variant=='baseline':sys.path.insert(0,str(prep.parent/'sources'))
    import numpy as np
    from encode_only import forbid_hardware_io
    from observations import sha256
    from runtime_core import RuntimeActuationCore
    from runtime_scope import RuntimeScope,proposed_scope
    from runtime_model_guard import RuntimeModelGuard
    from verify_scoped_runtime import load_scoped_bundle
    from scoped_references import ScopedNativeProvider,ScopedReturn
    from control_clock import reserve_policy_headroom
    from buffer_binding import load_buffer
    from execution_journal import verify_journal
    p=json.loads(prep.read_text());ev=[json.loads(x) for x in (run/'runtime_events.jsonl').read_text().splitlines()]
    pe=[json.loads(x) for x in (run/'pipeline/pipeline_events.jsonl').read_text().splitlines()]
    rows=[e['data'] for e in ev if e['kind']=='dispatch_prepared'];preload=rows[0]
    controls=[d for d in rows if d['sample'] is not None]
    t0=controls[0]['sample']['sampled_ns']-round(controls[0]['encoded']['age_s']*1e9)
    session=preload['feedback']['session'];frozen=load_buffer(p['manifest'])
    receipts={e['data']['receipt']['sequence']:e['data'] for e in pe if e['kind'] in ('active_response','active_response_after_suspend')}
    admissions=[e['data']['admission'] for e in pe if e['kind']=='active_admission' and e['data']['admission']['accepted_to_buffer']]
    result=dict(variant=variant,passed=False,frames_transmitted=0,can_opened=False,camera_opened=False,new_inference_requests=0,
        physical_motion_after_fix_verified=False,counterfactual_feedback_is_original_and_not_a_new_trajectory=variant!='baseline')
    with forbid_hardware_io() as attempts:
        assert verify_journal(run/'runtime_events.jsonl')['passed'] and verify_journal(run/'pipeline/pipeline_events.jsonl')['passed']
        b=load_scoped_bundle(p['manifest'],p['p1_review']);m=b['modules']
        if variant=='baseline':scope=RuntimeScope(p['scope'],m)
        else:
            old=p['scope'];scope=RuntimeScope(proposed_scope(m,old['start_raw'],seed_sha256=old['seed_sha256'],scene_sha256=old['scene_sha256'],
                reference_speed_deg_s=old['reference_speed_choice_deg_s'],return_settle_deadline_s=old['return_settle_deadline_s'],
                following_governor=True,continuous_support=True),m)
        guard=RuntimeModelGuard(m,b['g'],b['dynamics'],scope,b['previous']['historical_support_residual']['maximum_abs_torque_residual_nm'])
        from episode_contract import CONTRACT
        core=RuntimeActuationCore(m,b['g'].model,dict(timestamp_ns=t0,feedback=preload['feedback']),b['dynamics'],runtime_scope=scope,model_guard=guard,episode_contract=CONTRACT)
        pre=core.preload(preload['feedback']);mismatch=sum(a['payload_hex']!=z['payload_hex'] for a,z in zip(pre,preload['packets']))
        provider=None;buffer=None;accepted=0;count=0;effective=0;consumed=[];maxtrim=np.zeros(8);peaks=np.zeros(8)
        changed_packets=0;hold_requested=False;stopped=None;last_sample=None;last_feedback=None
        if variant=='fresh_support':
            from fresh_buffer import FreshRollingShadow
            buffer=FreshRollingShadow(session)
            def source(now,state):
                nonlocal accepted
                while accepted<len(admissions) and admissions[accepted]['accepted_ns']<=now:
                    a=admissions[accepted];r=receipts[a['sequence']]
                    buffer.offer(frozen.Chunk.from_response(session,r['receipt'],r['original_actions']),now);accepted+=1
                e=buffer.tick(now);e.update(session=session,tick_ns=now,generation=state['generation'])
                if e['kind']=='action_shadow':consumed.append((e['sequence'],e['row']))
                return e
            provider=ScopedNativeProvider(m,b['g'].model,b['registration'],scope,session,event_factory=source)
        trace=out/'encoded_vectors.jsonl'
        with trace.open('x') as f:
            for d in controls:
                if variant=='fresh_support' and d['phase'] not in ('RAMPING','READY','RUNNING'):break
                sample=copy.deepcopy(d['sample']);feedback=copy.deepcopy(d['feedback']);now=sample['sampled_ns']
                for key in ('q','velocity','acceleration'):
                    if key in sample:sample[key]=np.array(sample[key],float)
                if variant!='baseline':sample['original_scope_sha256']=sample['scope_sha256'];sample['scope_sha256']=scope.sha256
                if d['phase']=='RUNNING' and provider is not None:sample=provider.sample(now,feedback)
                if d['phase'] in ('BRAKING','RETURNING','RETURN_HOLD') and not hold_requested:
                    core.gripper.request_local_hold('controlled_return');hold_requested=True
                try:encoded=core.encode(sample,dict(timestamp_ns=now,feedback=feedback))
                except Exception as exc:stopped=dict(vector=count,phase=d['phase'],error=repr(exc));break
                count+=1;effective+=int(d['phase']=='RUNNING' and sample['source_kind']=='action_shadow')
                difference=sum(x['payload_hex']!=y['payload_hex'] for x,y in zip(encoded['packets'],d['packets']))
                mismatch+=difference;changed_packets+=difference
                peaks=np.maximum(peaks,abs(np.array([x['nominal_nm'] for x in encoded['packets']])))
                maxtrim=np.maximum(maxtrim,np.abs(np.asarray(encoded['body_trim_rad'])))
                from runtime_services import record_value
                f.write(json.dumps(record_value(dict(original_command_id=d['command_id'],phase=d['phase'],sample=sample,encoded=encoded)),allow_nan=False)+'\n')
                last_sample=sample;last_feedback=feedback
        if variant=='baseline':assert count==len(controls) and stopped is None and mismatch==0,(count,len(controls),stopped,mismatch)
        return_checks=[]
        if variant=='fresh_support' and stopped is None:
            # Pure reference geometry/load planning; do NOT invent fresh state
            # or encode packets outside the recorded feedback time domain.
            end=last_sample['sampled_ns']+50_000_000;seed=provider.peek(end)
            back=ScopedReturn(scope,seed,last_feedback,0)
            total=back.brake_s+back.duration_s+.15
            for age in np.arange(0,total,.05):
                sample=back.sample(round(age*1e9),end+round(age*1e9))
                review=guard.review(sample,dict(feedback=last_feedback),np.r_[sample['q'],core.desired[7]])
                return_checks.append(review['passed'])
        if buffer is not None:
            dispositions=Counter(consumed)
            for seq,ids in buffer.superseded:dispositions.update((seq,i) for i in ids)
            if buffer.active is not None:dispositions.update((buffer.active.sequence,i) for i in range(buffer.row,10))
            if buffer.pending is not None:dispositions.update((buffer.pending.sequence,i) for i in range(10))
            assert dispositions==Counter((admissions[i]['sequence'],k) for i in range(accepted) for k in range(10))
        result.update(passed=stopped is None,control_vectors=count,original_control_vectors=len(controls),stopped=stopped,
            exact_baseline_payload_mismatches=mismatch if variant=='baseline' else None,counterfactual_changed_packets=changed_packets if variant!='baseline' else 0,
            effective_policy_ticks=effective,counterfactual_body_trim_max_deg=np.rad2deg(maxtrim).tolist(),
            peak_encoded_nominal_nm=peaks.tolist(),original_command_budgets_nm=m['plan']['command_budget_nm'],
            source_age_limit_ns=600_000_000,required_future_window_ns=100_000_000,
            candidate_return_reference_windows=len(return_checks),candidate_return_geometry_and_load_passed=all(return_checks) if return_checks else None,
            timestamp_origin_reconstructed_from_record=t0,source_scope_sha256=p['scope']['scope_sha256'],candidate_scope_sha256=scope.sha256,
            input_sha256={str(x):sha256(x) for x in [prep,run/'runtime_events.jsonl',run/'pipeline/pipeline_events.jsonl']},
            current_source_sha256={n:sha256(root/n) for n in ('fresh_buffer.py','continuous_support.py','motion_evidence.py','runtime_core.py','runtime_scope.py','active_runtime.py','active_policy.py','cartesian_reference.py','scoped_references.py')},
            trace_sha256=sha256(trace),hardware_io_attempts=attempts,source_sha256=sha256(__file__))
    (out/'summary.json').write_text(json.dumps(result,indent=2,allow_nan=False));print(json.dumps(result))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--variant',required=True,choices=['baseline','support_only','fresh_support']);p.add_argument('--output',required=True)
    a=p.parse_args();replay(a.variant,a.output)
