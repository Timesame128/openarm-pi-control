"""Exact archived baseline / bounded hold-support replay on original clocks.

Transport improvement is NOT simulated by moving saved receipt timestamps.
Candidate bytes still use original measured feedback, not a new physical path.
"""
import os
for n in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):os.environ[n]='1'
import argparse,copy,json,sys
from pathlib import Path


def replay(variant,output):
    root=Path(__file__).resolve().parent;out=Path(output);out.mkdir(parents=True,exist_ok=False)
    prep=root/'runs/startup_epoch_hardware_preparation_20261029_v1/preparation.json';run=root/'runs/startup_epoch_hardware_20261029_v1'
    if variant=='baseline':sys.path.insert(0,str(prep.parent/'sources'))
    import numpy as np
    from encode_only import forbid_hardware_io
    from observations import sha256
    from runtime_core import RuntimeActuationCore
    from runtime_scope import RuntimeScope,proposed_scope
    from runtime_model_guard import RuntimeModelGuard
    from verify_scoped_runtime import load_scoped_bundle
    from episode_contract import CONTRACT
    from execution_journal import verify_journal
    p=json.loads(prep.read_text());ev=[json.loads(s) for s in (run/'runtime_events.jsonl').read_text().splitlines()]
    vectors=[e['data'] for e in ev if e['kind']=='dispatch_prepared'];preload=vectors[0];controls=[d for d in vectors if d['sample'] is not None]
    first=controls[0];t0=first['sample']['sampled_ns']-round(first['encoded']['age_s']*1e9)
    with forbid_hardware_io() as attempts:
        assert verify_journal(run/'runtime_events.jsonl')['passed']
        b=load_scoped_bundle(p['manifest'],p['p1_review']);m=b['modules'];old=p['scope']
        if variant=='baseline':scope=RuntimeScope(old,m)
        else:scope=RuntimeScope(proposed_scope(m,old['start_raw'],seed_sha256=old['seed_sha256'],scene_sha256=old['scene_sha256'],reference_speed_deg_s=old['reference_speed_choice_deg_s'],return_settle_deadline_s=old['return_settle_deadline_s'],following_governor=True,continuous_support=True),m)
        guard=RuntimeModelGuard(m,b['g'],b['dynamics'],scope,b['previous']['historical_support_residual']['maximum_abs_torque_residual_nm'])
        core=RuntimeActuationCore(m,b['g'].model,dict(timestamp_ns=t0,feedback=preload['feedback']),b['dynamics'],runtime_scope=scope,model_guard=guard,episode_contract=CONTRACT)
        pre=core.preload(preload['feedback']);differences=sum(a['payload_hex']!=z['payload_hex'] for a,z in zip(pre,preload['packets']))
        maxima=np.zeros(8);peak=np.zeros(8);hold_learn=np.zeros(8,int);hold_qualified=0;effective=0;count=0;reference_differences=0;stopped=None;return_hold=False
        positions=[];ages=[];decode_error=0.;trace=out/'encoded_vectors.jsonl'
        with trace.open('x') as f:
            for d in controls:
                sample=copy.deepcopy(d['sample']);feedback=copy.deepcopy(d['feedback']);now=sample['sampled_ns']
                for key in ('q','velocity','acceleration'):
                    if key in sample:sample[key]=np.asarray(sample[key],float)
                if variant!='baseline':sample['original_scope_sha256']=sample['scope_sha256'];sample['scope_sha256']=scope.sha256
                if d['phase'] in ('BRAKING','RETURNING','RETURN_HOLD') and not return_hold:
                    core.gripper.request_local_hold('controlled_return');return_hold=True
                try:en=core.encode(sample,dict(timestamp_ns=now,feedback=feedback))
                except Exception as exc:stopped=dict(vector=count,phase=d['phase'],error=repr(exc));break
                count+=1;differences+=sum(a['payload_hex']!=z['payload_hex'] for a,z in zip(en['packets'],d['packets']))
                reference_differences+=int(not np.array_equal(en['sampled_reference_raw'],d['encoded']['sampled_reference_raw']))
                effective+=int(d['phase']=='RUNNING' and sample['source_kind']=='action_shadow')
                support=en.get('continuous_support') or {}
                if support.get('qualified_local_hold'):
                    hold_qualified+=1;hold_learn+=np.array(support['learned_axes'],int)
                maxima=np.maximum(maxima,abs(np.asarray(en['body_trim_rad'])))
                decoded=[]
                for i,packet in enumerate(en['packets']):
                    data=bytes.fromhex(packet['payload_hex']);lim=m['execution_core'].oa.Motor.get_limit_param(m['execution_core'].TYPES[i])
                    q=((data[0]<<8)|data[1])*2*lim.pMax/65535-lim.pMax;v=((data[2]<<4)|(data[3]>>4))*2*lim.vMax/4095-lim.vMax
                    kp=(((data[3]&15)<<8)|data[4])*500/4095;kd=((data[5]<<4)|(data[6]>>4))*5/4095;ff=(((data[6]&15)<<8)|data[7])*2*lim.tMax/4095-lim.tMax
                    nominal=kp*(q-feedback['qpos_rad'][i])+kd*(v-feedback['qvel_rad_s'][i])+ff
                    assert abs(nominal)<=p['plan']['command_budget_nm'][i]+1e-9
                    decode_error=max(decode_error,abs(nominal-packet['nominal_nm']));peak[i]=max(peak[i],abs(nominal));decoded.append(q)
                positions.append(decoded);ages.append(en['age_s'])
                from runtime_services import record_value
                f.write(json.dumps(record_value(dict(original_command_id=d['command_id'],phase=d['phase'],sample=sample,encoded=en)),allow_nan=False)+'\n')
        if variant=='baseline':assert count==len(controls) and stopped is None and differences==0,(count,stopped,differences)
        assert reference_differences==0,'Local support must not change or retimestamp a policy reference'
        pos=np.asarray(positions);ages=np.asarray(ages);excess=0.
        for i in range(1,len(ages)):excess=max(excess,float(np.max(abs(pos[i]-pos[:i])-scope.wire_speed*(ages[i]-ages[:i,None])-2*25/65535)))
        assert excess<1e-9 and decode_error<1e-10
        result=dict(offline_encoding_checks_passed=stopped is None,variant=variant,archived_executed_sources_used=variant=='baseline',control_vectors=count,original_control_vectors=len(controls),stopped=stopped,
            baseline_payload_mismatches=differences if variant=='baseline' else None,candidate_changed_packets=differences if variant!='baseline' else 0,
            effective_policy_ticks_at_original_times=effective,reference_or_timestamp_changed=False,reference_differences=reference_differences,
            qualified_local_hold_ticks=hold_qualified,local_hold_learning_updates_by_axis=hold_learn.tolist(),body_trim_max_deg=np.rad2deg(maxima).tolist(),
            peak_independently_decoded_nominal_nm=peak.tolist(),independent_decode_error_nm=decode_error,all_pairs_slew_excess_rad=excess,
            original_budgets_nm=p['plan']['command_budget_nm'],candidate_scope_sha256=scope.sha256,
            candidate_feedback_is_original_not_new_physical_motion=variant!='baseline',physical_following_verified=False,can_opened=False,camera_opened=False,new_inference_requests=0,hardware_io_attempts=attempts,
            source_sha256=sha256(__file__),trace_sha256=sha256(trace),original_journal_sha256=sha256(run/'runtime_events.jsonl'),original_preparation_sha256=sha256(prep),
            current_source_sha256={n:sha256(root/n) for n in ('active_policy.py','continuous_support.py','runtime_core.py','runtime_scope.py','encode_only.py')})
    (out/'summary.json').write_text(json.dumps(result,indent=2));print(json.dumps(result))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--variant',choices=['baseline','hold_support'],required=True);p.add_argument('--output',required=True)
    a=p.parse_args();replay(a.variant,a.output)
