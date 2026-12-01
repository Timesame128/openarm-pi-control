"""Read-only independent audit of P1b files/packet rates/identities/clocks."""
import json
from pathlib import Path
import numpy as np
from policy_limits import POLICY_MAX_AGE_NS

from encode_only import forbid_hardware_io,frozen_components
from execution_journal import verify_journal
from observations import sha256
from runtime_scope import RuntimeScope,canonical


def polynomial(coeff,t,order=0):
    return np.asarray([np.polynomial.polynomial.polyval(t,np.polynomial.polynomial.polyder(row,m=order)) for row in coeff])


def after(sample,dt):
    windows=sample.get('polynomial_window')
    if windows is None:return np.asarray(sample['q'])
    for w in windows:
        if dt<=w['duration_s']+1e-9:return polynomial(w['coefficients'],dt)
        dt-=w['duration_s']
    raise ValueError('Previous reference did not cover next sample')


def audit_scoped_runtime(manifest,p1_review,run,output):
    output=Path(output);output.mkdir(parents=True,exist_ok=False);run=Path(run)
    result=dict(passed=False,hardware_control=False,actual_can_frames=0,error=None,branches={})
    try:
        with forbid_hardware_io() as attempts:
            modules=frozen_components(manifest);report=json.loads((run/'summary.json').read_text())
            assert report['passed'] and not report['p2_ready'] and not report['p1_hardware_qualification_passed']
            for name,digest in report['source_sha256'].items():
                assert sha256(Path(__file__).parent/name)==digest,name
                assert sha256(run/'sources'/name)==digest,name
            p1=json.loads((Path(p1_review)/'summary.json').read_text());scope=RuntimeScope(json.loads((run/'scope.json').read_text()),modules)
            runtime_plan=json.loads((run/'runtime_plan.json').read_text());assert runtime_plan==scope.bind_plan(modules['plan'])
            assert scope.value['scene_sha256']==canonical(p1['inputs_sha256'])
            for path,digest in p1['inputs_sha256'].items():assert sha256(path)==digest,path
            seed=Path(p1['recording'])/'owner/readonly_events.jsonl';assert sha256(seed)==scope.value['seed_sha256']
            np.testing.assert_array_equal(scope.start,p1['initial_raw'])
            for branch,key in [('nominal','nominal'),('wall_clock','wall_clock')]:
                directory=run/branch;s=report[key]
                assert s['fault'] is None and s['error'] is None and s['disabled_confirmed'] and s['return_completed']
                assert not s['physical_startup_or_load_holding_qualified'] and s['actual_can_frames']==0
                journal=verify_journal(directory/'runtime_events.jsonl')
                events=[json.loads(x) for x in (directory/'runtime_events.jsonl').read_text().splitlines()]
                outcomes={e['data']['command_id']:e for e in events if e['kind']=='dispatch_result'}
                vectors=[e for e in events if e['kind']=='dispatch_prepared'];seen=set();positions=[];ages=[];beginnings=[]
                peaks=np.zeros(8);decode_error=0.;continuity=0.;previous=None;policy_rows=[];minima={k:10. for k in ['self_distance_m','pedestal_distance_m','table_height_m','right_reserved_distance_m']};durations=[]
                for event in vectors:
                    row=event['data'];command=row['command_id'];out=outcomes[command];assert command not in seen;seen.add(command)
                    assert out['parents']==[event['event_id']] and out['data']['passed'] and out['data']['fake_frames_accepted']==8
                    assert out['data']['actual_can_frames']==0 and row['hardware_control'] is False
                    elapsed=out['data']['finished_monotonic_ns']-row['control_monotonic_started_ns'];assert 0<=elapsed<=100_000_000;durations.append(elapsed/1e6)
                    encoded=row['encoded'];sample=row['sample'];state=row['feedback'];wire=[]
                    if encoded is not None:
                        assert sample['sampled_ns']==encoded['timestamp_ns'] and state['session']==s['session']==sample['session']
                        assert sample['scope_sha256']==scope.sha256
                        assert sample['published_ns']<=sample['sampled_ns']<=event['event_time_ns']<=sample['valid_until_ns']
                        assert event['event_time_ns']-state['timestamp_ns']<=100_000_000
                        model=encoded['model_review'];assert model['geometry_box_certificates']==4
                        required=dict(self_distance_m=.004,pedestal_distance_m=.004,table_height_m=.036,right_reserved_distance_m=.022)
                        for name,limit in required.items():
                            assert model['lower_bounds_m'][name]>=limit
                            minima[name]=min(minima[name],model['lower_bounds_m'][name])
                        if sample['source_kind']=='action_shadow':
                            assert sample['observation_generation']==state['generation'] and state['generation']>=1
                            assert 0<=event['event_time_ns']-sample['observation_ns']<=POLICY_MAX_AGE_NS
                            policy_rows.append((sample['sequence'],sample['row']))
                        if previous is not None:
                            dt=(sample['sampled_ns']-previous['sampled_ns'])/1e9
                            continuity=max(continuity,float(np.max(np.abs(np.asarray(sample['q'])-after(previous,dt)))))
                        previous=sample;ages.append(encoded['age_s']);beginnings.append(row['control_monotonic_started_ns'])
                    else:ages.append(0.)
                    for i,packet in enumerate(row['packets']):
                        assert packet['motor_id']==packet['can_id']==i+1
                        b=bytes.fromhex(packet['payload_hex']);assert len(b)==8
                        limit=modules['execution_core'].oa.Motor.get_limit_param(modules['execution_core'].TYPES[i])
                        q=((b[0]<<8)|b[1])*2*limit.pMax/65535-limit.pMax
                        v=((b[2]<<4)|(b[3]>>4))*2*limit.vMax/4095-limit.vMax
                        kp=(((b[3]&15)<<8)|b[4])*500/4095;kd=((b[5]<<4)|(b[6]>>4))*5/4095
                        ff=(((b[6]&15)<<8)|b[7])*2*limit.tMax/4095-limit.tMax
                        nominal=kp*(q-state['qpos_rad'][i])+kd*(v-state['qvel_rad_s'][i])+ff
                        decode_error=max(decode_error,abs(nominal-packet['nominal_nm']));peaks[i]=max(peaks[i],abs(nominal));wire.append(q)
                        assert abs(nominal)<=modules['plan']['command_budget_nm'][i]+1e-9
                        if encoded is None:assert kp==kd==0.
                    positions.append(wire)
                positions=np.asarray(positions);ages=np.asarray(ages);excess=0.
                for i in range(1,len(ages)):
                    exceed=np.abs(positions[i]-positions[:i])-scope.wire_speed*(ages[i]-ages[:i,None])-2*25/65535
                    excess=max(excess,float(exceed.max()))
                assert decode_error<1e-10 and excess<1e-10 and continuity<1e-7
                assert len(policy_rows)==len(set(policy_rows)) and len(vectors)*8==s['fake_frames']+s['preload_fake_frames']
                gaps=np.diff(beginnings)/1e6;assert gaps.min()>=50. and gaps.max()<=100.
                result['branches'][branch]=dict(passed=True,journal=journal,vectors=len(vectors),independent_packets=len(vectors)*8,
                    independently_decoded_nominal_error_nm=decode_error,maximum_all_pairs_wire_slew_excess_rad=excess,
                    maximum_reference_position_continuity_error_rad=continuity,unique_policy_rows=len(policy_rows),
                    actual_monotonic_control_gap_ms=dict(minimum=float(gaps.min()),maximum=float(gaps.max())),
                    maximum_control_to_receipt_ms=max(durations),minimum_future_brake_bounds_m=minima,
                    peak_decoded_nominal_nm=peaks.tolist())
            result.update(passed=True,hardware_io_attempts=attempts,scope_sha256=scope.sha256,
                scope_and_start_bound_to_last_recording=True,physical_qualification=False,
                new_runtime_plan_sha256=runtime_plan['plan_sha256'],base_plan_sha256=runtime_plan['base_plan_sha256'],
                input_sha256={str(f):sha256(f) for f in [run/'summary.json',run/'scope.json',Path(p1_review)/'summary.json']},
                audited_file_sha256={str(f.relative_to(run)):sha256(f) for f in run.rglob('*') if f.is_file()},
                auditor_sha256=sha256(__file__))
    except Exception as exc:result['error']=repr(exc)
    (output/'summary.json').write_text(json.dumps(result,indent=2,allow_nan=False));return result
