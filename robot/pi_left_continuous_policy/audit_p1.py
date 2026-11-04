"""Independent file/clock/polynomial/SDK-byte audit; no device constructors."""
from pathlib import Path
import json
import numpy as np
from policy_limits import POLICY_MAX_AGE_NS

from encode_only import forbid_hardware_io,frozen_components
from observations import sha256


def records(path):return [json.loads(x) for x in Path(path).read_text().splitlines()]


def audit_p1(manifest,run,output):
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    result=dict(passed=False,hardware_control=False,frames_transmitted=0,error=None,cases=[])
    try:
        with forbid_hardware_io() as attempts:
            modules=frozen_components(manifest);core=modules['execution_core'];run=Path(run)
            summary=json.loads((run/'summary.json').read_text())
            assert summary['checks_completed'] and not summary['p1_hardware_qualification_passed']
            for path,digest in summary['inputs_sha256'].items():assert sha256(path)==digest,path
            for name,digest in summary['source_sha256'].items():assert sha256(Path(__file__).parent/name)==digest,name
            for name,digest in summary['compiled_model_sha256'].items():assert sha256(run/name)==digest,name
            for name,digest in summary['source_sha256'].items():assert sha256(run/'sources'/name)==digest,name
            ticks=[e for e in records(Path(summary['recording'])/'pipeline/buffer/ingress_trace.jsonl') if e['kind'] in ('hold','action_shadow')]
            packet_total=0;continuity=0.;decode_error=0.;coverage_gaps=0
            for case in summary['cases']:
                directory=run/case['name'];segments=records(directory/'segments.jsonl')
                assert len(segments)==case['reference_segments']
                for i,segment in enumerate(segments):
                    ref=segment['reference'];event=ticks[i];t=event['tick_ns']
                    assert t==segment['published_ns']==segment['start_ns']
                    assert segment['end_ns']==t+100_000_000
                    assert ref['observation_generation']==event.get('generation')
                    assert 0<=t-ref['feedback_ns']<=100_000_000
                    if ref['source_kind']=='action_shadow':
                        assert ref['original_action']==event['original_action']
                        assert ref['observation_ns']==event['observation_ns']
                        assert segment['end_ns']-ref['observation_ns']<=POLICY_MAX_AGE_NS
                    q=np.asarray(ref['reference_start_raw']);v=np.asarray(ref['reference_velocity_start_raw']);a=np.asarray(ref['reference_acceleration_raw'])
                    cfg=case['config'];lo=np.asarray(ref['position_lower_raw']);hi=np.asarray(ref['position_upper_raw'])
                    times=[0.,.1]+[-v[j]/a[j] for j in range(7) if abs(a[j])>1e-14 and 0<-v[j]/a[j]<.1]
                    for dt in times:
                        value=q+v*dt+.5*a*dt*dt
                        assert np.all(value>=lo-1e-10) and np.all(value<=hi+1e-10)
                    assert np.max(np.abs(q+.1*v+.005*a-np.asarray(ref['reference_raw'])))<1e-12
                    assert np.all(np.abs(a)<=np.asarray(cfg['acceleration_rad_s2'])+1e-10)
                    assert np.all(np.abs(v+.1*a)<=np.asarray(cfg['speed_rad_s'])+1e-10)
                    if i:
                        old=segments[i-1];r=old['reference'];dt=(t-old['published_ns'])/1e9
                        coverage_gaps+=int(t>old['end_ns'])
                        expected=np.asarray(r['reference_start_raw'])+dt*np.asarray(r['reference_velocity_start_raw'])+.5*dt*dt*np.asarray(r['reference_acceleration_raw'])
                        continuity=max(continuity,float(np.max(np.abs(q-expected))))
                        assert np.max(np.abs(v-(np.asarray(r['reference_velocity_start_raw'])+dt*np.asarray(r['reference_acceleration_raw']))))<1e-12
                        jaw=segment['jaw_reference'];previous=old['jaw_reference']
                        assert abs(jaw['q0']-(previous['q0']+previous['v0']*dt+.5*previous['acceleration']*dt*dt))<1e-12
                        assert abs(jaw['v0']-(previous['v0']+previous['acceleration']*dt))<1e-12
                detail=dict(name=case['name'],trajectory_complete=case['passed'],segments=len(segments))
                if case['passed']:
                    points=records(directory/'path.jsonl');packets=records(directory/'encoded_packets.jsonl')
                    assert len(points)==len(packets)==case['checks']['cpu']['samples']
                    for point,record in zip(points,packets):
                        assert record['actual_sent'] is False and record['synthetic_feedback'] is True
                        assert point['t']==record['timestamp_ns']
                        assert [p['motor_id'] for p in record['packets']]==list(range(1,9))
                        for i,p in enumerate(record['packets']):
                            assert p['can_id']==i+1
                            b=bytes.fromhex(p['payload_hex']);assert len(b)==8
                            limit=core.oa.Motor.get_limit_param(core.TYPES[i])
                            pos=((b[0]<<8)|b[1])*2*limit.pMax/65535-limit.pMax
                            vel=((b[2]<<4)|(b[3]>>4))*2*limit.vMax/4095-limit.vMax
                            kp=(((b[3]&15)<<8)|b[4])*500/4095
                            kd=((b[5]<<4)|(b[6]>>4))*5/4095
                            ff=(((b[6]&15)<<8)|b[7])*2*limit.tMax/4095-limit.tMax
                            nominal=kp*(pos-point['q'][i])+kd*(vel-point['v'][i])+ff
                            decode_error=max(decode_error,abs(nominal-p['nominal_nm']))
                            assert abs(nominal)<=modules['plan']['command_budget_nm'][i]+1e-9
                            packet_total+=1
                    detail['independent_packets']=len(packets)*8
                else:
                    assert case['error'] and not (directory/'encoded_packets.jsonl').exists()
                    detail['rejection_preserved']=True
                result['cases'].append(detail)
            assert continuity<1e-12 and decode_error<1e-10 and coverage_gaps==0
            result.update(passed=True,hardware_io_attempts=attempts,independently_decoded_packets=packet_total,
                maximum_position_continuity_error_rad=continuity,maximum_nominal_decode_error_nm=decode_error,
                uncovered_reference_intervals=coverage_gaps,input_hashes_verified=len(summary['inputs_sha256']),
                p1_hardware_qualification_passed=False,summary_sha256=sha256(run/'summary.json'),
                output_sha256={str(f.relative_to(run)):sha256(f) for f in run.rglob('*') if f.is_file()})
    except Exception as exc:result['error']=repr(exc)
    (output/'summary.json').write_text(json.dumps(result,indent=2,allow_nan=False))
    return result
