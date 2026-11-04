"""Audit saved Step23 evidence; keep motion shortfall distinct from data checks."""
import os
for n in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):os.environ[n]='1'
import argparse,json
from collections import Counter
from pathlib import Path
import numpy as np
from active_runtime import load_preparation
from encode_only import forbid_hardware_io
from execution_journal import verify_journal
from motion_evidence import directed_motion
from observations import read_published,sha256


def stat(values):
    a=np.asarray(values,float)
    return dict(minimum=float(a.min()),median=float(np.median(a)),mean=float(a.mean()),maximum=float(a.max())) if len(a) else None


def analyze(output):
    root=Path(__file__).resolve().parent;out=Path(output);out.mkdir(parents=True,exist_ok=False)
    path=root/'runs/startup_epoch_hardware_20261029_v1';prep=root/'runs/startup_epoch_hardware_preparation_20261029_v1/preparation.json'
    with forbid_hardware_io() as attempts:
        p,b=load_preparation(prep);s=json.loads((path/'summary.json').read_text());o=s['owner'];pipe=s['pipeline']
        assert s['software_and_return_passed'] and not s['passed'] and not s['motion_effectiveness']['passed']
        assert o['return_completed'] and o['disabled_confirmed'] and not o['fault'] and not s['error'] and not s['input_error']
        assert not pipe['fault'] and not pipe['close_errors'] and not s['right_arm_read'] and not s['right_arm_commanded']
        ev=[json.loads(x) for x in (path/'runtime_events.jsonl').read_text().splitlines()]
        pe=[json.loads(x) for x in (path/'pipeline/pipeline_events.jsonl').read_text().splitlines()]
        journals=[verify_journal(path/f) for f in ('runtime_events.jsonl','pipeline/pipeline_events.jsonl')]
        assert all(j['passed'] for j in journals)
        prepared=[x['data'] for x in ev if x['kind']=='dispatch_prepared'];outcomes={x['data']['command_id']:x['data'] for x in ev if x['kind']=='dispatch_result'}
        obs={}
        states={x['data']['feedback']['timestamp_ns']:x['data']['feedback'] for x in ev if x['data'].get('feedback')}
        for f in (path/'pipeline/observations').glob('observation_*.json'):
            ob=read_published(f);meta=json.loads(f.read_text());state=states[meta['source_timestamps_ns'][2]]
            assert ob.generation==1 and ob.session==o['session'] and state['motor_status_codes']==[1]*8
            assert ob.observation_ns==min(meta['source_timestamps_ns'])
            with np.load(ob.input_path,allow_pickle=False) as z:np.testing.assert_array_equal(z['raw_motor_rad'],state['qpos_rad'])
            obs[ob.sequence]=ob
        receipts={};rtts=[];ages=[];infer=[];pre_send=[]
        for x in pe:
            if x['kind'] not in ('active_response','active_response_after_suspend'):continue
            d=x['data'];r=d['receipt'];seq=r['sequence'];assert seq not in receipts
            assert all(r[k]==v for k,v in obs[seq].identity().items())
            assert r['model_metadata']['num_steps']==10 and r['model_metadata']['checkpoint'].endswith('/fullft-seed42/299999')
            f=path/'pipeline'/('actions_'+str(seq)+'.npy');assert sha256(f)==d['actions_sha256']
            action=np.load(f,allow_pickle=False);assert action.shape==(10,7) and np.isfinite(action).all()
            np.testing.assert_array_equal(action,d['original_actions']);receipts[seq]=d
            rtts.append((r['received_ns']-r['before_send_ns'])/1e6);ages.append((r['received_ns']-r['observation_ns'])/1e6)
            pre_send.append((r['before_send_ns']-r['observation_ns'])/1e6)
            value=(r.get('server_timing') or {}).get('infer_ms')
            if value is not None:infer.append(float(value))
        ticks=[x['data']['event'] for x in pe if x['kind']=='active_buffer_tick'];consumed=[]
        for t in ticks:
            if t['kind']!='action_shadow':continue
            seq,row=t['sequence'],t['row'];ob=obs[seq]
            assert t['generation']==1 and t['observation_ns']==ob.observation_ns and 0<=t['tick_ns']-ob.observation_ns+100_000_000<=600_000_000
            np.testing.assert_array_equal(t['original_action'],receipts[seq]['original_actions'][row]);consumed.append((seq,row))
        term=pipe['terminal'];assert consumed==[tuple(z) for z in term['consumed_rows']] and len(consumed)==len(set(consumed))
        disposition=Counter(consumed)
        for seq,rows in term['discarded_rows']:disposition.update((seq,i) for i in rows)
        for key,rowskey in [('active_sequence','unused_active_rows'),('pending_sequence','unused_pending_rows')]:disposition.update((term[key],i) for i in term[rowskey])
        for item in term['pending_handoff']:disposition.update((item['sequence'],i) for i in item['unused_rows'])
        for x in pe:
            if x['kind']=='active_response_after_suspend':disposition.update((x['data']['receipt']['sequence'],i) for i in range(10))
            if x['kind']=='active_response_discarded_at_suspend':disposition.update((x['data']['identity']['sequence'],i) for i in range(10))
            if x['kind']=='active_admission' and not x['data']['admission']['accepted_to_buffer']:disposition.update((x['data']['admission']['sequence'],i) for i in range(10))
        assert disposition==Counter((seq,i) for seq in receipts for i in range(10))
        positions=[];command_ages=[];starts=[];cycles=[];peak=np.zeros(8);decode_error=0.;source_rows=[]
        for d in prepared:
            z=outcomes[d['command_id']];assert z['passed'] and z['frames_submitted_to_socket']==8
            f=d['feedback'];en=d['encoded'];wire=[]
            if en:
                sample=d['sample'];assert sample['scope_sha256']==p['scope']['scope_sha256'] and 0<=sample['sampled_ns']-f['timestamp_ns']<=100_000_000
                q=np.asarray(en['sampled_reference_raw']);assert np.all(q[:7]>=b['scope'].lower-1e-10) and np.all(q[:7]<=b['scope'].upper+1e-10)
                assert abs(q[7]-b['scope'].start[7])<=.18+1e-10 and en['model_review']['geometry_box_certificates']==4
                if sample.get('buffer_event',{}).get('kind')=='action_shadow':source_rows.append((sample['sequence'],sample['row']))
                starts.append(d['control_monotonic_started_ns']);command_ages.append(en['age_s'])
            else:command_ages.append(0.)
            cycles.append((z['finished_monotonic_ns']-d['control_monotonic_started_ns'])/1e6)
            for i,packet in enumerate(d['packets']):
                lim=b['modules']['execution_core'].oa.Motor.get_limit_param(b['modules']['execution_core'].TYPES[i]);data=bytes.fromhex(packet['payload_hex']);assert len(data)==8 and packet['can_id']==i+1
                q=((data[0]<<8)|data[1])*2*lim.pMax/65535-lim.pMax;v=((data[2]<<4)|(data[3]>>4))*2*lim.vMax/4095-lim.vMax
                kp=(((data[3]&15)<<8)|data[4])*500/4095;kd=((data[5]<<4)|(data[6]>>4))*5/4095;ff=(((data[6]&15)<<8)|data[7])*2*lim.tMax/4095-lim.tMax
                nominal=kp*(q-f['qpos_rad'][i])+kd*(v-f['qvel_rad_s'][i])+ff
                assert abs(nominal)<=p['plan']['command_budget_nm'][i]+1e-9
                decode_error=max(decode_error,abs(nominal-packet['nominal_nm']));peak[i]=max(peak[i],abs(nominal));wire.append(q)
            positions.append(wire)
        assert source_rows==consumed and decode_error<1e-10 and max(cycles)<=100.
        positions=np.asarray(positions);command_ages=np.asarray(command_ages);slew=0.
        for i in range(1,len(positions)):slew=max(slew,float(np.max(abs(positions[i]-positions[:i])-b['scope'].wire_speed*(command_ages[i]-command_ages[:i,None])-2*25/65535)))
        gaps=np.diff(starts)/1e6;assert slew<1e-9 and gaps.min()>=50. and gaps.max()<=100.
        rows=[d for d in prepared if d['phase']=='RUNNING'];actual=np.array([d['feedback']['qpos_rad'] for d in rows]);refs=np.array([d['encoded']['sampled_reference_raw'] for d in rows]);kinds=[d['sample']['source_kind'] for d in rows]
        motion=directed_motion(actual,refs,kinds);assert not motion['passed'] and np.max(s['maximum_tracking_error_rad'][:7])<=np.deg2rad(.25)
        audit=s['native_audit'];assert audit['counts']['mit']==len(prepared)*8==s['actual_can_frames'] and audit['counts']['enable']==8 and audit['counts']['disable']==24 and not audit['unexpected'] and not audit['errors']
        fk=lambda q:b['g'].model.fk(b['registration'].model_q(q[:7]))[:3,3]
        tcp_actual=np.array([fk(q) for q in actual]);tcp_ref=np.array([fk(q) for q in refs])
        metrics=s['native_feedback_metrics'];assert metrics['disabled_epoch_starts']>=2 and metrics['discarded_pre_epoch_samples']>=8 and not o['watchdog_emergency_disables']
        result=dict(analysis_completed=True,evidence_consistency_passed=True,hardware_qualification_passed=False,
            startup_epoch_hardware_check_passed=True,software_and_return_passed=True,returned=True,all_eight_disabled=True,
            human_observation='几乎没动',human_confirmation_source='Direct user response call_9f1e38fc677e4315b1de497be19f2470',
            active_observations=len(obs),responses=len(receipts),rows_accounted=len(disposition),actual_mit_packets=len(prepared)*8,
            running_ticks=len(rows),effective_policy_ticks=len(consumed),hold_ticks=len(rows)-len(consumed),
            hold_reasons=dict(Counter(d['sample']['buffer_event'].get('reason','unspecified') for d in rows if d['sample']['source_kind']=='hold')),
            nominal_20hz_effective_tick_seconds=len(consumed)*.05,actual_peak_to_peak_deg=np.rad2deg(np.ptp(actual,axis=0)).tolist(),reference_peak_to_peak_deg=np.rad2deg(np.ptp(refs,axis=0)).tolist(),
            body_trim_max_deg=np.rad2deg(np.max(abs(np.array([d['encoded']['body_trim_rad'] for d in rows])),axis=0)).tolist(),
            following_pause_ticks=np.sum([d['sample']['reference_proposal']['following_paused_axes'] for d in rows],axis=0).tolist(),
            maximum_arm_tracking_deg=float(np.rad2deg(np.max(s['maximum_tracking_error_rad'][:7]))),motion_effectiveness=motion,
            nominal_FK_actual_excursion_mm=float(np.linalg.norm(tcp_actual-tcp_actual[0],axis=1).max()*1000),nominal_FK_reference_excursion_mm=float(np.linalg.norm(tcp_ref-tcp_ref[0],axis=1).max()*1000),FK_is_not_external_metrology=True,
            inference_RTT_ms=stat(rtts),source_to_response_ms=stat(ages),source_before_send_ms=stat(pre_send),server_inference_ms=stat(infer),
            peak_decoded_nominal_nm=peak.tolist(),maximum_decode_error_nm=decode_error,all_pairs_slew_excess_rad=slew,control_gap_ms=stat(gaps),cycle_ms=stat(cycles),
            startup_discarded_old_samples=metrics['discarded_pre_epoch_samples'],maximum_native_feedback_age_ms=metrics['max_feedback_age_ms'],
            original_limits_preserved=True,automatic_retry=False,can_opened=False,camera_opened=False,new_inference_requests=0,hardware_io_attempts=attempts,
            journals=journals,source_sha256=sha256(__file__),input_sha256={str(f):sha256(f) for f in [prep,path/'summary.json',path/'runtime_events.jsonl',path/'pipeline/pipeline_events.jsonl']})
    (out/'summary.json').write_text(json.dumps(result,indent=2));print(json.dumps(result))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);analyze(p.parse_args().output)
