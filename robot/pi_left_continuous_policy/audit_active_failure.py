"""Audit a preserved failed run without claiming hardware qualification."""
import argparse,json
from pathlib import Path
import numpy as np
from encode_only import forbid_hardware_io,frozen_components
from execution_journal import verify_journal
from observations import sha256


def audit(preparation,run,post_stop,output):
 run=Path(run);output=Path(output);output.mkdir(exist_ok=False)
 result=dict(evidence_audit_passed=False,hardware_qualification_passed=False,error=None)
 try:
  with forbid_hardware_io() as attempts:
   p=json.loads(Path(preparation).read_text());m=frozen_components(p['manifest'])
   for name,h in p['source_sha256'].items():assert sha256(Path(preparation).parent/'sources'/name)==h
   s=json.loads((run/'summary.json').read_text());assert not s['passed'] and s['hardware_control']
   assert s['preparation_sha256']==p['preparation_sha256']
   events=[json.loads(l) for l in (run/'runtime_events.jsonl').read_text().splitlines()]
   outcomes={e['data']['command_id']:e['data'] for e in events if e['kind']=='dispatch_result'}
   vectors=[e['data'] for e in events if e['kind']=='dispatch_prepared'];known=0;peaks=np.zeros(8);err=0.;starts=[];cycles=[]
   for d in vectors:
    r=outcomes[d['command_id']];known+=r.get('actual_can_frames',r.get('actual_can_frames_known_submitted',0))
    if d['encoded'] is not None:
     starts.append(d['control_monotonic_started_ns']);cycles.append((r['finished_monotonic_ns']-d['control_monotonic_started_ns'])/1e6)
    for i,packet in enumerate(d['packets']):
     b=bytes.fromhex(packet['payload_hex']);lim=m['execution_core'].oa.Motor.get_limit_param(m['execution_core'].TYPES[i])
     q=((b[0]<<8)|b[1])*2*lim.pMax/65535-lim.pMax;v=((b[2]<<4)|(b[3]>>4))*2*lim.vMax/4095-lim.vMax
     kp=(((b[3]&15)<<8)|b[4])*500/4095;kd=((b[5]<<4)|(b[6]>>4))*5/4095
     ff=(((b[6]&15)<<8)|b[7])*2*lim.tMax/4095-lim.tMax
     tau=kp*(q-d['feedback']['qpos_rad'][i])+kd*(v-d['feedback']['qvel_rad_s'][i])+ff
     assert packet['can_id']==packet['motor_id']==i+1 and abs(tau)<=p['plan']['command_budget_nm'][i]+1e-9
     peaks[i]=max(peaks[i],abs(tau));err=max(err,abs(tau-packet['nominal_nm']))
   assert known==s['actual_can_frames']==s['native_audit']['counts']['mit']
   assert not s['native_audit']['unexpected'] and not s['native_audit']['errors'] and s['native_bus_before_close']['healthy']
   stop=json.loads(Path(post_stop).read_text());assert stop['passed'] and stop['final']['motor_status_codes']==[0]*8
   assert stop['control_frames_transmitted']==stop['enable_frames']==stop['disable_frames']==0
   last=vectors[-1];lastout=outcomes[last['command_id']]
   result.update(evidence_audit_passed=True,original_error=s['error'],original_phase=s['owner']['phase'],
    original_stop_confirmation=s['owner']['disabled_confirmed'],later_independent_stop_confirmed=True,
    active_observations=s['pipeline']['published'],real_policy_requests=s['pipeline']['requests'],real_policy_responses=s['pipeline']['responses'],
    independently_decoded_packets=8*len(vectors),known_submitted_packets=known,decoded_nominal_error_nm=err,peak_nominal_nm=peaks.tolist(),
    last_cycle_ms=cycles[-1],last_start_gap_ms=(starts[-1]-starts[-2])/1e6,
    last_gate_age_from_previous_cycle_start_ms=(lastout['finished_monotonic_ns']-starts[-2])/1e6,
    last_result_known_submitted=lastout.get('actual_can_frames_known_submitted'),
    main_and_emergency_disable_frames=s['native_audit']['counts']['disable'],
    shutdown_error_was_not_logged_in_old_version=True,
    stop_receive_burst_explanation='Inference: repeated disable/mirror bursts can exceed64 audit frames; reproduced in software, old snapshot exceptions were not recorded',
    journal=verify_journal(run/'runtime_events.jsonl'),pipeline_journal=verify_journal(run/'pipeline/pipeline_events.jsonl'),
    hardware_io_attempts=attempts,input_sha256={str(f):sha256(f) for f in [Path(preparation),run/'summary.json',Path(post_stop)]})
 except Exception as exc:result['error']=repr(exc)
 (output/'summary.json').write_text(json.dumps(result,indent=2));return result


if __name__=='__main__':
 a=argparse.ArgumentParser()
 for key in ('preparation','run','post-stop','output'):a.add_argument('--'+key,required=True)
 x=a.parse_args();r=audit(x.preparation,x.run,x.post_stop,x.output);print(json.dumps(r));raise SystemExit(0 if r['evidence_audit_passed'] else 1)
