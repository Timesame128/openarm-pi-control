"""Exact successful-reference replay, followed by explicit feedback reconstructions.

No CAN or model inference; measured source times and raw saved arrays retained.
The failing tick did not save a full feedback row, so candidates are labelled.
"""
import argparse,copy,json,traceback
from pathlib import Path
import numpy as np
from active_runtime import load_preparation
from encode_only import forbid_hardware_io
from scoped_references import ScopedNativeProvider

def main():
 a=argparse.ArgumentParser();a.add_argument('--preparation',required=True);a.add_argument('--run',required=True);a.add_argument('--output',required=True);a.add_argument('--fixed-candidate',action='store_true');x=a.parse_args()
 out=Path(x.output);out.mkdir(exist_ok=False);run=Path(x.run);result=dict(passed=False,hardware_control=False,actual_can_frames=0)
 with forbid_hardware_io() as attempts:
  if x.fixed_candidate:
   from verify_scoped_runtime import load_scoped_bundle
   from runtime_scope import RuntimeScope
   p=json.loads(Path(x.preparation).read_text());b=load_scoped_bundle(p['manifest'],p['p1_review']);b['scope']=RuntimeScope(p['scope'],b['modules'])
  else:p,b=load_preparation(x.preparation)
  report=json.loads((run/'summary.json').read_text());session=report['owner']['session']
  events=[json.loads(s) for s in (run/'runtime_events.jsonl').read_text().splitlines()]
  rows=[e['data'] for e in events if e['kind']=='dispatch_prepared' and e['data']['phase']=='RUNNING']
  ticks=[json.loads(s)['data']['event'] for s in (run/'pipeline/pipeline_events.jsonl').read_text().splitlines() if 'active_buffer_tick' in s]
  failed=ticks[-1];candidates=[('last_successful_feedback',copy.deepcopy(rows[-1]['feedback']))]
  metas=[json.loads(f.read_text()) for f in (run/'pipeline/observations').glob('observation_*.json')]
  eligible=[m for m in metas if m['source_timestamps_ns'][2]<=failed['tick_ns']]
  latest=max(eligible,key=lambda m:m['source_timestamps_ns'][2]);state=copy.deepcopy(rows[-1]['feedback'])
  with np.load(run/'pipeline/observations'/latest['input_file'],allow_pickle=False) as z:state['qpos_rad']=z['raw_motor_rad'].tolist()
  state['timestamp_ns']=latest['source_timestamps_ns'][2];state['axis_timestamp_ns']=[state['timestamp_ns']]*8
  candidates.append(('latest_published_raw_with_original_oldest_state_stamp',state));result['candidates']=[]
  if x.fixed_candidate:candidates=candidates[:1]
  for name,state in candidates:
   provider=ScopedNativeProvider(b['modules'],b['g'].model,b['registration'],b['scope'],session);maximum=0.
   for row in rows:
    provider.offer(row['sample']['buffer_event']);sample=provider.sample(row['sample']['sampled_ns'],row['feedback'])
    maximum=max(maximum,float(np.max(np.abs(sample['q']-row['sample']['q']))))
   provider.offer(failed);item=dict(candidate=name,replayed_successful_ticks=len(rows),maximum_reference_difference_rad=maximum,
    failed_tick=failed['tick_ns'],candidate_feedback_ns=state['timestamp_ns'],candidate_raw=state['qpos_rad'])
   try:
    sample=provider.sample(failed['tick_ns'],state);item['reproduced']=False
    if x.fixed_candidate:
     from runtime_model_guard import RuntimeModelGuard
     guard=RuntimeModelGuard(b['modules'],b['g'],b['dynamics'],b['scope'],b['previous']['historical_support_residual']['maximum_abs_torque_residual_nm'])
     desired=np.r_[sample['q'],rows[-1]['encoded']['sampled_reference_raw'][7]]
     item['fixed_future_model_review']=guard.review(sample,dict(feedback=state),desired)
   except Exception as exc:
    item.update(reproduced=True,error=repr(exc));tb=exc.__traceback__
    while tb:
     if tb.tb_frame.f_code.co_name=='step' and 'range_low' in tb.tb_frame.f_locals:
      local=tb.tb_frame.f_locals;item['details']={k:np.asarray(local[k]).tolist() for k in ('q0','v0','velocity','accel','low','high','range_low','range_high')}
      item['details']['speed']=provider.planner.engine.speed.tolist();item['details']['acceleration_limit']=provider.planner.engine.acceleration.tolist()
     tb=tb.tb_next
   result['candidates'].append(item)
  result.update(passed=all((not i['reproduced'] and i.get('fixed_future_model_review',{}).get('passed')) if x.fixed_candidate else (i['reproduced'] and i['maximum_reference_difference_rad']<1e-10) for i in result['candidates']),
   fixed_counterfactual=x.fixed_candidate,original_failure_remains_failed=True,hardware_io_attempts=attempts)
 (out/'summary.json').write_text(json.dumps(result,indent=2));print(json.dumps(result));return 0 if result['passed'] else 1

if __name__=='__main__':raise SystemExit(main())
