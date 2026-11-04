"""Read-only timing diagnosis of a preserved P1c run; never opens devices."""
import json,sys
from pathlib import Path
p=Path(sys.argv[1]);events=[json.loads(x) for x in (p/'runtime_events.jsonl').read_text().splitlines()]
outcomes={e['data']['command_id']:e for e in events if e['kind']=='dispatch_result'}
v=[e for e in events if e['kind']=='dispatch_prepared'];last=None
for e in v[-8:]:
 d=e['data'];o=outcomes[d['command_id']]['data'];sample=d['sample'];en=d['encoded'] or {}
 print(json.dumps(dict(phase=d['phase'],sample=sample and sample['sampled_ns'],start=d['control_monotonic_started_ns'],
  elapsed_ms=(o['finished_monotonic_ns']-d['control_monotonic_started_ns'])/1e6,
  prepare_ms=(d['dispatch_monotonic_started_ns']-d['control_monotonic_started_ns'])/1e6,
  model_ms=en.get('model_review',{}).get('cpu_ms'),passed=o['passed'],error=o.get('error'),row=sample and sample.get('row'))))
print('last buffer ticks')
for e in [json.loads(x) for x in (p/'pipeline/pipeline_events.jsonl').read_text().splitlines() if 'active_buffer_tick' in x][-8:]:
 print(json.dumps(e['data']['event']))
