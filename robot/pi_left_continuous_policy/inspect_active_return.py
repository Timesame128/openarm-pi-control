"""Read-only diagnosis of recorded return arrival and holding thresholds."""
import json,sys
from pathlib import Path
import numpy as np
p=json.loads(Path(sys.argv[1]).read_text());folder=Path(sys.argv[2]);events=[json.loads(l) for l in (folder/'runtime_events.jsonl').read_text().splitlines()]
rows=[e['data'] for e in events if e['kind']=='dispatch_prepared' and e['data']['encoded'] is not None]
goal=np.asarray(p['scope']['start_raw']);qstep=25/65535
for phase in ('RUNNING','BRAKING','RETURNING','RETURN_HOLD'):
 a=[r for r in rows if r['phase']==phase]
 if not a:continue
 q=np.asarray([r['feedback']['qpos_rad'] for r in a]);last=q[-10:]
 print(json.dumps(dict(phase=phase,n=len(a),duration_s=(a[-1]['sample']['sampled_ns']-a[0]['sample']['sampled_ns'])/1e9,
  last_error_rad=(q[-1]-goal).tolist(),last10_span_rad=np.ptp(last,axis=0).tolist(),span_codes=(np.ptp(last,axis=0)/qstep).tolist(),
  stable_position=bool(np.max(abs(q[-1,:7]-goal[:7]))<=.003),stable_arm=bool(np.max(np.ptp(last[:,:7],axis=0))<=2*qstep+1e-10),
  j2_position=bool(abs(q[-1,1]-goal[1])<=2*qstep+1e-10),j2_span=bool(np.ptp(last[:,1])<=qstep+1e-10),
  last_velocity_rad_s=a[-1]['feedback']['qvel_rad_s'],last_trim_rad=a[-1]['encoded']['body_trim_rad'])))
a=[r for r in rows if r['phase']=='RETURN_HOLD']
for r in a[-12:]:
 print(json.dumps(dict(age=r['encoded']['age_s'],q=r['feedback']['qpos_rad'],reference=r['encoded']['sampled_reference_raw'],
  trim=r['encoded']['body_trim_rad'],limited=[t.get('limited') for t in r['packets']],nominal=[t['nominal_nm'] for t in r['packets']])))
