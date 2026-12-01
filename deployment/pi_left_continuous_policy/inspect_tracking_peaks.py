"""Existing RUNNING feedback/reference peak analysis; no device API."""
import json,sys
from pathlib import Path
import numpy as np
events=[json.loads(s) for s in (Path(sys.argv[1])/'runtime_events.jsonl').read_text().splitlines()]
rows=[e['data'] for e in events if e['kind']=='dispatch_prepared' and e['data']['phase']=='RUNNING']
q=np.asarray([r['feedback']['qpos_rad'] for r in rows]);ref=np.asarray([r['encoded']['sampled_reference_raw'] for r in rows])
for i in range(7):
 k=int(np.argmax(np.abs(q[:,i]-ref[:,i])));r=rows[k]
 print(json.dumps(dict(joint=i+1,peak_deg=float(np.rad2deg(abs(q[k,i]-ref[k,i]))),policy_age_s=(r['sample']['sampled_ns']-rows[0]['sample']['sampled_ns'])/1e9,
  reference_velocity_deg_s=float(np.rad2deg(r['sample']['velocity'][i])),q_rad=q[k,i],reference_rad=ref[k,i],
  trim_rad=r['encoded']['body_trim_rad'][i],nominal_nm=r['packets'][i]['nominal_nm'])))
