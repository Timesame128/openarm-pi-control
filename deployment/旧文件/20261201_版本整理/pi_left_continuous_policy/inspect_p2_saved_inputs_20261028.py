"""Inspect saved P1c schemas only; no devices, cameras, network or inference."""
import json
from collections import Counter
from pathlib import Path
import numpy as np

root = Path('/home/timesame/openarm_reproduce_20261017/pi_left_continuous_policy')
run = root / 'runs/p1c_hardware_20261028_v9'
rows = [json.loads(x) for x in (run / 'runtime_events.jsonl').read_text().splitlines()]
pipe = [json.loads(x) for x in (run / 'pipeline/pipeline_events.jsonl').read_text().splitlines()]
print('event_counts', Counter(x['kind'] for x in rows))
for e in rows:
    if e['kind'] == 'dispatch_prepared' and e['data']['phase'] == 'RUNNING' and e['data']['sample']['source_kind'] == 'action_shadow':
        d = e['data']
        print('first_active_sample', json.dumps(d['sample']))
        print('first_active_encoded_keys', list(d['encoded']))
        break
for e in pipe:
    if e['kind'] == 'active_response':
        print('first_response_keys', list(e['data']))
        print('first_receipt', json.dumps(e['data']['receipt']))
        break
metas = sorted((run / 'pipeline/observations').glob('observation_*.json'), key=lambda f: int(f.stem.split('_')[-1]))
for path in (metas[0], metas[len(metas)//2], metas[-1]):
    m = json.loads(path.read_text())
    print('observation', json.dumps(m))
    with np.load(path.parent / m['input_file'], allow_pickle=False) as z:
        print('npz_shapes', {k: list(z[k].shape) for k in z.files})
