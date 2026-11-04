"""One-run permission for the explicitly approved newly measured start."""
import json,time
from pathlib import Path
root=Path('/home/timesame/openarm_reproduce_20261017/pi_left_continuous_policy')
p=json.loads((root/'runs/p1c_preparation_20261028_v7/preparation.json').read_text())
assert p['preparation_sha256']=='0df18efd889a6c3492de13e8675e99d7e54ecef76911e0a0fb1fcb3597bbc592'
folder=root/'runs/p1c_authorization_20261028_v4';folder.mkdir(exist_ok=False)
a=dict(hardware_execution_authorized=True,operator_present_and_path_clear=True,
 plan_sha256=p['plan']['plan_sha256'],scene_sha256=p['scope']['scene_sha256'],
 runtime_scope_sha256=p['scope']['scope_sha256'],preparation_sha256=p['preparation_sha256'],
 scope='continuous_left_runtime',right_arm_commanded=False,expires_at_unix=time.time()+300,
 human_confirmation='同意当前起点接续，现场符合，可观察',
 confirmation_scope='P1c measured-current-start version: ramp, <=6s active policy, current-start return; no contact; no automatic retry')
with (folder/'authorization.json').open('x') as f:json.dump(a,f,ensure_ascii=False,indent=2)
print(str(folder/'authorization.json'))
