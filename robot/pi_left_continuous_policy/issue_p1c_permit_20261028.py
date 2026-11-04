"""Materialize the human's explicit one-run P1c confirmation; no devices."""
import json,time
from pathlib import Path
root=Path('/home/timesame/openarm_reproduce_20261017/pi_left_continuous_policy')
p=json.loads((root/'runs/p1c_preparation_20261028_v4/preparation.json').read_text())
assert p['preparation_sha256']=='78c4615a67f494515b46fef8dceab6119d83496c35b0561b28212f45788721dd'
folder=root/'runs/p1c_authorization_20261028_v1';folder.mkdir(exist_ok=False)
a=dict(hardware_execution_authorized=True,operator_present_and_path_clear=True,
 plan_sha256=p['plan']['plan_sha256'],scene_sha256=p['scope']['scene_sha256'],
 runtime_scope_sha256=p['scope']['scope_sha256'],preparation_sha256=p['preparation_sha256'],
 scope='continuous_left_runtime',right_arm_commanded=False,expires_at_unix=time.time()+300,
 human_confirmation='同意方案，现场符合，可持续观察执行',
 confirmation_scope='P1c current pose ramp, <=6s active policy, current-start return; no object contact; no automatic retry')
with (folder/'authorization.json').open('x') as f:json.dump(a,f,ensure_ascii=False,indent=2)
print(str(folder/'authorization.json'))
