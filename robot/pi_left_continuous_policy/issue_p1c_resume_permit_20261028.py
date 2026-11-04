"""Materialize the user's new, explicit P1c resume confirmation. No devices."""
import json,time
from pathlib import Path
root=Path('/home/timesame/openarm_reproduce_20261017/pi_left_continuous_policy')
p=json.loads((root/'runs/p1c_preparation_20261028_v5/preparation.json').read_text())
assert p['preparation_sha256']=='dea98f0f5e55ac02b003bc769ca4fc30a76718ae6811a9f4caacc4f18282738d'
folder=root/'runs/p1c_authorization_20261028_v2';folder.mkdir(exist_ok=False)
a=dict(hardware_execution_authorized=True,operator_present_and_path_clear=True,
 plan_sha256=p['plan']['plan_sha256'],scene_sha256=p['scope']['scene_sha256'],
 runtime_scope_sha256=p['scope']['scope_sha256'],preparation_sha256=p['preparation_sha256'],
 scope='continuous_left_runtime',right_arm_commanded=False,expires_at_unix=time.time()+300,
 human_confirmation='现场未变，同意接续，可观察执行',
 confirmation_scope='P1c independent resume: current-pose ramp, <=6s active policy, current-start return; no contact; no automatic retry')
with (folder/'authorization.json').open('x') as f:json.dump(a,f,ensure_ascii=False,indent=2)
print(str(folder/'authorization.json'))
