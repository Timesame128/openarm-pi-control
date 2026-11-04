"""Human-approved stricter trajectory correction, ORIGINAL0.25deg acceptance."""
import json,time
from pathlib import Path
root=Path('/home/timesame/openarm_reproduce_20261017/pi_left_continuous_policy')
p=json.loads((root/'runs/p1c_preparation_20261028_v9/preparation.json').read_text())
assert p['preparation_sha256']=='d28414a4d27523d1593f78252fc64fe59d83e3643daea09f0f58e9aa0e08054f'
folder=root/'runs/p1c_authorization_20261028_v7';folder.mkdir(exist_ok=False)
a=dict(hardware_execution_authorized=True,operator_present_and_path_clear=True,
 plan_sha256=p['plan']['plan_sha256'],scene_sha256=p['scope']['scene_sha256'],
 runtime_scope_sha256=p['scope']['scope_sha256'],preparation_sha256=p['preparation_sha256'],
 scope='continuous_left_runtime',right_arm_commanded=False,expires_at_unix=time.time()+300,
 human_confirmation='现场符合，同意按原标准执行',
 confirmation_scope='P1c v9 stricter interior-turn constraints; ORIGINAL0.25deg acceptance; <=6s policy; return min5/max10s; total40s; no contact/retry')
with (folder/'authorization.json').open('x') as f:json.dump(a,f,ensure_ascii=False,indent=2)
print(str(folder/'authorization.json'))
