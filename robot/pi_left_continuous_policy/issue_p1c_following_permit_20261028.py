"""Human-approved LOWER reference rates with ORIGINAL0.25deg qualification."""
import json,time
from pathlib import Path
root=Path('/home/timesame/openarm_reproduce_20261017/pi_left_continuous_policy')
p=json.loads((root/'runs/p1c_preparation_20261028_v10/preparation.json').read_text())
assert p['preparation_sha256']=='7c24de206f7fde4c5634462a70afc32af4777f7db08c43627969aca18241bf1a'
folder=root/'runs/p1c_authorization_20261028_v8';folder.mkdir(exist_ok=False)
a=dict(hardware_execution_authorized=True,operator_present_and_path_clear=True,
 plan_sha256=p['plan']['plan_sha256'],scene_sha256=p['scope']['scene_sha256'],
 runtime_scope_sha256=p['scope']['scope_sha256'],preparation_sha256=p['preparation_sha256'],
 scope='continuous_left_runtime',right_arm_commanded=False,expires_at_unix=time.time()+300,
 human_confirmation='同意降低速率，现场符合，可观察',
 confirmation_scope='P1c v10: LOWER reference0.25deg/s, body accel1deg/s2; ORIGINAL0.25deg qualification; <=6s policy; return min5/max10s; total40s; no contact/retry')
with (folder/'authorization.json').open('x') as f:json.dump(a,f,ensure_ascii=False,indent=2)
print(str(folder/'authorization.json'))
