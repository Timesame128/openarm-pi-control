"""One-run permit from explicit human approval of bounded return settling."""
import json,time
from pathlib import Path
root=Path('/home/timesame/openarm_reproduce_20261017/pi_left_continuous_policy')
p=json.loads((root/'runs/p1c_preparation_20261028_v8/preparation.json').read_text())
assert p['preparation_sha256']=='559d6f76a517036b753f0aaedbb9122f3d33ae4d5b22e0ddeca2ed02ab39a7e0'
folder=root/'runs/p1c_authorization_20261028_v6';folder.mkdir(exist_ok=False)
a=dict(hardware_execution_authorized=True,operator_present_and_path_clear=True,
 plan_sha256=p['plan']['plan_sha256'],scene_sha256=p['scope']['scene_sha256'],
 runtime_scope_sha256=p['scope']['scope_sha256'],preparation_sha256=p['preparation_sha256'],
 scope='continuous_left_runtime',right_arm_commanded=False,expires_at_unix=time.time()+300,
 human_confirmation='同意修正版，现场符合，可观察执行',
 confirmation_scope='P1c v8: <=6s policy, original arrival thresholds, return settle min5/max10s, total40s; no contact; no retry')
with (folder/'authorization.json').open('x') as f:json.dump(a,f,ensure_ascii=False,indent=2)
print(str(folder/'authorization.json'))
