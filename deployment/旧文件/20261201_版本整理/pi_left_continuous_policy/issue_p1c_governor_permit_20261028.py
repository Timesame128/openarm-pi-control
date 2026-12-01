"""Single-use permit for the human-approved measured-error governor trial."""
import json
import time
from pathlib import Path

root = Path('/home/timesame/openarm_reproduce_20261017/pi_left_continuous_policy')
p = json.loads((root / 'runs/p1c_preparation_20261028_v11/preparation.json').read_text())
assert p['preparation_sha256'] == 'c6486536c2065d89b7fc3d3b5573f2f86046be7cd75ed3fec356b0bf1519d4d7'
folder = root / 'runs/p1c_authorization_20261028_v9'
folder.mkdir(exist_ok=False)
a = dict(
    hardware_execution_authorized=True,
    operator_present_and_path_clear=True,
    plan_sha256=p['plan']['plan_sha256'],
    scene_sha256=p['scope']['scene_sha256'],
    runtime_scope_sha256=p['scope']['scope_sha256'],
    preparation_sha256=p['preparation_sha256'],
    scope='continuous_left_runtime',
    right_arm_commanded=False,
    expires_at_unix=time.time() + 300,
    human_confirmation='同意误差调度，现场符合，可观察',
    confirmation_scope=('P1c v11 measured-error governor .10/.05deg, J2 excluded; '
                        'ORIGINAL .25deg qualification; <=6s policy; '
                        'return min5/max10s; total40s; no contact/retry'),
)
with (folder / 'authorization.json').open('x') as f:
    json.dump(a, f, ensure_ascii=False, indent=2)
print(str(folder / 'authorization.json'))
