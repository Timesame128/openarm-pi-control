from pathlib import Path
import sys
import types
from unittest.mock import patch
import pytest
import yaml

out=Path(__file__).resolve().parent
root=out.parent
field=out/'field'
sys.path.insert(0,str(root/'tests'))
import test_collection_owner
sys.path.insert(0,str(field))
with patch.dict(sys.modules, {"dora": types.ModuleType("dora")}):
    import drag_follower, drag_clock, drag_driver, drag_trajectory, split_control
for module in (drag_follower,drag_clock,drag_driver,drag_trajectory,split_control):
    assert Path(module.__file__).resolve().parent == field, module.__file__
graph=yaml.safe_load((field/'graph.yaml').read_text())
owner=next(n for n in graph['nodes'] if n['id']=='drag-left')
assert list(owner['inputs'])==['command','record_result']
assert Path(owner['args'].split()[1]).samefile(field/'drag_follower.py')
assert Path(owner['env']['OPENARM_LEFT_DRAG_REPLAY']).samefile(field/'drag_trajectory.npz')
assert drag_follower.control_events is drag_clock.control_events
print('Verified episode-4 field modules and launch graph',flush=True)
sys.exit(pytest.main(['-q',str(out/'test_episode4_clock.py'),str(root/'tests/test_split_control.py'),
                     str(root/'tests/test_drag_damping_dynamics.py')]))
