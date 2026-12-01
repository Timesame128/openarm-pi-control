from pathlib import Path
import hashlib
import shutil
import os
import yaml

out = Path(__file__).resolve().parent
root = out.parent
folder = root/"collection"
graph = root/"dataflow-left-drag.yaml"
test = root/"tests/test_drag_teaching.py"
follower = folder/"drag_follower.py"
clock = folder/"drag_clock.py"
def once(src, old, new):
    if src.count(old) != 1: raise ValueError(old)
    return src.replace(old, new)
s = follower.read_text()
s = once(s, "from drag_driver import DragDriver","from drag_clock import control_events\nfrom drag_driver import DragDriver")
s = once(s, 'for event in node:\n            if event["type"] == "STOP":\n                break\n            if event["type"] != "INPUT":\n                continue', 'for event in control_events(node):')
graph_text = once(graph.read_text(), '      tick:\n        source: dora/timer/millis/20\n        queue_size: 1\n', '')
assert set(yaml.safe_load(graph_text)["nodes"][0]["inputs"]) == {"command","record_result"}
t = once(test.read_text(),'assert nodes["drag-left"]["inputs"]["tick"]["source"]=="dora/timer/millis/20"',
                        'assert set(nodes["drag-left"]["inputs"]) == {"command", "record_result"}')
backup = out/"before_clock_source"
backup.mkdir()
assert not clock.exists()
for path in (follower, graph, test):
    shutil.copy2(path,backup/path.name)
shutil.copy2(out/'drag_clock.py',clock)
for path, text in ((follower,s),(graph,graph_text),(test,t)):
    staged=backup/(path.name+".new")
    shutil.copy2(path,staged)
    original=path.read_bytes()
    linebreak = "\r\n" if b"\r\n" in original else "\n"
    staged.write_bytes(text.replace("\n",linebreak).encode())
    os.replace(staged,path)
print("Updated drag clock, owner and graph; originals in", backup)
