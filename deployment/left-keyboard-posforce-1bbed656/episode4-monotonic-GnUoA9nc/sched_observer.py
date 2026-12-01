import json
from pathlib import Path
import sys
import time
out = Path(__file__).resolve().parent
base = Path("/proc") / sys.argv[1]
rows = []
while base.exists() and not (out/"timing.npz").exists():
    try:
        t = time.monotonic_ns()
        sched = [int(n) for n in (base/"schedstat").read_text().split()]
        state = (base/"stat").read_text().rsplit(")",1)[1].split()[0]
        wait_channel = (base/"wchan").read_text().strip()
        rows.append([t,*sched,state,wait_channel])
    except (FileNotFoundError, ProcessLookupError):
        break
    time.sleep(.02)
with (out/"scheduler.json").open("x") as f:
    json.dump(rows,f,separators=(",",":"))
