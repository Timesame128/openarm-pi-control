from pathlib import Path
import time
import numpy as np
out = Path(__file__).resolve().parent
tick = 20_000_000
rows = []
deadline = time.monotonic_ns() + tick
while True:
    time.sleep(max(0., (deadline-time.monotonic_ns())/1e9))
    now = time.monotonic_ns()
    rows.append((now, deadline))
    deadline += max(1, (now-deadline)//tick+1)*tick
    if len(rows)%50 == 0 and (out/"timing.npz").exists():
        break
    if now-rows[0][0] > 350_000_000_000:
        break
np.save(out/"system-wake.npy", np.array(rows, np.int64))
