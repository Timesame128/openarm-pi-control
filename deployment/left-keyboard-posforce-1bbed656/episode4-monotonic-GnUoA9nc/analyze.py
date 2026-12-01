from pathlib import Path
import collections
import json
import re
import numpy as np

p=Path(__file__).resolve().parent
z=np.load(p/"timing.npz")
a={k:v for k,v in zip(z["columns"].tolist(),z["ticks"].T)}
def stats(ms):
    return {k:round(float(n),3) for k,n in zip(("median","p99","max"),np.percentile(ms,[50,99,100]))}
e=a["entry_ns"]
prev=a["previous_exit_ns"]
pub=a["publish_end_ns"]
wall=a["wall_ns"]
flag=a["sent"].astype(bool)
dispatch=a["encode_end_ns"][flag]
source=json.loads((p/"started.json").read_text())
capture=json.loads((p/"replay_camera"/"captures.json").read_text())
reached = len(z["targets"]) > 0 and np.array_equal(z["targets"][-1], z["expected_end"]) and capture["phases"][-1]["phase"]=="hold"
views={}
series={}
for view,number in capture["frames"].items():
    ns=np.array(sorted(int(f.stem) for f in (p/"replay_camera"/"episodes"/"0"/"cameras"/view).glob("*.jpeg")))
    assert number==len(ns) and len(ns)>1
    series[view]=ns
    views[view]=dict(frames=number,span_s=round((ns[-1]-ns[0])/1e9,3),gap_ms=stats(np.diff(ns)/1e6))
w=np.load(p/"system-wake.npy")
wake=w[(w[:,0]>=e[0]) & (w[:,1]<=e[-1])]
hb=(e-a["previous_dispatch_end_ns"])/1e6
wall_epoch=wall[0]-e[0]
sched=json.loads((p/"scheduler.json").read_text()) if (p/"scheduler.json").exists() else []
st=np.array([row[0] for row in sched], dtype=np.int64)
def incident(i):
    l=e[max(0,i-1)]; r=pub[i]
    in_window=w[(w[:,1]<r)&(w[:,0]>l)]
    srows=[sched[j] for j in range(max(0,int(st.searchsorted(l))-1),min(len(sched),int(st.searchsorted(r))+1))]
    sd=None if len(srows)<2 else dict(span_ms=round((srows[-1][0]-srows[0][0])/1e6,3),
                cpu_ms=round((srows[-1][1]-srows[0][1])/1e6,3),
                runqueue_wait_ms=round((srows[-1][2]-srows[0][2])/1e6,3),
                sampled_states=dict(collections.Counter(row[4]+"/"+row[5] for row in srows)))
    camera={}
    for view,arr in series.items():
        idx=np.flatnonzero((arr[:-1]<wall_epoch+r)&(arr[1:]>wall_epoch+l))
        if len(idx): camera[view]=round(float(np.diff(arr)[idx].max())/1e6,3)
    return dict(t_s=round((e[i]-e[0])/1e9,4),heartbeat_ms=round(float(hb[i]),3),
                previous_callback_ms=round((pub[i-1]-e[i-1])/1e6,3) if i else 0,
                outside_callback_ms=round((e[i]-prev[i])/1e6,3),
                callback_ms=round((pub[i]-e[i])/1e6,3),
                wake_late_ms=round(float(max(in_window[:,0]-in_window[:,1]))/1e6,3) if len(in_window) else None,
                camera_gap_ms=camera,scheduler=sd)
stages={}
t0=e
for label,key in [("recorded_feedback","feedback_end_ns"),("gravity","gravity_end_ns"),("adaptive_sampling","sample_end_ns"),("offline_encoding","encode_end_ns"),("publish","publish_end_ns")]:
    stages[label]=stats((a[key]-t0)/1e6)
    t0=a[key]
delay=np.diff(e,prepend=e[0])/1e6
long=(hb>200)|(delay>200)|((pub-e)>200e6)
r=dict(duration_s=source["duration_s"],measured_s=round((e[-1]-e[0])/1e9,6),tick_count=len(e),
       synthetic_batches=int(flag.sum()),native_can_tx_during=int((p/"tx_after.txt").read_text())-int((p/"tx_before.txt").read_text()),
       before=json.loads((p/"before.json").read_text())["states"],after=json.loads((p/"after.json").read_text())["states"],
       reached_final_target=bool(reached),heartbeat_exceed_count=int((hb>200).sum()),
       heartbeat_at_entry_ms=stats(hb),interarrival_ms=stats(delay[1:]),callback_ms=stats((pub-e)/1e6),
       thread_cpu_ms=stats((a["cpu_end_ns"]-a["cpu_start_ns"])/1e6),outside_callback_ms=stats((e[1:]-prev[1:])/1e6),
       synthetic_batch_gap_ms=stats(np.diff(dispatch)/1e6),stages_ms=stages,
       control_tick_queue_drops=sum("WARN" in s and "drag-left:" in s and "Discarding event for input `tick`" in s for s in (p/"run.log").read_text().splitlines()),
       independent_wake_lateness_ms=stats((wake[:,0]-wake[:,1])/1e6),camera=views,
       incidents=[incident(i) for i in np.flatnonzero(long)],
       largest_entry_gap=incident(int(np.argmax(delay))),largest_heartbeat=incident(int(np.argmax(hb))),
       largest_callback=incident(int(np.argmax(pub-e))))
(p/"diagnostic.json").write_text(json.dumps(r,indent=2,ensure_ascii=False))
print(json.dumps(r,ensure_ascii=False))
