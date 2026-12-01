from pathlib import Path
import bisect,json,subprocess
import numpy as np
import cv2

p=Path(__file__).resolve().parent
capture=json.loads((p/"replay_camera"/"captures.json").read_text())
t0,t1=[ph["observed_time_ns"] for ph in (capture["phases"][0],capture["phases"][-1])]
views=[]
for name,width in (("main",480),("wrist_left",576)):
    files=sorted((p/"replay_camera"/"episodes"/"0"/"cameras"/name).glob("*.jpeg"))
    views.append(dict(files=files,times=[int(f.stem) for f in files],index=-1,width=width,frame=np.zeros((360,width,3),np.uint8)))
fps=15
n=int(np.ceil((t1-t0)*fps/1e9))
enc=cv2.VideoWriter(str(p/"dual_camera.mp4"),cv2.VideoWriter_fourcc(*"mp4v"),fps,(1056,360))
if not enc.isOpened(): raise RuntimeError("Video encoder could not open")
try:
    for k in range(n):
        stamp=t0+(k*1000000000)//fps
        for view in views:
            idx=bisect.bisect_right(view["times"],stamp)-1
            if idx>=0 and view["index"]!=idx:
                frame=cv2.imread(str(view["files"][idx]))
                if frame is None: raise ValueError(str(view["files"][idx]))
                view["frame"]=cv2.resize(frame,(view["width"],360),interpolation=cv2.INTER_AREA)
                view["index"]=idx
        enc.write(np.hstack([view["frame"] for view in views]))
finally:
    enc.release()
print("Encoded",n,"paired frames",flush=True)
