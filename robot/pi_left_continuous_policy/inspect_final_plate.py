"""Saved final-view baseplate edges; no hardware, no inferred hidden corner."""
import argparse,json
from pathlib import Path
import cv2
import numpy as np
from analyze_p2_task_progress_20261028 import write_rgb_png
root=Path(__file__).resolve().parent
p=argparse.ArgumentParser();p.add_argument('--output',required=True);a=p.parse_args();out=Path(a.output);out.mkdir(parents=True,exist_ok=False)
raw=np.load(root/'runs/p2b_registration_static_20261028_v3_D_visible/rgbd/rgbd_3.npz')
image=raw['color_rgb'];gray=cv2.cvtColor(image,cv2.COLOR_RGB2GRAY);lines=cv2.createLineSegmentDetector().detect(gray)[0]
edges=[];marked=image.copy()
for line in np.asarray(lines).reshape(-1,4):
    x1,y1,x2,y2=map(float,line);mid=(line[:2]+line[2:])/2
    if not (283<mid[0]<389 and 296<mid[1]<397) or np.linalg.norm(line[:2]-line[2:])<18:continue
    index=len(edges);edges.append(dict(index=index,endpoints=line.tolist(),angle_deg=float(np.rad2deg(np.arctan2(y2-y1,x2-x1)))))
    cv2.line(marked,(round(x1),round(y1)),(round(x2),round(y2)),(0,255,0),1)
    cv2.putText(marked,str(index),(round(mid[0]),round(mid[1])),cv2.FONT_HERSHEY_SIMPLEX,.35,(255,0,0),1)
write_rgb_png(out/'plate_edges.png',cv2.resize(marked[285:408,275:400],None,fx=4,fy=4,interpolation=cv2.INTER_NEAREST))
write_rgb_png(out/'gripper_zoom.png',cv2.resize(image[230:305,210:305],None,fx=5,fy=5,interpolation=cv2.INTER_NEAREST))
result=dict(image_detected_lines=edges)
with (out/'summary.json').open('x') as f:json.dump(result,f,indent=2)
print(json.dumps(result))
