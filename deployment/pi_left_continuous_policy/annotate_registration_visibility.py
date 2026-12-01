"""Numeric calibration annotation on a saved frame, not a synthetic scene."""
import json
from pathlib import Path
import cv2
import numpy as np
from analyze_p2_task_progress_20261028 import write_rgb_png
root=Path(__file__).resolve().parent
p=root/'runs/p2b_baseplate_pnp_20261028_v2_so3/summary.json';data=json.loads(p.read_text())
image=np.load(root/'runs/p2b_registration_static_20261028_v2_corners/rgbd/rgbd_3.npz')['color_rgb'].copy()
for name,(x,y) in zip('ABCD',data['four_line_intersections_color_px']):
    color=(0,255,0) if name!='D' else (255,150,0)
    cv2.circle(image,(round(x),round(y)),6,color,2)
    cv2.putText(image,name,(round(x)+7,round(y)),cv2.FONT_HERSHEY_SIMPLEX,.6,color,2)
cv2.putText(image,'D: extrapolated, occluded',(305,139),cv2.FONT_HERSHEY_SIMPLEX,.42,(255,150,0),1)
out=root/'runs/p2b_baseplate_pnp_20261028_v2_so3/corner_visibility.png';write_rgb_png(out,image)
print(out)
