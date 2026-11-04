"""Project held-out original pedestal CAD into saved native depth; no I/O."""
import argparse,json
from pathlib import Path
import cv2
import numpy as np
from analyze_p2_task_progress_20261028 import write_rgb_png

p=argparse.ArgumentParser();p.add_argument('--root',required=True);a=p.parse_args();root=Path(a.root)
report=json.loads((root/'runs/p2b_camera_registration_20261028_v2_static/summary.json').read_text())
cap=root/'runs/p2b_registration_static_20261028_v1/rgbd';meta=json.loads((cap/'summary.json').read_text())
model=np.load(root/'runs/p2b_registration_geometry_20261028_v2_static/fixed_pedestal_surface.npz')['points_base_m']
T=np.array(report['best_candidate']['base_from_depth_camera']);i=meta['depth_intrinsics']
def project(x):
    c=(x-T[:3,3])@T[:3,:3]
    return np.c_[c[:,0]/c[:,2]*i['fx']+i['ppx'],c[:,1]/c[:,2]*i['fy']+i['ppy']],c[:,2]
raw=np.load(cap/'rgbd_3.npz');depth=raw['depth_z16'];gray=np.uint8(np.clip(depth.astype(float)/1400,0,1)*255)
image=np.repeat(gray[:,:,None],3,axis=2);uv,z=project(model)
for (x,y),v in zip(uv[::4],z[::4]):
    if 0<=x<640 and 0<=y<480 and v>.1:cv2.circle(image,(int(x),int(y)),1,(255,150,0),-1)
corners=np.array([[x,y,-.698] for x in [-.155,.095] for y in [-.126,.064]])
uv,z=project(corners)
for k,(x,y) in enumerate(uv):
    cv2.circle(image,(round(x),round(y)),5,(255,0,255),2);cv2.putText(image,str(k),(round(x)+5,round(y)),cv2.FONT_HERSHEY_SIMPLEX,.6,(255,0,255),2)
path=root/'runs/p2b_camera_registration_20261028_v2_static/fixed_cad_on_native_depth.png'
write_rgb_png(path,image)
print(json.dumps(dict(corners_base_m=corners.tolist(),candidate_projected_corners_native_depth_px=uv.tolist(),image=str(path))))
