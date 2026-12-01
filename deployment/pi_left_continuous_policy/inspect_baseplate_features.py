"""Saved-image zoom and original STL face dimensions for identifiable corners."""
import argparse,json,struct
from pathlib import Path
import cv2
import numpy as np
from analyze_p2_task_progress_20261028 import write_rgb_png

p=argparse.ArgumentParser();p.add_argument('--output',required=True);a=p.parse_args();out=Path(a.output);out.mkdir(parents=True,exist_ok=False)
root=Path(__file__).resolve().parent
g=json.loads((root/'runs/p2b_registration_geometry_20261028_v2_static/summary.json').read_text())
source=Path(g['fixed_sources'][0]['file']);blob=source.read_bytes();count=struct.unpack_from('<I',blob,80)[0]
dtype=np.dtype([('normal','<f4',(3,)),('vertices','<f4',(3,3)),('attr','<u2')])
tri=np.frombuffer(blob,dtype=dtype,offset=84,count=count)['vertices'].astype(float)*.001
cross=np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0]);areas=np.linalg.norm(cross,axis=1)/2
horizontal=np.ptp(tri[:,:,2],axis=1)<1e-7;z=np.round(tri[:,0,2],6);planes=[]
for level in np.unique(z[horizontal]):
    good=horizontal&(z==level);vertices=tri[good].reshape(-1,3)
    planes.append(dict(z_body_m=float(level),z_left_base_m=float(level-.698),area_m2=float(areas[good].sum()),
        bounds_body_m=[vertices.min(axis=0).tolist(),vertices.max(axis=0).tolist()]))
planes.sort(key=lambda d:d['area_m2'],reverse=True)
raw=np.load(root/'runs/p2b_registration_static_20261028_v2_corners/rgbd/rgbd_3.npz')
crop=raw['color_rgb'][150:275,300:465];write_rgb_png(out/'baseplate_zoom.png',cv2.resize(crop,None,fx=4,fy=4,interpolation=cv2.INTER_NEAREST))
write_rgb_png(out/'gripper_zoom.png',cv2.resize(raw['color_rgb'][105:210,280:355],None,fx=5,fy=5,interpolation=cv2.INTER_NEAREST))
gray=cv2.cvtColor(raw['color_rgb'],cv2.COLOR_RGB2GRAY);lines=cv2.createLineSegmentDetector().detect(gray)[0]
edges=[];edge_image=raw['color_rgb'].copy()
for line in np.asarray(lines).reshape(-1,4):
    x1,y1,x2,y2=map(float,line);mid=(line[:2]+line[2:])/2
    if not (325<mid[0]<460 and 165<mid[1]<260) or np.linalg.norm(line[:2]-line[2:])<20:continue
    index=len(edges);edges.append(dict(index=index,endpoints=line.tolist(),angle_deg=float(np.rad2deg(np.arctan2(y2-y1,x2-x1)))))
    cv2.line(edge_image,(round(x1),round(y1)),(round(x2),round(y2)),(0,255,0),1)
    cv2.putText(edge_image,str(index),(round(mid[0]),round(mid[1])),cv2.FONT_HERSHEY_SIMPLEX,.35,(255,0,0),1)
write_rgb_png(out/'plate_edges_zoom.png',cv2.resize(edge_image[150:275,300:465],None,fx=4,fy=4,interpolation=cv2.INTER_NEAREST))
result=dict(horizontal_CAD_faces=planes[:10],crop_origin_color_px=[300,150],scale=4,image_detected_lines=edges)
with (out/'summary.json').open('x') as f:json.dump(result,f,indent=2)
print(json.dumps(result))
