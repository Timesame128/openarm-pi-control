"""Current-view fixed-base features and exact original CAD; saved files only."""
import os
for n in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):os.environ[n]='1'
import argparse,json,struct,xml.etree.ElementTree as ET
from pathlib import Path
import cv2
import numpy as np
from scipy.spatial.transform import Rotation
from encode_only import forbid_hardware_io
from observations import sha256
from analyze_p2_task_progress_20261028 import write_rgb_png


def origin(elem):
    T=np.eye(4)
    if elem is not None:
        T[:3,3]=np.fromstring(elem.get('xyz','0 0 0'),sep=' ')
        T[:3,:3]=Rotation.from_euler('xyz',np.fromstring(elem.get('rpy','0 0 0'),sep=' ')).as_matrix()
    return T


def run(capture,output):
    root=Path(__file__).resolve().parent;cap=Path(capture);out=Path(output);out.mkdir(parents=True,exist_ok=False)
    assembly=root.parent/'pi_left_bottle_task_v2_20261027_cj31od5n/approach_preparation/scene/assembly/assembly.urdf'
    with forbid_hardware_io() as attempts:
        xml=ET.fromstring(assembly.read_text());joint=xml.find("joint[@name='openarm_left_base_link_mount_joint']")
        assert joint.get('type')=='fixed' and joint.find('parent').get('link')=='openarm_body_link0'
        left_from_body=np.linalg.inv(origin(joint.find('origin')))
        parts=[];sources=[]
        for item in xml.find("link[@name='openarm_body_link0']").findall('collision'):
            mesh=item.find('geometry/mesh');path=Path(mesh.get('filename'));blob=path.read_bytes()
            count=struct.unpack_from('<I',blob,80)[0];assert len(blob)==84+50*count
            dtype=np.dtype([('normal','<f4',(3,)),('vertices','<f4',(3,3)),('attr','<u2')])
            tri=np.frombuffer(blob,dtype=dtype,count=count,offset=84)['vertices'].astype(float)
            tri*=np.fromstring(mesh.get('scale','1 1 1'),sep=' ')
            T=left_from_body@origin(item.find('origin'));tri=tri@T[:3,:3].T+T[:3,3]
            parts.append(tri);sources.append(dict(file=str(path),sha256=sha256(path)))
        triangles=np.concatenate(parts);cross=np.cross(triangles[:,1]-triangles[:,0],triangles[:,2]-triangles[:,0])
        areas=np.linalg.norm(cross,axis=1)/2;horizontal=np.ptp(triangles[:,:,2],axis=1)<1e-7
        levels=np.round(triangles[:,0,2],6);planes=[]
        for z in np.unique(levels[horizontal]):
            ok=horizontal&(levels==z);vertices=triangles[ok].reshape(-1,3)
            planes.append(dict(z_left_base_m=float(z),area_m2=float(areas[ok].sum()),
                bounds_left_base_m=[vertices.min(0).tolist(),vertices.max(0).tolist()]))
        planes.sort(key=lambda p:p['area_m2'],reverse=True)
        with (out/'fixed_triangles.npz').open('xb') as f:np.savez_compressed(f,triangles_base_m=triangles)
        meta=json.loads((cap/'summary.json').read_text());data=np.load(cap/meta['samples'][2]['file'])
        assert sha256(cap/meta['samples'][2]['file'])==meta['samples'][2]['sha256']
        image=data['color_rgb'].copy();gray=cv2.cvtColor(image,cv2.COLOR_RGB2GRAY)
        lines=cv2.createLineSegmentDetector().detect(gray)[0];selected=[]
        for line in np.asarray(lines).reshape(-1,4):
            mid=(line[:2]+line[2:])/2
            if not (250<mid[0]<355 and 335<mid[1]<437) or np.linalg.norm(line[:2]-line[2:])<12:continue
            idx=len(selected);selected.append(dict(index=idx,endpoints=line.tolist()))
            cv2.line(image,tuple(np.rint(line[:2]).astype(int)),tuple(np.rint(line[2:]).astype(int)),(0,255,0),1)
            cv2.putText(image,str(idx),tuple(np.rint(mid).astype(int)),cv2.FONT_HERSHEY_SIMPLEX,.30,(255,0,0),1)
        write_rgb_png(out/'baseplate_features.png',cv2.resize(image[325:442,245:365],None,fx=5,fy=5,interpolation=cv2.INTER_NEAREST))
        report=dict(passed=True,source='original fixed pedestal collision STL; no padded collision cover',
            left_from_body=left_from_body.tolist(),assembly=str(assembly),assembly_sha256=sha256(assembly),
            sources=sources,triangles=len(triangles),mesh_sha256=sha256(out/'fixed_triangles.npz'),
            horizontal_planes=planes[:12],image_detected_lines=selected,
            capture_summary_sha256=sha256(cap/'summary.json'),frame_sha256=meta['samples'][2]['sha256'],
            camera_view_epoch=cap.name,source_sha256=sha256(__file__),hardware_io_attempts=attempts,
            can_opened=False,camera_opened=False,hardware_control=False,inference_requests=0)
    (out/'summary.json').write_text(json.dumps(report,indent=2));print(json.dumps(report))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--capture',required=True);p.add_argument('--output',required=True)
    a=p.parse_args();run(a.capture,a.output)
