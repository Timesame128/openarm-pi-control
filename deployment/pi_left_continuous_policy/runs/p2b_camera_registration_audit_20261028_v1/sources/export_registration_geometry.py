"""Saved-state CAD export for camera registration; no device constructors.

Collision pedestal hulls contain safety padding and MUST NOT be fitted as CAD.
Only original arm triangles are exported here. The encoder snapshot is a static
hypothesis, not a claim that it was synchronized with the saved depth image.
"""
import os
for _name in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):
    os.environ[_name]='1'
import argparse
import json
from pathlib import Path
import struct
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from encode_only import forbid_hardware_io, frozen_components
from observations import sha256


def export(output, state, static_capture=None):
    output=Path(output);output.mkdir(exist_ok=False,parents=True)
    state=Path(state);data=json.loads(state.read_text());q=np.array(data['final']['qpos_rad'])
    with forbid_hardware_io() as attempts:
        m=frozen_components(Path(__file__).parent/'baseline_manifest.json')
        scene=m['root']/'pi_left_bottle_task_v2_20261027_cj31od5n/approach_preparation/scene'
        g=m['deployment_geometry'].geometry(m['root'],scene,official_finger_geometry=True)
        g.set_q(q[:7],q[7]);rng=np.random.default_rng(20261028)
        clouds=[];normals=[];labels=[];names=[];links=[]
        for label,(geom,link) in enumerate(g.geoms):
            vertices=g._vertices(geom);mesh=int(g.m.geom_dataid[geom])
            start=int(g.m.mesh_faceadr[mesh]);count=int(g.m.mesh_facenum[mesh])
            # MuJoCo faces index this mesh's re-centered vertices; _vertices
            # restores its exact compiled body/geom transform into arm base.
            faces=np.asarray(g.m.mesh_face[start:start+count],int)
            tri=vertices[faces];cross=np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0])
            area=np.linalg.norm(cross,axis=1);valid=area>1e-14
            tri=tri[valid];cross=cross[valid];area=area[valid]
            ids=rng.choice(len(tri),3000,p=area/area.sum())
            uv=rng.random((len(ids),2));uv=np.where((uv.sum(axis=1)>1)[:,None],1-uv,uv)
            cloud=tri[ids,0]+uv[:,0,None]*(tri[ids,1]-tri[ids,0])+uv[:,1,None]*(tri[ids,2]-tri[ids,0])
            normal=cross[ids]/area[ids,None]
            clouds.append(cloud);normals.append(normal);labels.append(np.full(len(cloud),label));names.append(link)
            links.append(dict(name=link,center_m=cloud.mean(axis=0).tolist(),bounds_m=[vertices.min(axis=0).tolist(),vertices.max(axis=0).tolist()]))
        with (output/'robot_surface.npz').open('xb') as f:
            np.savez_compressed(f,points_base_m=np.vstack(clouds),normals_base=np.vstack(normals),labels=np.concatenate(labels),link_names=np.array(names))
        # Independent fixed structure, kept OUT of the arm fit. Read the
        # original STL, not the 24 mm expanded collision cover in SceneGeometry.
        assembly=ET.fromstring((scene/'assembly/assembly.urdf').read_text())
        fixed=[];fixed_sources=[]
        for c in assembly.find("link[@name='openarm_body_link0']").findall('collision'):
            mesh=c.find('geometry/mesh');path=Path(mesh.get('filename'));blob=path.read_bytes()
            count=struct.unpack_from('<I',blob,80)[0]
            if len(blob)!=84+50*count:raise ValueError('Expected original binary STL')
            dtype=np.dtype([('normal','<f4',(3,)),('vertices','<f4',(3,3)),('attr','<u2')])
            tri=np.frombuffer(blob,dtype=dtype,offset=84,count=count)['vertices'].astype(float)
            tri*=np.array([float(v) for v in mesh.get('scale','1 1 1').split()])
            origin=c.find('origin');T=np.eye(4)
            if origin is not None:
                T[:3,3]=[float(v) for v in origin.get('xyz','0 0 0').split()]
                T[:3,:3]=Rotation.from_euler('xyz',[float(v) for v in origin.get('rpy','0 0 0').split()]).as_matrix()
            T=g.left_from_body@T;tri=tri@T[:3,:3].T+T[:3,3]
            areas=np.linalg.norm(np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0]),axis=1)
            ids=rng.choice(len(tri),60000,p=areas/areas.sum());uv=rng.random((len(ids),2))
            uv=np.where((uv.sum(axis=1)>1)[:,None],1-uv,uv)
            fixed.append(tri[ids,0]+uv[:,0,None]*(tri[ids,1]-tri[ids,0])+uv[:,1,None]*(tri[ids,2]-tri[ids,0]))
            fixed_sources.append(dict(file=str(path),sha256=sha256(path)))
        with (output/'fixed_pedestal_surface.npz').open('xb') as f:np.savez_compressed(f,points_base_m=np.vstack(fixed))
    association=json.loads(Path(static_capture).read_text()) if static_capture else None
    if association:
        if association['owner_summary_sha256']!=sha256(state):raise ValueError('Static pose owner differs')
        if not association['passed'] or not association['static_pose_time_association_bounded']:raise ValueError('Static pose association failed')
    result=dict(passed=True,hardware_io_attempts=attempts,hardware_control=False,can_opened=False,
        state=str(state),state_sha256=sha256(state),qpos_rad=q.tolist(),state_timestamp_ns=data['final']['timestamp_ns'],
        time_synchronized_with_depth=False,source='frozen original left-arm collision mesh triangles; no padded pedestal hulls',
        mesh_sha256=sha256(output/'robot_surface.npz'),links=links,
        fixed_pedestal_sha256=sha256(output/'fixed_pedestal_surface.npz'),fixed_sources=fixed_sources,
        static_pose_time_association_bounded=bool(association),
        static_capture_summary_sha256=sha256(static_capture) if association else None)
    with (output/'summary.json').open('x') as f:json.dump(result,f,indent=2)
    print(json.dumps(result))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);p.add_argument('--state',required=True);p.add_argument('--static-capture');a=p.parse_args();export(a.output,a.state,a.static_capture)
