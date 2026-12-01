"""Diagnostic visual-vs-collision geometry, saved frames only.

Check Collada node matrix conventions against the matching ORIGINAL STL local
frame before evaluating any camera points. Do not silently rotate a visual mesh
to improve camera residuals. Ambiguous conventions are reported, not approved.
"""
import os
for _name in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):os.environ[_name]='1'
import argparse,json,struct
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial import cKDTree
import cv2,mujoco
from encode_only import forbid_hardware_io,frozen_components
from observations import sha256

NS={'c':'http://www.collada.org/2005/11/COLLADASchema'}


def dae_points(path):
    r=ET.parse(path);geometries={x.get('id'):x for x in r.findall('.//c:geometry',NS)};cloud=[]
    for node in r.findall('.//c:visual_scene/c:node',NS):
        inst=node.find('c:instance_geometry',NS)
        if inst is None:continue
        mesh=geometries[inst.get('url').lstrip('#')].find('c:mesh',NS)
        vertex=mesh.find('c:vertices/c:input[@semantic="POSITION"]',NS).get('source').lstrip('#')
        floats=mesh.find('c:source[@id="'+vertex+'"]/c:float_array',NS)
        points=np.fromstring(floats.text,sep=' ').reshape(-1,3)
        matrix=node.find('c:matrix',NS);T=np.eye(4) if matrix is None else np.fromstring(matrix.text,sep=' ').reshape(4,4)
        cloud.append((points,T))
    if not cloud:raise ValueError('No supported simple Collada nodes')
    return cloud


def dae_triangles(path):
    r=ET.parse(path);geometries={x.get('id'):x for x in r.findall('.//c:geometry',NS)};triangles=[]
    for node in r.findall('.//c:visual_scene/c:node',NS):
        inst=node.find('c:instance_geometry',NS)
        if inst is None:continue
        mesh=geometries[inst.get('url').lstrip('#')].find('c:mesh',NS)
        vertex=mesh.find('c:vertices/c:input[@semantic="POSITION"]',NS).get('source').lstrip('#')
        points=np.fromstring(mesh.find('c:source[@id="'+vertex+'"]/c:float_array',NS).text,sep=' ').reshape(-1,3)
        matrix=node.find('c:matrix',NS);T=np.eye(4) if matrix is None else np.fromstring(matrix.text,sep=' ').reshape(4,4)
        for primitive in mesh.findall('c:triangles',NS):
            inputs=primitive.findall('c:input',NS);stride=max(int(i.get('offset')) for i in inputs)+1
            offset=int(next(i for i in inputs if i.get('semantic')=='VERTEX').get('offset'))
            ids=np.fromstring(primitive.find('c:p',NS).text,sep=' ',dtype=int).reshape(-1,stride)[:,offset].reshape(-1,3)
            triangles.append((points[ids],T))
    if not triangles:raise ValueError('No supported Collada triangle primitives')
    return triangles


def exact_surface_distance(points,triangles):
    # AABB lower bounds + nearest-vertex upper bound retain EVERY potentially
    # closer triangle. This is exact on the parsed mesh, not k-nearest faces.
    lo=triangles.min(1);hi=triangles.max(1);vertices=triangles.reshape(-1,3);tree=cKDTree(vertices)
    upper,_=tree.query(points);result=[]
    for point,bound in zip(points,upper):
        gap=np.maximum(0,np.maximum(lo-point,point-hi));keep=np.sum(gap*gap,axis=1)<=bound*bound+1e-12
        tri=triangles[keep];a=tri[:,0];v=tri[:,1]-a;w=tri[:,2]-a;d=point-a
        vv=np.sum(v*v,1);ww=np.sum(w*w,1);vw=np.sum(v*w,1);dv=np.sum(d*v,1);dw=np.sum(d*w,1)
        den=vv*ww-vw*vw;safe=den>1e-20
        alpha=np.divide(ww*dv-vw*dw,den,out=np.zeros_like(den),where=safe)
        beta=np.divide(vv*dw-vw*dv,den,out=np.zeros_like(den),where=safe)
        inside=safe&(alpha>=0)&(beta>=0)&(alpha+beta<=1)
        normal=np.cross(v,w);nn=np.sum(normal*normal,1)
        plane=np.divide(np.sum(d*normal,1)**2,nn,out=np.full_like(nn,np.inf),where=nn>1e-20)
        best=np.where(inside,plane,np.inf)
        for left,right in ((0,1),(1,2),(2,0)):
            edge=tri[:,right]-tri[:,left];rel=point-tri[:,left];length=np.sum(edge*edge,1)
            t=np.clip(np.divide(np.sum(rel*edge,1),length,out=np.zeros_like(length),where=length>1e-20),0,1)
            best=np.minimum(best,np.sum((rel-t[:,None]*edge)**2,axis=1))
        result.append(np.sqrt(best.min()))
    return np.array(result)


def run(output):
    root=Path(__file__).resolve().parent;out=Path(output);out.mkdir(parents=True,exist_ok=False)
    report=json.loads((root/'runs/p2b_registration_final_20261028_v4_mount_diagnosis/summary.json').read_text())
    T=np.array(report['image_only_pnp_solutions'][0]['base_from_depth_camera'])
    cap=root/'runs/p2b_registration_static_20261028_v3_D_visible/rgbd';data=np.load(cap/'rgbd_3.npz')
    with forbid_hardware_io() as attempts:
        modules=frozen_components(root/'baseline_manifest.json')
        scene=modules['root']/'pi_left_bottle_task_v2_20261027_cj31od5n/approach_preparation/scene'
        g=modules['deployment_geometry'].geometry(modules['root'],scene,official_finger_geometry=True)
        q=json.loads((root/'runs/p2b_registration_geometry_20261028_v4_D_visible/summary.json').read_text())['qpos_rad']
        g.set_q(q[:7],q[7]);xml=ET.fromstring(g.xml);results=[];posed=[];posed_triangles=[]
        for geom,link in g.geoms:
            elem=xml.find("link[@name='"+link+"']");visual=elem.find('visual/geometry/mesh');collision=elem.find('collision/geometry/mesh')
            if visual is None or not visual.get('filename').endswith('.dae'):continue
            path=Path(visual.get('filename'));parts=dae_points(path)
            cp=Path(collision.get('filename'));blob=cp.read_bytes();count=struct.unpack_from('<I',blob,80)[0]
            dtype=np.dtype([('normal','<f4',(3,)),('vertices','<f4',(3,3)),('attr','<u2')])
            collision_local=np.frombuffer(blob,dtype=dtype,offset=84,count=count)['vertices'].reshape(-1,3).astype(float)
            collision_local*=np.array([float(x) for x in collision.get('scale','1 1 1').split()])
            scale=np.array([float(x) for x in visual.get('scale','1 1 1').split()]);tree=cKDTree(collision_local)
            variants=[]
            for transpose in (False,True):
                points=np.vstack([p@(t.T if transpose else t)[:3,:3].T+(t.T if transpose else t)[:3,3] for p,t in parts])*scale
                distance,_=tree.query(points)
                variants.append((float(np.median(distance)),float(np.percentile(distance,95)),points,transpose))
            variants.sort(key=lambda v:v[:2]);median,p95,points,transpose=variants[0]
            # This comparison is made in the original link frame, entirely
            # independently of the RGB-D, pose estimate and part annotation.
            bid=mujoco.mj_name2id(g.m,mujoco.mjtObj.mjOBJ_BODY,link)
            world=points@g.d.xmat[bid].reshape(3,3).T+g.d.xpos[bid]
            tris=np.vstack([tri@(t.T if transpose else t)[:3,:3].T+(t.T if transpose else t)[:3,3] for tri,t in dae_triangles(path)])*scale
            posed_triangles.append(tris@g.d.xmat[bid].reshape(3,3).T+g.d.xpos[bid])
            posed.append(world);results.append(dict(link=link,visual_file=str(path),visual_sha256=sha256(path),
                original_collision_file=str(cp),collision_sha256=sha256(cp),visual_vertices=len(points),
                chosen_node_matrix_transposed=transpose,local_visual_to_collision_vertex_median_m=median,
                local_visual_to_collision_vertex_p95_m=p95,
                alternative_convention_median_m=variants[1][0],alternative_convention_p95_m=variants[1][1],
                visual_points_in_base_bounds_m=[world.min(0).tolist(),world.max(0).tolist()]))
        model=np.vstack(posed);tree=cKDTree(model);uv=np.floor(data['texture_uv_color']*[640,480]).astype(int)
        ix=np.clip(uv[:,:,0],0,639);iy=np.clip(uv[:,:,1],0,479);valid=data['valid_depth_mask']&data['texture_valid_mask'];checks=[]
        polygons={
            'gripper_housing':[[238,266],[247,261],[270,262],[279,268],[271,281],[247,281],[238,274]],
            'wrist_visible_patch':[[263,246],[272,245],[276,252],[268,258],[261,254]]}
        for name,poly in polygons.items():
            mask=np.zeros((480,640),np.uint8);cv2.fillPoly(mask,[np.array(poly,np.int32)],1)
            p=data['points_xyz_depth_m'][valid&(mask[iy,ix]>0)].astype(float)
            query=p@T[:3,:3].T+T[:3,3];errors,_=tree.query(query)
            exact=exact_surface_distance(query,np.vstack(posed_triangles))
            checks.append(dict(name=name,points=len(p),median_m=float(np.median(errors)),p95_m=float(np.percentile(errors,95)),
                distance_to_visual_vertices_not_triangles=True,exact_visual_surface_median_m=float(np.median(exact)),
                exact_visual_surface_p95_m=float(np.percentile(exact,95)),exact_visual_surface_maximum_m=float(exact.max())))
        result=dict(analysis_completed=True,validated=False,hardware_control=False,can_opened=False,camera_opened=False,
            sources=results,heldout_visual_vertex_checks=checks,source_registration_sha256=sha256(root/'runs/p2b_registration_final_20261028_v4_mount_diagnosis/summary.json'),
            caution='Nearest visual vertices are an upper bound on nearest surface distance; node orientation and source frame remain separately reported',
            hardware_io_attempts=attempts,source_sha256=sha256(__file__))
    with (out/'summary.json').open('x') as f:json.dump(result,f,indent=2,allow_nan=False)
    print(json.dumps(result));return result


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);a=p.parse_args();run(a.output)
