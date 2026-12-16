"""Task obstacle data over the existing robot geometry; no policy targets/I/O."""
import json,re
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import mujoco
from openarm_control.runtime.runtime_scope import canonical
from openarm_control.sensing.observations import sha256


def scene_checked(value):
    if value.get('schema')!='pi05_task_scene_input_v1' or value.get('frame')!='openarm_left_base_link':raise ValueError('Unknown task scene frame')
    d=dict(value);claim=d.pop('scene_sha256',None)
    if canonical(d)!=claim:raise ValueError('Scene content changed')
    if not isinstance(value.get('objects'),list) or not value['objects']:raise ValueError('Empty task scene')
    names=set();targets=0
    for obj in value['objects']:
        name=obj['name']
        if not isinstance(name,str) or not re.fullmatch('[A-Za-z][A-Za-z0-9_]*',name) or name in names:raise ValueError('Invalid scene object name')
        names.add(name);targets+=obj['role']=='target'
        if obj['role'] not in ('target','obstacle'):raise ValueError('Unknown object role')
        p=np.asarray(obj['vertices_base_m'],float)
        if p.ndim!=2 or p.shape[1]!=3 or len(p)<4 or not np.isfinite(p).all() or np.linalg.matrix_rank(p-p.mean(axis=0))!=3:raise ValueError('Expected finite3D obstacle mesh')
    if targets!=1:raise ValueError('Expected one task target')
    return value


def apply_task_scene(bundle,path):
    path=Path(path);context=scene_checked(json.loads(path.read_text()))
    g=bundle['g'];old=g.m
    name=lambda i:mujoco.mj_id2name(old,mujoco.mjtObj.mjOBJ_GEOM,i)
    arm=[(name(i),link) for i,link in g.geoms]
    static=[name(i) for i in g.pedestals if name(i)!='task_raised_platform']
    doc=ET.fromstring(g.mjcf);world=doc.find('worldbody');asset=doc.find('asset')
    for child in list(world):
        if child.attrib.get('name') in ('task_raised_platform','task_bottle'):world.remove(child)
    for child in list(asset):
        if child.attrib.get('name') in ('task_raised_platform_mesh','task_bottle_prism_mesh'):asset.remove(child)
    target=None
    for obj in context['objects']:
        n='scene_'+obj['name'];vertices=np.asarray(obj['vertices_base_m'],float)
        ET.SubElement(asset,'mesh',name=n+'_mesh',vertex=' '.join(map(str,vertices.ravel())))
        ET.SubElement(world,'geom',name=n,type='mesh',mesh=n+'_mesh')
        if obj['role']=='target':target=n
        else:static.append(n)
    g.mjcf=ET.tostring(doc,encoding='unicode');g.m=mujoco.MjModel.from_xml_string(g.mjcf);g.d=mujoco.MjData(g.m)
    gid=lambda n:mujoco.mj_name2id(g.m,mujoco.mjtObj.mjOBJ_GEOM,n)
    g.geoms=[(gid(n),link) for n,link in arm];g.pedestals=[gid(n) for n in static]
    g.qadr=[g.m.jnt_qposadr[mujoco.mj_name2id(g.m,mujoco.mjtObj.mjOBJ_JOINT,n)] for n in g.joint_names[:7]+['openarm_left_finger_joint1','openarm_left_finger_joint2']]
    g.site=mujoco.mj_name2id(g.m,mujoco.mjtObj.mjOBJ_SITE,'reviewed_tcp')
    g.pairs=[(a,b,an,bn) for i,(a,an) in enumerate(g.geoms) for b,bn in g.geoms[i+1:] if frozenset((an,bn)) not in g.excluded]
    g.indices={i:k for k,(i,_) in enumerate(g.geoms)}
    g.pair_a=np.array([g.indices[a] for a,_,_,_ in g.pairs]);g.pair_b=np.array([g.indices[b] for _,b,_,_ in g.pairs])
    g.static_boxes=None;g.task_bottle_geom=gid(target);g.task_scene_config=context;g.task_finger_contact_authorized=False
    bundle['dynamics']=bundle['modules']['deployment_geometry'].Dynamics(bundle['modules']['root'],g)
    bundle['task_scene']=context
    return canonical(dict(robot_scene=bundle['scope'].value['scene_sha256'],task_scene_file_sha256=sha256(path)))
