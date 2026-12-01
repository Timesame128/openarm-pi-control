"""Conservative raised platform and bottle; intentional finger contact is scoped."""
import json,math,hashlib
from pathlib import Path
import xml.etree.ElementTree as ET
import mujoco
import numpy as np
from scipy.spatial import ConvexHull


def add_task_scene(g,config):
    if config['support_height_m']!=.125 or config['platform_front_from_initial_tcp_m']!=.215:
        raise ValueError('Task scene differs from operator measurements')
    if config['bottle_diameter_m']!=.065 or config['bottle_height_m']!=.20:
        raise ValueError('Wrong target dimensions')
    old=g.m
    names=[(mujoco.mj_id2name(old,mujoco.mjtObj.mjOBJ_GEOM,i),link) for i,link in g.geoms]
    static=[mujoco.mj_id2name(old,mujoco.mjtObj.mjOBJ_GEOM,i) for i in g.pedestals]
    doc=ET.fromstring(g.mjcf);world=doc.find('worldbody');asset=doc.find('asset')
    tcp=np.asarray(config['initial_tcp_base_m'],float)
    # Infinite for the entire reachable arm in +X/Y, conservatively replacing
    # unknown platform width/depth. Measurements are inflated by10mm plus the
    # retained24mm vertical registration allowance.
    front=float(tcp[0]+.215-.010);back=1.5
    top=-.674+.125+.010+.024;bottom=-.724
    platform_points=np.array([[x,y,z] for x in [front,back]
                              for y in [-1.5,1.5] for z in [bottom,top]])
    ET.SubElement(asset,'mesh',name='task_raised_platform_mesh',
                  vertex=' '.join(map(str,platform_points.ravel())))
    ET.SubElement(world,'geom',name='task_raised_platform',type='mesh',mesh='task_raised_platform_mesh')
    # A circumscribed prism conservatively covers the cylinder and15mm
    # horizontal location uncertainty. Only the two fingers may later contact
    # this target, after a separate live alignment gate.
    radius=.065/2+.015;count=32;outer=radius/math.cos(math.pi/count)
    points=[]
    for z in [-.674+.125-.010,-.674+.125+.20+.010]:
        for a in np.arange(count)*2*np.pi/count:
            points.append([tcp[0]+.25+outer*math.cos(a),tcp[1]+outer*math.sin(a),z])
    points=np.asarray(points)
    ET.SubElement(asset,'mesh',name='task_bottle_prism_mesh',vertex=' '.join(map(str,points.ravel())))
    ET.SubElement(world,'geom',name='task_bottle',type='mesh',mesh='task_bottle_prism_mesh')
    g.mjcf=ET.tostring(doc,encoding='unicode');g.m=mujoco.MjModel.from_xml_string(g.mjcf);g.d=mujoco.MjData(g.m)
    gid=lambda n:mujoco.mj_name2id(g.m,mujoco.mjtObj.mjOBJ_GEOM,n)
    g.geoms=[(gid(name),link) for name,link in names]
    g.pedestals=[gid(name) for name in static]+[gid('task_raised_platform')]
    g.qadr=[g.m.jnt_qposadr[mujoco.mj_name2id(g.m,mujoco.mjtObj.mjOBJ_JOINT,n)]
            for n in g.joint_names[:7]+['openarm_left_finger_joint1','openarm_left_finger_joint2']]
    g.site=mujoco.mj_name2id(g.m,mujoco.mjtObj.mjOBJ_SITE,'reviewed_tcp')
    g.pairs=[(a,b,an,bn) for i,(a,an) in enumerate(g.geoms) for b,bn in g.geoms[i+1:]
             if frozenset((an,bn)) not in g.excluded]
    g.indices={geom:i for i,(geom,_) in enumerate(g.geoms)}
    g.pair_a=np.array([g.indices[a] for a,_,_,_ in g.pairs]);g.pair_b=np.array([g.indices[b] for _,b,_,_ in g.pairs])
    g.static_boxes=None;g.task_scene_config=config;g.task_bottle_geom=gid('task_bottle')
    g.task_finger_contact_authorized=False
    original=g.collision
    def collision(q,gripper,limits):
        result=original(q,gripper,limits)
        nearest=.2;violations=[]
        for geom,link in g.geoms:
            intentional=(g.task_finger_contact_authorized and
                         link in ('openarm_left_ee_link1','openarm_left_ee_link2'))
            if intentional:continue
            gap=float(mujoco.mj_geomDistance(g.m,g.d,geom,g.task_bottle_geom,.2,None));nearest=min(nearest,gap)
            if gap<limits.self_clearance_m:violations.append(dict(link=link,distance_m=gap))
        result['target_minimum_distance_m']=nearest;result['target_collision_violations']=violations
        # Existing continuous certificates cover all static distance via the
        # same pedestal-distance channel; do not omit the target from gaps.
        result['pedestal_minimum_distance_m']=min(result['pedestal_minimum_distance_m'],nearest)
        result['passed']=bool(result['passed'] and not violations)
        return result
    g.collision=collision
    return g
