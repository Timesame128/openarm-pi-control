"""Robot geometry, clearance envelopes and inverse-dynamics load checks."""
import importlib.util
import json
from pathlib import Path
import mujoco
import numpy as np
from openarm_control.motion.cartesian_reference import Registration

REQUIRED=dict(self_distance_m=.002,pedestal_distance_m=.002,table_height_m=.034,right_reserved_distance_m=.020)

def geometry_bundle(modules,scene):
    root=modules['root'];scene=Path(scene)
    g=modules['deployment_geometry'].geometry(root,scene,official_finger_geometry=True)
    source=root/'pi_left_bottle_task_v2_20261027_cj31od5n/task_scene.py'
    spec=importlib.util.spec_from_file_location('p1_existing_task_scene',source)
    task=importlib.util.module_from_spec(spec);spec.loader.exec_module(task)
    # Keep the original world placement. Never move the platform with a fallen arm.
    g=task.add_task_scene(g,json.loads((scene/'task_scene.json').read_text()))
    dynamics=modules['deployment_geometry'].Dynamics(root,g)
    cfg=json.loads((root/'pi_left_libero_contract_20261020/task_tool_gripper_calibration.json').read_text())
    registration=Registration(cfg['policy_from_arm_base_matrix'],cfg['openarm_tcp_to_policy_eef_matrix'],cfg['motor_sign'],cfg['motor_offset_rad'])
    return g,dynamics,registration,source

def geom_radii(g):
    """Per-geom, per-ancestor hinge lever bounds; compiled mesh recentering included."""
    result=[]
    joint_map={int(g.qadr[i]):min(i,7) for i in range(9)}
    for geom,_ in g.geoms:
        mesh=int(g.m.geom_dataid[geom]);a=int(g.m.mesh_vertadr[mesh]);n=int(g.m.mesh_vertnum[mesh])
        radius=float(np.linalg.norm(g.m.mesh_vert[a:a+n],axis=1).max())+float(np.linalg.norm(g.m.geom_pos[geom]))
        body=int(g.m.geom_bodyid[geom]);bounds=np.zeros(8)
        while body:
            for joint in range(g.m.body_jntadr[body],g.m.body_jntadr[body]+g.m.body_jntnum[body]):
                if g.m.jnt_type[joint]!=mujoco.mjtJoint.mjJNT_HINGE:raise ValueError('Only hinge chains are supported')
                index=joint_map[int(g.m.jnt_qposadr[joint])]
                pivot=float(np.linalg.norm(g.m.jnt_pos[joint]))
                bounds[index]=max(bounds[index],radius+pivot);radius+=2*pivot
            radius+=float(np.linalg.norm(g.m.body_pos[body]));body=int(g.m.body_parentid[body])
        result.append(bounds)
    return np.asarray(result)

def robot_clearance_constraints(g,radii):
    """Nominal robot gaps and the same joint-box lever coefficients."""
    indices={geom:i for i,(geom,_) in enumerate(g.geoms)};constraints=[]
    for a,b,_,_ in g.pairs:
        ra=radii[indices[a]].copy();rb=radii[indices[b]].copy()
        common=(ra>0)&(rb>0);ra[common]=0.;rb[common]=0.
        gap=float(mujoco.mj_geomDistance(g.m,g.d,a,b,.2,None))
        constraints.append(('self_distance_m',gap,ra+rb))
    for i,(geom,link) in enumerate(g.geoms):
        if link=='openarm_left_base_link':continue
        gap=float(g._vertices(geom)[:,1].min())-g.right_boundary_left_y
        constraints.append(('right_reserved_distance_m',gap,radii[i].copy()))
    return constraints

def tube_clearance(g,radii,delta):
    """Distance lower bounds for a joint box around the CURRENT g.set_q pose.

    Shared ancestor rotations are rigid common transforms and cancel for self
    distance. Static/plane checks retain all ancestors. This is model geometry,
    not a bound on unknown real tracking or on motion after motor disable.
    """
    delta=np.asarray(delta)
    bounds=dict(self_distance_m=.2,pedestal_distance_m=.2,table_height_m=10.,right_reserved_distance_m=10.)
    for key,gap,coeff in robot_clearance_constraints(g,radii):
        bounds[key]=min(bounds[key],gap-float(coeff@delta))
    obstacles=list(g.pedestals)+[g.task_bottle_geom]
    for i,(geom,link) in enumerate(g.geoms):
        motion=float(radii[i]@delta);vertices=g._vertices(geom)
        world=vertices@g.task_from_base[:3,:3].T+g.task_from_base[:3,3]
        bounds['table_height_m']=min(bounds['table_height_m'],float(world[:,2].min())-motion)
        if link=='openarm_left_base_link':continue
        for obstacle in obstacles:
            gap=float(mujoco.mj_geomDistance(g.m,g.d,geom,obstacle,.2,None))
            bounds['pedestal_distance_m']=min(bounds['pedestal_distance_m'],gap-motion)
    return bounds

def load_at(dynamics,point):
    gravity=dynamics.gravity(point['q'])[:7].copy();m=dynamics.m;d=dynamics.d
    d.qvel[dynamics.va]=np.r_[point['v'][:7],point['v'][7],point['v'][7]]
    mujoco.mj_forward(m,d);dense=np.zeros((m.nv,m.nv))
    mujoco.mj_fullM(m,d,dense)
    acceleration=np.zeros(m.nv);acceleration[dynamics.va]=np.r_[point['a'][:7],point['a'][7],point['a'][7]]
    return gravity,(dense@acceleration+d.qfrc_bias-d.qfrc_passive)[dynamics.va[:7]]
