"""Official pedestal + whole right-side exclusion, without reading right CAN."""
import hashlib
import json
from pathlib import Path
import sys
import struct
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.spatial import ConvexHull


def pedestal_slabs(path,scale,thickness=.04):
    """Conservative union: clip every original triangle at each Z slab, then hull.

    This preserves the base-plate/column recess that one global convex hull fills.
    Triangle vertices and all edge/plane intersections are retained before hulls.
    """
    data=Path(path).read_bytes();n=struct.unpack_from('<I',data,80)[0]
    if len(data)!=84+50*n:raise ValueError('Expected official binary STL')
    dtype=np.dtype([('normal','<f4',(3,)),('vertices','<f4',(3,3)),('attr','<u2')])
    triangles=np.frombuffer(data,dtype=dtype,offset=84,count=n)['vertices'].astype(float)*scale
    vertices=triangles.reshape(-1,3)
    edges=np.concatenate([triangles[:,[0,1]],triangles[:,[1,2]],triangles[:,[2,0]]])
    low,high=vertices[:,2].min(),vertices[:,2].max()
    cuts=np.linspace(low,high,int(np.ceil((high-low)/thickness))+1)
    slabs=[]
    for bottom,top in zip(cuts[:-1],cuts[1:]):
        groups=[vertices[(vertices[:,2]>=bottom-1e-10)&(vertices[:,2]<=top+1e-10)]]
        for plane in (bottom,top):
            dz=edges[:,1,2]-edges[:,0,2]
            mask=(np.abs(dz)>1e-12)&(np.minimum(edges[:,0,2],edges[:,1,2])<=plane)&(np.maximum(edges[:,0,2],edges[:,1,2])>=plane)
            e=edges[mask];fraction=(plane-e[:,0,2])/(e[:,1,2]-e[:,0,2])
            groups.append(e[:,0]+fraction[:,None]*(e[:,1]-e[:,0]))
        points=np.unique(np.round(np.vstack(groups),10),axis=0)
        if len(points)<4:continue
        hull=ConvexHull(points)
        slabs.append(dict(bottom=float(bottom),top=float(top),vertices=points[hull.vertices],equations=hull.equations))
    if not slabs:raise ValueError('Empty pedestal decomposition')
    # Independent random boundary samples must be enclosed by their slab hull.
    rng=np.random.default_rng(271)
    tri=triangles[rng.integers(0,len(triangles),1000)]
    bary=rng.dirichlet([1,1,1],len(tri));samples=np.sum(tri*bary[:,:,None],axis=1)
    for point in samples:
        possible=[s for s in slabs if s['bottom']-1e-9<=point[2]<=s['top']+1e-9]
        if not any(np.all(s['equations'][:,:3]@point+s['equations'][:,3]<=1e-8) for s in possible):
            raise ValueError('Pedestal conservative-cover regression failed')
    return slabs


def make_geometry(root,exported,assembly):
    sys.path.insert(0,str(Path(root)/'pi_left_offline_adapter_20261021_v2'))
    from offline_adapter import Geometry
    return SceneGeometry(Geometry(root,exported),assembly)


class SceneGeometry:
    def __init__(self,base,assembly):
        self.__dict__.update(base.__dict__)
        self.base=base
        directory=Path(assembly)
        xml=(directory/'assembly.urdf').read_text(encoding='utf-8')
        self.assembly_meta=json.loads((directory/'assembly_provenance.json').read_text(encoding='utf-8'))
        if hashlib.sha256(xml.encode()).hexdigest()!=self.assembly_meta['assembly_sha256']:raise ValueError('Assembly changed')
        r=ET.fromstring(xml)
        mount=next(j for j in r.findall('joint') if j.find('child').get('link')=='openarm_left_base_link')
        origin=mount.find('origin')
        if mount.find('parent').get('link')!='openarm_body_link0':raise ValueError('Unexpected assembly mount')
        self.body_from_left=np.eye(4)
        self.body_from_left[:3,3]=[float(v) for v in origin.get('xyz').split()]
        self.body_from_left[:3,:3]=Rotation.from_euler('xyz',[float(v) for v in origin.get('rpy').split()]).as_matrix()
        self.left_from_body=np.linalg.inv(self.body_from_left)
        if not np.allclose(self.body_from_left[:3,:3],np.eye(3)):raise ValueError('Parallel standard mounts required')
        # User confirmed the powered right arm remains in machine Y<=0.
        # Reserve that entire halfspace, rather than inventing a right-arm pose.
        self.right_boundary_left_y=float(self.left_from_body[1,3])
        self.right_margin_m=.020
        # Official mount height is 698mm; prior operator shoulder/table measure
        # is approximately 674mm. Cover that 24mm registration discrepancy.
        self.registration_z_padding_m=.024
        self.right_condition='operator maintains all right-arm parts in machine-right halfspace; right CAN is untouched'
        doc=ET.fromstring(self.mjcf);asset=doc.find('asset');world=doc.find('worldbody')
        body=r.find("link[@name='openarm_body_link0']")
        if body is None:raise ValueError('No official pedestal link')
        self.pedestal_names=[]
        for i,c in enumerate(body.findall('collision')):
            mesh=c.find('geometry/mesh');path=mesh.get('filename')
            if hashlib.sha256(Path(path).read_bytes()).hexdigest()!=self.assembly_meta['asset_sha256'][path]:raise ValueError('Pedestal mesh changed')
            co=c.find('origin');t=np.eye(4)
            if co is not None:
                t[:3,3]=[float(v) for v in co.get('xyz','0 0 0').split()]
                t[:3,:3]=Rotation.from_euler('xyz',[float(v) for v in co.get('rpy','0 0 0').split()]).as_matrix()
            t=self.left_from_body@t;q=Rotation.from_matrix(t[:3,:3]).as_quat()
            pieces=pedestal_slabs(path,np.array([float(v) for v in mesh.get('scale','1 1 1').split()]))
            for j,piece in enumerate(pieces):
                name=f'standard_pedestal_{i}_slab_{j}'
                pad=np.array([0.,0.,self.registration_z_padding_m])
                expanded=np.vstack([piece['vertices']-pad,piece['vertices']+pad])
                expanded=expanded[ConvexHull(expanded).vertices]
                ET.SubElement(asset,'mesh',name=name+'_mesh',vertex=' '.join(map(str,expanded.ravel())))
                ET.SubElement(world,'geom',name=name,type='mesh',mesh=name+'_mesh',
                              pos=' '.join(map(str,t[:3,3])),quat=' '.join(map(str,q[[3,0,1,2]])))
                self.pedestal_names.append(name)
        self.mjcf=ET.tostring(doc,encoding='unicode')
        self.m=mujoco.MjModel.from_xml_string(self.mjcf);self.d=mujoco.MjData(self.m)
        self.geoms=[(mujoco.mj_name2id(self.m,mujoco.mjtObj.mjOBJ_GEOM,
                    mujoco.mj_id2name(base.m,mujoco.mjtObj.mjOBJ_GEOM,g)),ln) for g,ln in base.geoms]
        self.qadr=[self.m.jnt_qposadr[mujoco.mj_name2id(self.m,mujoco.mjtObj.mjOBJ_JOINT,n)]
                   for n in self.joint_names[:7]+['openarm_left_finger_joint1','openarm_left_finger_joint2']]
        self.site=mujoco.mj_name2id(self.m,mujoco.mjtObj.mjOBJ_SITE,'reviewed_tcp')
        self.pairs=[(a,b,an,bn) for i,(a,an) in enumerate(self.geoms) for b,bn in self.geoms[i+1:]
                    if frozenset((an,bn)) not in self.excluded]
        self.pedestals=[mujoco.mj_name2id(self.m,mujoco.mjtObj.mjOBJ_GEOM,n) for n in self.pedestal_names]

    def __getattr__(self,name):
        return getattr(self.base,name)

    def set_q(self,q,gripper):
        self.base.__class__.set_q(self,q,gripper)

    def independent_fk_error(self,q,gripper):
        return self.base.__class__.independent_fk_error(self,q,gripper)

    def _vertices(self,g):
        mesh=self.m.geom_dataid[g];start=self.m.mesh_vertadr[mesh];count=self.m.mesh_vertnum[mesh]
        return self.m.mesh_vert[start:start+count]@self.d.geom_xmat[g].reshape(3,3).T+self.d.geom_xpos[g]

    def collision(self,q,gripper,limits):
        report=self.base.__class__.collision(self,q,gripper,limits)
        minimum=.2;nearest=None;violations=[];right_gap=float('inf')
        for g,link in self.geoms:
            # Fixed mount/base is physically connected to the pedestal. It does
            # not move; every moving arm link and both fingers are checked.
            if link=='openarm_left_base_link':continue
            for body_geom in self.pedestals:
                gap=float(mujoco.mj_geomDistance(self.m,self.d,g,body_geom,.2,None))
                if gap<minimum:minimum,nearest=gap,link
                if gap<limits.self_clearance_m:violations.append(dict(link=link,distance_m=gap))
            right_gap=min(right_gap,float(np.min(self._vertices(g)[:,1]))-self.right_boundary_left_y)
        report.update(pedestal_minimum_distance_m=minimum,pedestal_nearest_link=nearest,
                      pedestal_violations=violations,right_reserved_halfspace_clearance_m=right_gap,
                      right_reserved_margin_m=self.right_margin_m,
                      right_arm_feedback_read=False,right_arm_disabled_assumed=False)
        report['passed']=bool(report['passed'] and not violations and right_gap>=self.right_margin_m)
        report['table_required_clearance_m']=limits.table_clearance_m+self.registration_z_padding_m
        report['passed']=bool(report['passed'] and report['table_minimum_height_m']>=report['table_required_clearance_m'])
        return report

    def geometry_report(self,q,gripper,limits):
        self.set_q(q,gripper)
        vertices=np.vstack([self._vertices(g) for g in self.pedestals])
        task=vertices@self.task_from_base[:3,:3].T+self.task_from_base[:3,3]
        return dict(official_pedestal_source=self.assembly_meta['source_preset'],
                    pedestal_convex_parts=len(self.pedestals),pedestal_representation='conservative height-slab hull cover; 1000 boundary samples checked',
                    left_base_in_body_m=self.body_from_left[:3,3].tolist(),
                    pedestal_bounds_task_m=[task.min(axis=0).tolist(),task.max(axis=0).tolist()],
                    right_boundary_task_y_m=self.right_boundary_left_y+self.task_from_base[1,3],
                    right_arm_condition=self.right_condition,
                    registration_z_padding_m=self.registration_z_padding_m,
                    table_mount_uncertainty_m=None,collision=self.collision(q,gripper,limits),
                    unmodeled_nonstandard_objects=['loose cables and any object protruding into left workspace'])

    def maximum_point_lever_arm(self):
        """Triangle-inequality bound from any ancestor hinge to any mesh point.

        Uses compiled MuJoCo body/geom offsets and mesh vertices, including
        MuJoCo's mesh recentering. Every movable joint must be a hinge.
        """
        bound=0.
        for geom,_ in self.geoms:
            mesh=self.m.geom_dataid[geom]
            start,count=self.m.mesh_vertadr[mesh],self.m.mesh_vertnum[mesh]
            radius=float(np.linalg.norm(self.m.mesh_vert[start:start+count],axis=1).max())
            radius+=float(np.linalg.norm(self.m.geom_pos[geom]))
            body=int(self.m.geom_bodyid[geom])
            while body:
                radius+=float(np.linalg.norm(self.m.body_pos[body]))
                for joint in range(self.m.body_jntadr[body],self.m.body_jntadr[body]+self.m.body_jntnum[body]):
                    if self.m.jnt_type[joint]!=mujoco.mjtJoint.mjJNT_HINGE:
                        raise ValueError('Continuous bound only supports hinge joints')
                    # A nonzero downstream hinge pivot contributes (I-R)*p.
                    radius+=2*float(np.linalg.norm(self.m.jnt_pos[joint]))
                body=int(self.m.body_parentid[body])
            bound=max(bound,radius)
        return bound


def continuous_margin_certificate(positions,minimum,limits,lever_arm_m,right_margin_m=.020,z_padding_m=.024):
    """Bound between samples of monotone joint interpolation, not real tracking.

    A point moves at most R*sum(abs(delta joint)). The physical gripper motor
    drives two separate finger chains; each point sees at most one finger hinge.
    Distances to static obstacles change by at most this bound; self distances
    by twice it. Joint signs in the calibrated mapping are +/-1.
    """
    q=np.asarray(positions,float)
    if q.ndim!=2 or q.shape[1]!=8 or len(q)<2 or not np.isfinite(q).all():
        raise ValueError('Expected finite eight-axis path')
    if not np.isfinite(lever_arm_m) or lever_arm_m<=0:raise ValueError('Invalid geometric radius')
    motion=float(lever_arm_m*np.max(np.sum(np.abs(np.diff(q,axis=0)),axis=1)))
    bounds=dict(self_distance_m=minimum['self_distance_m']-2*motion,
                pedestal_distance_m=minimum['pedestal_distance_m']-motion,
                table_height_m=minimum['table_height_m']-motion,
                right_reserved_distance_m=minimum['right_reserved_distance_m']-motion)
    checks=dict(self_margin=bounds['self_distance_m']>=limits.self_clearance_m,
                pedestal_margin=bounds['pedestal_distance_m']>=limits.self_clearance_m,
                table_margin=bounds['table_height_m']>=limits.table_clearance_m+z_padding_m,
                right_reservation=bounds['right_reserved_distance_m']>=right_margin_m)
    return dict(passed=all(checks.values()),checks=checks,lever_arm_bound_m=lever_arm_m,
                largest_point_motion_bound_per_interval_m=motion,continuous_lower_bounds_m=bounds,
                scope='registered rigid model and componentwise monotone interpolation between saved samples',
                actual_tracking_certified=False,unmodeled_objects_certified=False)
