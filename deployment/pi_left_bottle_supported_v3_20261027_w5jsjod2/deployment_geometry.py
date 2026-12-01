"""Shared CPU scene/dynamics validation for reviewed initialization and policy steps."""
from dataclasses import replace
import json,hashlib
from pathlib import Path
import mujoco
import numpy as np
from offline_adapter import Limits,quintic_path,validate_path
from scene import make_geometry,continuous_margin_certificate
from fast_scene import FastSceneGeometry
from fast_kinematics import KinematicModel
from load_limits import static_load_report
from deployment_contract import canonical_hash

class OfficialFingerBounds:
    """Raw URDF geometry bounds only; provides no measured aperture mapping."""
    def __init__(self,xml):
        import xml.etree.ElementTree as ET
        joints=ET.fromstring(xml);bounds=[]
        for name in ('openarm_left_finger_joint1','openarm_left_finger_joint2'):
            joint=joints.find("joint[@name='"+name+"']")
            if joint is None or joint.find('limit') is None:raise ValueError('Missing official finger limits')
            limit=joint.find('limit');bounds.append([float(limit.get('lower')),float(limit.get('upper'))])
        if not np.isfinite(bounds).all() or not np.allclose(bounds[0],bounds[1],rtol=0,atol=1e-12):raise ValueError('Inconsistent finger limits')
        self.closed,self.open=bounds[0]
        if not self.closed<self.open:raise ValueError('Invalid finger limits')
    def check_position(self,value):
        if not np.isfinite(value) or not self.closed<=value<=self.open:raise ValueError('Outside official finger geometry bounds')
        return float(value)

def geometry(root,plan_run,official_finger_geometry=False):
    g=FastSceneGeometry(make_geometry(root,Path(plan_run)/'geometry',Path(plan_run)/'assembly'))
    g.model=KinematicModel(g.model)
    if official_finger_geometry:g.gripper=OfficialFingerBounds(g.xml)
    task_scene=Path(plan_run)/'task_scene.json'
    if task_scene.exists():
        from task_scene import add_task_scene
        g=add_task_scene(g,json.loads(task_scene.read_text()))
    return g

class Dynamics:
    def __init__(self,root,g):
        self.m=mujoco.MjModel.from_xml_path(str(Path(root)/'pi_left_peer_recovery_20261020/src/openarm_left_peer_recovery/model/peer_inertial.xml'))
        self.d=mujoco.MjData(self.m);self.g=g
        self.qualification_budget_nm=None
        if hasattr(g,'task_scene_config'):
            from task_profile import BUDGET as TASK_BUDGET
            self.qualification_budget_nm=TASK_BUDGET[:7].copy()
        names=[f'openarm_left_joint{i}' for i in range(1,8)]+[f'openarm_left_finger_joint{i}' for i in (1,2)]
        ids=[mujoco.mj_name2id(self.m,mujoco.mjtObj.mjOBJ_JOINT,n) for n in names]
        if min(ids)<0:raise ValueError('Peer inertial joints missing')
        self.qa=[int(self.m.jnt_qposadr[i]) for i in ids];self.va=[int(self.m.jnt_dofadr[i]) for i in ids]
    def gravity(self,raw):
        raw=np.asarray(raw,float)
        if not np.allclose(self.g.calibration.arm_q(raw),raw[:7],rtol=0,atol=1e-12):raise ValueError('Changed joint mapping needs dynamics review')
        self.d.qpos[:]=0;self.d.qpos[self.qa]=np.r_[raw[:7],raw[7],raw[7]]
        self.d.qvel[:]=0;mujoco.mj_forward(self.m,self.d)
        return np.r_[self.d.qfrc_bias[self.va[:7]],0.]
    def path_report(self,path):
        peak=np.zeros(7);static=np.zeros(7)
        for q,v,a in zip(path['positions'],path['velocities'],path['accelerations']):
            static=np.maximum(static,np.abs(self.gravity(q)[:7]))
            self.d.qvel[self.va]=np.r_[v[:7],v[7],v[7]];mujoco.mj_forward(self.m,self.d)
            dense=np.zeros((self.m.nv,self.m.nv));mujoco.mj_fullM(self.m,self.d,dense)
            acceleration=np.zeros(self.m.nv);acceleration[self.va]=np.r_[a[:7],a[7],a[7]]
            load=(dense@acceleration+self.d.qfrc_bias-self.d.qfrc_passive)[self.va[:7]]
            peak=np.maximum(peak,np.abs(load))
        cap=static_load_report(peak)
        return dict(passed=cap['passed'],peak_model_torque_nm=peak.tolist(),peak_static_model_nm=static.tolist(),ceiling_nm=cap['static_ceiling_nm'],physical_model_accuracy_validated=False)

class Capture:
    def __init__(self,g):self.g=g;self.reports=[]
    def __getattr__(self,name):return getattr(self.g,name)
    def collision(self,q,gripper,limits):
        report=self.g.collision(q,gripper,limits);self.reports.append(report);return report

def qualify_path(g,dynamics,path,anchor,limits,*,gripper_execution=None,gripper_control=None,joint2_control=None,endpoint_tube=None):
    from joint2_control import load_qualification
    if gripper_execution is not None:
        from endpoint_path import qualify_endpoint_path
        return load_qualification(qualify_endpoint_path(g,dynamics,path,anchor,limits,gripper_control=gripper_control,endpoint_tube=endpoint_tube),joint2_control)
    if gripper_control is not None:raise ValueError('Integrated gripper control requires endpoint mode')
    capture=Capture(g);base=validate_path(capture,path,anchor,limits)
    minima=dict(self_distance_m=min(r['self_minimum_distance_m'] for r in capture.reports),
        pedestal_distance_m=min(r['pedestal_minimum_distance_m'] for r in capture.reports),
        table_height_m=min(r['table_minimum_height_m'] for r in capture.reports),
        right_reserved_distance_m=min(r['right_reserved_halfspace_clearance_m'] for r in capture.reports))
    continuous=continuous_margin_certificate(path['positions'],minima,limits,g.maximum_point_lever_arm())
    dynamic=dynamics.path_report(path)
    return load_qualification(dict(passed=bool(base['passed'] and continuous['passed'] and dynamic['passed']),validation=base,continuous=continuous,dynamics=dynamic),joint2_control)

def reviewed_path(knots,max_duration=650.,*,gripper_execution=None):
    from gripper_execution import execution_profile
    profile=execution_profile({'gripper_execution':gripper_execution})
    grip_speed=.002 if profile is None else profile['speed_rad_s']
    grip_acc=.05 if profile is None else profile['acceleration_rad_s2']
    arm_speed=np.deg2rad(.25)
    limits=replace(Limits(),arm_speed_rad_s=arm_speed,arm_acceleration_rad_s2=arm_speed,
        gripper_speed_rad_s=grip_speed,gripper_acceleration_rad_s2=grip_acc,arm_envelope_rad=np.pi,max_duration_s=max_duration)
    path=quintic_path(knots,np.r_[np.repeat(arm_speed,7),grip_speed],np.r_[np.repeat(arm_speed,7),grip_acc],limits)
    return path,limits

def trajectory_record(path,*,gripper_execution=None):
    if gripper_execution is not None:
        from gripper_execution import endpoint_trajectory_record
        return endpoint_trajectory_record(path)
    return {name:path[name].tolist() for name in ('times_s','positions','velocities','accelerations')}|{'segments':path['segments'],'duration_s':path['duration_s'],
        'analytic_peak_velocity_rad_s':path['analytic_peak_velocity_rad_s'].tolist(),'analytic_peak_acceleration_rad_s2':path['analytic_peak_acceleration_rad_s2'].tolist()}

def unpack_trajectory(value):
    out=dict(value)
    for name in ('times_s','positions','velocities','accelerations','analytic_peak_velocity_rad_s','analytic_peak_acceleration_rad_s2'):out[name]=np.asarray(out[name],float)
    return out

