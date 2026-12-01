"""Spatial qualification of the same time-parameterized endpoint reference.

Long gripper travel need not repeat a collision/FK calculation at every 50 ms
sample. Mesh-derived per-joint lever bounds certify the gaps between selected
spatial samples. Full temporal samples remain in the plan and load check.
"""
from dataclasses import replace
import mujoco
import numpy as np
from offline_adapter import validate_path
from scene import continuous_margin_certificate


def mesh_lever_bounds(g):
    cached=getattr(g,'_endpoint_mesh_levers',None)
    if cached is not None:return cached.copy()
    names={f'openarm_left_joint{i}':i-1 for i in range(1,8)}
    names.update(openarm_left_finger_joint1=7,openarm_left_finger_joint2=7)
    radii=np.zeros(8)
    for geom,_ in g.geoms:
        mesh=int(g.m.geom_dataid[geom])
        if mesh<0:raise ValueError('Expected audited mesh collision geometry')
        start,count=int(g.m.mesh_vertadr[mesh]),int(g.m.mesh_vertnum[mesh])
        radius=float(np.linalg.norm(g.m.mesh_vert[start:start+count],axis=1).max())
        radius+=float(np.linalg.norm(g.m.geom_pos[geom]))
        body=int(g.m.geom_bodyid[geom]);finger_count=0
        while body:
            if g.m.body_jntnum[body]>1:raise ValueError('Multiple hinges on one body require a new lever proof')
            # Including this body offset overestimates the distance for a
            # hinge on this body, retaining the existing triangle bound.
            radius+=float(np.linalg.norm(g.m.body_pos[body]))
            for joint in range(g.m.body_jntadr[body],g.m.body_jntadr[body]+g.m.body_jntnum[body]):
                if g.m.jnt_type[joint]!=mujoco.mjtJoint.mjJNT_HINGE:raise ValueError('Only hinge chains are certified')
                name=mujoco.mj_id2name(g.m,mujoco.mjtObj.mjOBJ_JOINT,joint)
                if name not in names:raise ValueError('Unknown moving ancestor: '+str(name))
                radius+=2*float(np.linalg.norm(g.m.jnt_pos[joint]))
                axis=names[name];radii[axis]=max(radii[axis],radius)
                finger_count+=int(axis==7)
            body=int(g.m.body_parentid[body])
        # A mesh point belongs to at most one of the two mirrored finger
        # chains. Their common motor angle contributes once, not twice.
        if finger_count>1:raise ValueError('Unexpected serial finger chain')
    if not np.isfinite(radii).all() or np.any(radii<=0):raise ValueError('Incomplete lever bounds')
    g._endpoint_mesh_levers=radii.copy()
    return radii


def spatial_indices(positions,radii,joint_step,spacing=.00075):
    q=np.asarray(positions,float);radii=np.asarray(radii,float)
    if q.ndim!=2 or q.shape[1]!=8 or len(q)<2 or radii.shape!=(8,) or not np.isfinite(q).all():raise ValueError('Malformed spatial path')
    if np.any(radii<=0) or not np.isfinite(radii).all() or joint_step<=0 or spacing<=0:raise ValueError('Invalid spatial bounds')
    selected=[0]
    def exceeds(a,b):return np.sum(np.abs(q[b]-q[a])*radii)>spacing or np.max(np.abs(q[b]-q[a]))>joint_step
    for i in range(1,len(q)):
        if exceeds(selected[-1],i):
            if i-1==selected[-1]:raise ValueError('Temporal path too coarse for spatial certificate')
            selected.append(i-1)
            if exceeds(selected[-1],i):raise ValueError('Temporal path too coarse for spatial certificate')
    if selected[-1]!=len(q)-1:selected.append(len(q)-1)
    return np.asarray(selected,int)


def weighted_certificate(positions,minimum,limits,radii):
    radii=np.asarray(radii,float)
    # Each point displacement <= sum_j R_j |dq_j|. Self distance uses twice
    # that bound; static distances use it once, exactly as the old proof.
    certificate=continuous_margin_certificate(np.asarray(positions)*radii,minimum,limits,1.)
    certificate.update(per_joint_lever_bounds_m=radii.tolist(),
        scope='mesh-derived joint lever bounds and componentwise monotone interpolation',
        lever_arm_bound_m=None)
    return certificate


def full_temporal_load(dynamics,path,clock_slope=None):
    """Same MuJoCo computations, with arrays allocated outside the sample loop."""
    from load_limits import static_load_report
    positions=path['positions'];g=dynamics.g
    mapped=np.asarray([g.calibration.arm_q(q) for q in positions])
    if not np.allclose(mapped,positions[:,:7],rtol=0,atol=1e-12):raise ValueError('Changed joint mapping needs dynamics review')
    m,d=dynamics.m,dynamics.d;qa=np.asarray(dynamics.qa);va=np.asarray(dynamics.va)
    if clock_slope is not None and (m.opt.density or m.opt.viscosity or getattr(m,'nplugin',0)):
        raise ValueError('Shared-clock load proof requires the audited rigid-body/damper model')
    peak=np.zeros(7);static=np.zeros(7);governed_peak=np.zeros(7);dense=np.empty((m.nv,m.nv));acceleration=np.zeros(m.nv)
    for q,v,a in zip(positions,path['velocities'],path['accelerations']):
        d.qpos[:]=0.;d.qpos[qa[:7]]=q[:7];d.qpos[qa[7:]]=q[7]
        d.qvel[:]=0.;mujoco.mj_fwdPosition(m,d);mujoco.mj_fwdVelocity(m,d)
        zero_bias=d.qfrc_bias.copy();zero_passive=d.qfrc_passive.copy()
        np.maximum(static,np.abs(d.qfrc_bias[va[:7]]),out=static)
        # Position-dependent quantities already came from the zero-velocity
        # forward pass at exactly this q. Recompute the velocity stage only.
        d.qvel[va[:7]]=v[:7];d.qvel[va[7:]]=v[7];mujoco.mj_fwdVelocity(m,d)
        mujoco.mj_fullM(m,d,dense)
        acceleration[va[:7]]=a[:7];acceleration[va[7:]]=a[7]
        load=(dense@acceleration+d.qfrc_bias-d.qfrc_passive)[va[:7]]
        np.maximum(peak,np.abs(load),out=peak)
        if clock_slope is not None:
            # qdot=r*v, qddot=r^2*a+r_dot*v. Bound r,r^2 in[0,1]
            # independently and r_dot in[-slope,slope]. Quadratic bias and
            # linear passive damping are separated; this overbounds coupling.
            baseline=(zero_bias-zero_passive)[va[:7]]
            dynamic=(dense@acceleration+d.qfrc_bias-zero_bias)[va[:7]]
            passive=(zero_passive-d.qfrc_passive)[va[:7]]
            rate_term=np.abs((dense@d.qvel)[va[:7]])*clock_slope
            lower=baseline+np.minimum(dynamic,0)+np.minimum(passive,0)-rate_term
            upper=baseline+np.maximum(dynamic,0)+np.maximum(passive,0)+rate_term
            np.maximum(governed_peak,np.maximum(np.abs(lower),np.abs(upper)),out=governed_peak)
    cap=static_load_report(peak,budget=getattr(dynamics,'qualification_budget_nm',None))
    result=dict(passed=cap['passed'],peak_model_torque_nm=peak.tolist(),peak_static_model_nm=static.tolist(),
        ceiling_nm=cap['static_ceiling_nm'],physical_model_accuracy_validated=False)
    if clock_slope is not None:
        governed=static_load_report(governed_peak,budget=getattr(dynamics,'qualification_budget_nm',None))
        result.update(passed=bool(result['passed'] and governed['passed']),
            governed_peak_model_torque_nm=governed_peak.tolist(),
            governed_load_bound='independent interval bound for common rate, rate squared and rate derivative')
    return result


def qualify_endpoint_path(g,dynamics,path,anchor,limits,gripper_control=None,endpoint_tube=None):
    from deployment_geometry import Capture
    q=np.asarray(path['positions']);radii=mesh_lever_bounds(g)
    if len(path['segments'])!=1:raise ValueError('Fast endpoint certificate only supports one monotone segment')
    if (any(not np.isfinite(path[k]).all() for k in ('times_s','positions','velocities','accelerations'))
        or not np.all(np.diff(path['times_s'])>0)
        or np.any(q<np.minimum(q[0],q[-1])-1e-10) or np.any(q>np.maximum(q[0],q[-1])+1e-10)
        or np.any(np.diff(q,axis=0)*(q[-1]-q[0]) < -1e-12)):
        raise ValueError('Endpoint path must be finite, ordered and componentwise monotone')
    # The full 20 Hz reference retains the original angular-step check.
    # Spatial collision intervals use an explicit mesh displacement proof.
    full_joint_step=float(np.max(np.abs(np.diff(q,axis=0))))
    if full_joint_step>limits.collision_joint_step_rad+1e-10:raise ValueError('Original temporal joint-step limit violated')
    tube_proof=None
    if endpoint_tube is not None:
        from endpoint_tube import certificate
        from gripper_execution import endpoint_profile
        tube_proof=certificate(g,path,endpoint_tube,endpoint_profile(g.gripper),limits)
    spacing=.001 if hasattr(g,'task_scene_config') else .003
    indices=np.unique([0,len(q)//2,len(q)-1]) if tube_proof is not None else spatial_indices(q,radii,.02,spacing=spacing)
    spatial=dict(path)
    for name in ('times_s','positions','velocities','accelerations'):spatial[name]=path[name][indices]
    spatial_joint_step=float(np.max(np.abs(np.diff(q[indices],axis=0))))
    spatial_limits=replace(limits,collision_joint_step_rad=max(limits.collision_joint_step_rad,spatial_joint_step+1e-12))
    capture=Capture(g);base=validate_path(capture,spatial,anchor,spatial_limits)
    base['checks']['sampled_joint_step']=full_joint_step<=limits.collision_joint_step_rad+1e-10
    base['passed']=all(base['checks'].values())
    minima=dict(self_distance_m=min(r['self_minimum_distance_m'] for r in capture.reports),
        pedestal_distance_m=min(r['pedestal_minimum_distance_m'] for r in capture.reports),
        table_height_m=min(r['table_minimum_height_m'] for r in capture.reports),
        right_reserved_distance_m=min(r['right_reserved_halfspace_clearance_m'] for r in capture.reports))
    continuous=tube_proof if tube_proof is not None else weighted_certificate(q[indices],minima,limits,radii)
    # Retain the original full temporal load evaluation. Spatial selection
    # changes no reference, gain, speed, acceleration, or dynamics samples.
    proof=None
    if gripper_control is not None:
        from gripper_control import PROFILE,clock_certificate
        if gripper_control!=PROFILE:raise ValueError('Unknown integrated gripper controller')
        proof=clock_certificate(path)
    dynamic=full_temporal_load(dynamics,path,None if proof is None else proof['rate_slope_limit'])
    base['position_encoding_diagnostic']['scope']='spatial-sample diagnostic only; full 20 Hz encoding is checked separately'
    result=dict(passed=bool(base['passed'] and continuous['passed'] and dynamic['passed']),
        validation=base,continuous=continuous,dynamics=dynamic,
        temporal_samples_preserved=len(q),collision_samples=len(indices),collision_sample_indices=indices.tolist(),
        full_temporal_joint_step_rad=full_joint_step,original_temporal_joint_step_limit_rad=limits.collision_joint_step_rad,
        spatial_maximum_joint_gap_rad=spatial_joint_step,
        reference_modified=False,full_temporal_load_samples=len(q))
    if proof is not None:result['governed_reference']=proof
    if tube_proof is not None:result['endpoint_tube_sha256']=tube_proof['tube_sha256']
    return result
