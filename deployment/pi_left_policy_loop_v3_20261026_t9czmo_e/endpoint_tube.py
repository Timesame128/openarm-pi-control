"""Conservative geometric reuse around a fully swept gripper anchor.

Every point moves at most sum(R_j*abs(dq_j)); self distance changes by twice
that amount. This certificate changes no trajectory or dynamic-load samples.
"""
import hashlib,math
import numpy as np
from deployment_contract import canonical_hash

MODE='measured_gripper_sweep_arm_tube_v1'
FIELDS=('self_distance_m','pedestal_distance_m','table_height_m','right_reserved_distance_m')


def required_clearances(g,limits):
    return dict(self_distance_m=limits.self_clearance_m,pedestal_distance_m=limits.self_clearance_m,
        table_height_m=limits.table_clearance_m+g.registration_z_padding_m,right_reserved_distance_m=g.right_margin_m)


def reduced_bounds(baseline,point_motion):
    if not math.isfinite(point_motion) or point_motion<0:raise ValueError('Invalid mesh motion bound')
    return {name:float(baseline[name]-(2 if name=='self_distance_m' else 1)*point_motion) for name in FIELDS}


def build(g,anchor,profile,limits):
    from endpoint_path import mesh_lever_bounds
    anchor=np.asarray(anchor,float);radii=mesh_lever_bounds(g)
    count=max(2,int(math.ceil((profile['open_rad']-profile['closed_rad'])*radii[7]/.0005))+1)
    values=np.linspace(profile['closed_rad'],profile['open_rad'],count);minimum={name:float('inf') for name in FIELDS}
    for grip in values:
        report=g.collision(g.calibration.arm_q(anchor),float(grip),limits)
        if not report['passed']:raise ValueError('Endpoint anchor sweep collision')
        current=dict(self_distance_m=report['self_minimum_distance_m'],pedestal_distance_m=report['pedestal_minimum_distance_m'],
            table_height_m=report['table_minimum_height_m'],right_reserved_distance_m=report['right_reserved_halfspace_clearance_m'])
        for name in FIELDS:minimum[name]=min(minimum[name],current[name])
    interval=float(radii[7]*(values[1]-values[0]));baseline=reduced_bounds(minimum,interval);required=required_clearances(g,limits)
    if not all(baseline[k]>=required[k] for k in FIELDS):raise ValueError('Insufficient continuous anchor sweep margin')
    result=dict(mode=MODE,anchor_raw=anchor.tolist(),closed_rad=profile['closed_rad'],open_rad=profile['open_rad'],
        radii_m=radii.tolist(),baseline_lower_bounds_m=baseline,required_clearances_m=required,
        baseline_samples=count,baseline_point_motion_bound_m=interval,geometry_sha256=hashlib.sha256(g.mjcf.encode()).hexdigest())
    result['tube_sha256']=canonical_hash(result);return result


def validate(g,tube,profile,limits):
    from endpoint_path import mesh_lever_bounds
    value=dict(tube);claimed=value.pop('tube_sha256')
    if canonical_hash(value)!=claimed or tube['mode']!=MODE:raise ValueError('Changed endpoint tube')
    anchor=np.asarray(tube['anchor_raw'],float);radii=np.asarray(tube['radii_m'],float)
    if (anchor.shape!=(8,) or not np.isfinite(anchor).all() or radii.shape!=(8,) or not np.isfinite(radii).all()
        or not np.array_equal(radii,mesh_lever_bounds(g)) or tube['geometry_sha256']!=hashlib.sha256(g.mjcf.encode()).hexdigest()
        or tube['closed_rad']!=profile['closed_rad'] or tube['open_rad']!=profile['open_rad']
        or tube['required_clearances_m']!=required_clearances(g,limits)):
        raise ValueError('Endpoint tube belongs to another geometry/scope')
    return tube


def certificate(g,path,tube,profile,limits):
    validate(g,tube,profile,limits);q=np.asarray(path['positions']);anchor=np.asarray(tube['anchor_raw'])
    if np.any(q[:,7]<tube['closed_rad']-1e-10) or np.any(q[:,7]>tube['open_rad']+1e-10):return None
    delta=np.max(np.abs(q[:,:7]-anchor[:7]),axis=0)
    point=float(np.dot(np.asarray(tube['radii_m'])[:7],delta));lower=reduced_bounds(tube['baseline_lower_bounds_m'],point)
    checks={name:lower[name]>=tube['required_clearances_m'][name] for name in FIELDS}
    if not all(checks.values()):return None
    return dict(passed=True,checks=checks,continuous_lower_bounds_m=lower,arm_point_motion_bound_m=point,
        tube_sha256=tube['tube_sha256'],scope='full gripper sweep plus mesh-derived arm-displacement bound',
        actual_tracking_certified=False,unmodeled_objects_certified=False)


def next_record(g,context,proposal,profile,limits):
    anchor=proposal['step']['goal_raw'];tube=build(g,anchor,profile,limits)
    record=dict(scope='post_policy_endpoint_tube',session=context['session'],plan_sha256=context['plan_sha256'],
        source_code_sha256=context['source_code_sha256'],proposal_sha256=proposal['proposal_sha256'],anchor_raw=anchor,endpoint_tube=tube)
    record['record_sha256']=canonical_hash(record);return record


def verify_next(g,record,plan,session,proposal_sha256,goal,profile,limits):
    value=dict(record);digest=value.pop('record_sha256')
    if (canonical_hash(value)!=digest or record.get('scope')!='post_policy_endpoint_tube' or record.get('session')!=session
        or record.get('plan_sha256')!=plan['plan_sha256'] or record.get('source_code_sha256')!=plan['source_code_sha256']
        or record.get('proposal_sha256')!=proposal_sha256 or not np.array_equal(record['anchor_raw'],goal)
        or not np.array_equal(record['endpoint_tube']['anchor_raw'],goal)):
        raise ValueError('Endpoint tube from another action/session/anchor')
    return validate(g,record['endpoint_tube'],profile,limits)
