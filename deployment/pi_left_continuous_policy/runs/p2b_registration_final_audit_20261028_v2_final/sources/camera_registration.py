"""CPU-only rigid registration primitives; fitting is not calibration approval.

Rows use p_base = p_camera @ R.T + t, metres, proper rotations only.
Nearest-surface residuals are repeatability evidence, not independently known
point correspondences. Keep that distinction explicit in the release decision.
"""
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


def rigid_matrix(rotation, translation):
    r=np.asarray(rotation,float);t=np.asarray(translation,float)
    if r.shape!=(3,3) or t.shape!=(3,) or not np.isfinite(r).all() or not np.isfinite(t).all():
        raise ValueError('Invalid rigid transform shape/values')
    if not np.allclose(r.T@r,np.eye(3),atol=1e-9) or abs(np.linalg.det(r)-1)>1e-9:
        raise ValueError('Improper rigid rotation')
    out=np.eye(4);out[:3,:3]=r;out[:3,3]=t;return out


def apply_transform(points, transform):
    transform=rigid_matrix(np.asarray(transform)[:3,:3],np.asarray(transform)[:3,3])
    p=np.asarray(points,float)
    if p.ndim!=2 or p.shape[1]!=3 or not np.isfinite(p).all():raise ValueError('Invalid points')
    return p@transform[:3,:3].T+transform[:3,3]


def fit_correspondences(source,target):
    """Kabsch fit of explicit paired 3D points; reject collinear geometry."""
    a=np.asarray(source,float);b=np.asarray(target,float)
    if a.shape!=b.shape or a.ndim!=2 or a.shape[1]!=3 or len(a)<3 or not np.isfinite([a,b]).all():
        raise ValueError('Expected at least three paired finite 3D points')
    ac=a-a.mean(axis=0);bc=b-b.mean(axis=0)
    if min(np.linalg.svd(ac,compute_uv=False)[1],np.linalg.svd(bc,compute_uv=False)[1])<1e-6:
        raise ValueError('Collinear correspondences leave rotation ambiguous')
    u,_,vt=np.linalg.svd(ac.T@bc);fix=np.eye(3);fix[-1,-1]=np.sign(np.linalg.det(vt.T@u.T))
    r=vt.T@fix@u.T;t=b.mean(axis=0)-a.mean(axis=0)@r.T
    return rigid_matrix(r,t)


def plane_seed(normal_camera, yaw, table_offset_camera, table_z_base=-.674):
    n=np.asarray(normal_camera,float);n=n/np.linalg.norm(n)
    x=np.array([1.,0,0]);x-=n*(x@n);x/=np.linalg.norm(x)
    y=np.cross(n,x);r=Rotation.from_euler('z',yaw).as_matrix()@np.vstack([x,y,n])
    return rigid_matrix(r,[0,0,table_offset_camera+table_z_base])


def trimmed_icp(camera_points, model_points, initial, *, iterations=45, max_distance_m=.06, trim_fraction=.75):
    p=np.asarray(camera_points,float);tree=cKDTree(model_points);transform=np.asarray(initial,float).copy()
    for iteration in range(iterations):
        posed=apply_transform(p,transform);distance,ids=tree.query(posed,workers=1)
        cutoff=min(max_distance_m,float(np.quantile(distance,trim_fraction)))
        good=distance<=cutoff
        if np.sum(good)<20:break
        proposal=fit_correspondences(p[good],model_points[ids[good]])
        delta=np.linalg.norm(proposal[:3,3]-transform[:3,3])+np.linalg.norm(proposal[:3,:3]-transform[:3,:3])
        transform=proposal
        if delta<1e-7:break
    posed=apply_transform(p,transform);distance,ids=tree.query(posed,workers=1)
    return transform,dict(iterations=iteration+1,median_m=float(np.median(distance)),
        p90_m=float(np.percentile(distance,90)),fraction_within_1cm=float(np.mean(distance<=.01))),distance,ids


def surface_observability(points, normals, characteristic_length_m=.3):
    """Point-to-plane Jacobian; translations scaled to compare with rotations.

    A plane has rank 3 even with thousands of points. A spherical patch can
    also be rotationally ambiguous; do not use point-to-point Hessian rank.
    """
    p=np.asarray(points,float);n=np.asarray(normals,float)
    if p.shape!=n.shape or p.ndim!=2 or p.shape[1]!=3 or len(p)<6 or not np.isfinite([p,n]).all():
        raise ValueError('Invalid surface samples')
    lengths=np.linalg.norm(n,axis=1)
    if np.any(lengths<1e-10):raise ValueError('Invalid surface normals')
    n=n/lengths[:,None];center=p.mean(axis=0)
    j=np.c_[np.cross(p-center,n),n*characteristic_length_m]
    s=np.linalg.svd(j,compute_uv=False);relative=s/s[0] if s[0]>0 else s
    return dict(rank=int(np.sum(relative>1e-3)),singular_values=s.tolist(),relative_singular_values=relative.tolist())


def evaluate_release(*, observability_rank, independent_validation, synchronized_pose,
                     alternative_ambiguous, heldout_p95_m, uncertainty_bound_m):
    reasons=[]
    if observability_rank!=6:reasons.append('Six-DOF surface observability missing')
    if not independent_validation:reasons.append('No independently anchored validation correspondences')
    if not synchronized_pose:reasons.append('Encoder pose not synchronized with the depth acquisition')
    if alternative_ambiguous:reasons.append('Multiple distinct camera poses fit the observed surfaces')
    if not np.isfinite(heldout_p95_m) or heldout_p95_m>.01:reasons.append('Held-out residual exceeds 10 mm diagnostic bound')
    if uncertainty_bound_m is None or not np.isfinite(uncertainty_bound_m) or uncertainty_bound_m<0:
        reasons.append('Physical registration uncertainty is not bounded')
    return dict(validated=not reasons,reasons=reasons,motion_authorized=False)
