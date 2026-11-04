"""CPU-only rigid refinement with explicit spatial training/validation split.

Optimizer inputs contain ABC and housing frame1 only. D, wrist, table and later
frames are deliberately absent. Correspondence updates and step acceptance use
training loss only. Numerical sensor weights are not physical error bounds.
"""
import numpy as np
from scipy.optimize import least_squares,minimize
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

PARAMETERS=dict(maximum_rotation_component_deg=2.,maximum_translation_component_m=.020,
    pixel_sigma=.75,surface_sigma_m=.004,metric_anchor_sigma_m=.005,prior_rotation_deg=1.,prior_translation_m=.010,
    prior_weight=.10,maximum_outer_iterations=12,maximum_inner_evaluations=60)


class ClosestSurface:
    def __init__(self,triangles):
        t=np.asarray(triangles,float)
        if t.ndim!=3 or t.shape[1:]!=(3,3) or not len(t) or not np.isfinite(t).all():raise ValueError('Invalid triangle mesh')
        self.tri=t;self.lo=t.min(1);self.hi=t.max(1);self.tree=cKDTree(t.reshape(-1,3))
    def query(self,points):
        p=np.asarray(points,float)
        if p.ndim!=2 or p.shape[1]!=3 or not np.isfinite(p).all():raise ValueError('Invalid query points')
        upper,_=self.tree.query(p);dist=[];closest=[];gradients=[];indices=[]
        for point,bound in zip(p,upper):
            gap=np.maximum(0,np.maximum(self.lo-point,point-self.hi))
            selected=np.flatnonzero(np.sum(gap*gap,axis=1)<=bound*bound+1e-12)
            tri=self.tri[selected];a=tri[:,0];v=tri[:,1]-a;w=tri[:,2]-a;d=point-a
            normal=np.cross(v,w);nn=np.sum(normal*normal,1)
            signed=np.divide(np.sum(d*normal,1),nn,out=np.zeros_like(nn),where=nn>1e-24)
            projection=point-signed[:,None]*normal
            vv=np.sum(v*v,1);ww=np.sum(w*w,1);vw=np.sum(v*w,1);dv=np.sum(d*v,1);dw=np.sum(d*w,1);den=vv*ww-vw*vw
            alpha=np.divide(ww*dv-vw*dw,den,out=np.zeros_like(den),where=den>1e-24)
            beta=np.divide(vv*dw-vw*dv,den,out=np.zeros_like(den),where=den>1e-24)
            inside=(den>1e-24)&(alpha>=0)&(beta>=0)&(alpha+beta<=1)
            best=np.where(inside,np.sum((projection-point)**2,1),np.inf);cp=projection.copy()
            for left,right in ((0,1),(1,2),(2,0)):
                edge=tri[:,right]-tri[:,left];rel=point-tri[:,left];length=np.sum(edge*edge,1)
                t=np.clip(np.divide(np.sum(rel*edge,1),length,out=np.zeros_like(length),where=length>1e-24),0,1)
                endpoint=tri[:,left]+t[:,None]*edge;error=np.sum((endpoint-point)**2,1);better=error<best
                best[better]=error[better];cp[better]=endpoint[better]
            i=int(np.argmin(best));distance=float(np.sqrt(best[i]));vector=point-cp[i]
            if distance>1e-12:gradient=vector/distance
            elif nn[i]>1e-24:gradient=normal[i]/np.sqrt(nn[i])
            else:gradient=np.array([1.,0,0])
            dist.append(distance);closest.append(cp[i]);gradients.append(gradient);indices.append(selected[i])
        return np.array(dist),np.array(closest).reshape(-1,3),np.array(gradients).reshape(-1,3),np.array(indices,int)


def transform_points(p,T):return np.asarray(p)@T[:3,:3].T+T[:3,3]


def pose_delta(initial,parameters,pivot):
    x=np.asarray(parameters,float);r=Rotation.from_rotvec(x[:3]).as_matrix();out=np.eye(4)
    out[:3,:3]=r@initial[:3,:3]
    out[:3,3]=pivot+r@(initial[:3,3]-pivot)+x[3:]
    return out


def pixel_residual(T,base,normalized,focal,color_from_depth):
    depth=(base-T[:3,3])@T[:3,:3];color=depth@color_from_depth[:3,:3].T+color_from_depth[:3,3]
    if np.any(color[:,2]<=.1):raise ValueError('Calibration feature behind camera')
    return (color[:,:2]/color[:,2,None]-normalized)*focal


def refine(training,triangles,callback=None,hard_image_limit_px=None,hard_metric_limit_m=.008):
    allowed={'housing_camera_m','initial_base_from_depth','base_abc_m','image_abc_normalized',
             'color_focal_px','color_from_depth','camera_abc_m'}
    if set(training)-allowed:raise ValueError('Unexpected or held-out field in optimization input')
    cfg=PARAMETERS;surface=ClosestSurface(triangles)
    p=np.asarray(training['housing_camera_m']);initial=np.asarray(training['initial_base_from_depth'])
    pivot=transform_points(p,initial).mean(0);x=np.zeros(6);limit=np.r_[np.repeat(np.deg2rad(cfg['maximum_rotation_component_deg']),3),np.repeat(cfg['maximum_translation_component_m'],3)]
    prior=np.r_[np.repeat(np.deg2rad(cfg['prior_rotation_deg']),3),np.repeat(cfg['prior_translation_m'],3)]
    factor=np.sqrt(6/len(p))/cfg['surface_sigma_m'];trace=[]
    def image(q):return pixel_residual(q,training['base_abc_m'],training['image_abc_normalized'],training['color_focal_px'],training['color_from_depth']).ravel()/cfg['pixel_sigma']
    def anchors(q):
        if 'camera_abc_m' not in training:return np.zeros(0)
        return ((transform_points(training['camera_abc_m'],q)-training['base_abc_m'])/cfg['metric_anchor_sigma_m']).ravel()
    def constraints(z):
        if hard_image_limit_px is None:return np.ones(1)
        q=pose_delta(initial,z,pivot);pixels=image(q).reshape(-1,2)*cfg['pixel_sigma']
        result=1-np.sum(pixels*pixels,axis=1)/hard_image_limit_px**2
        if 'camera_abc_m' in training:
            metric=anchors(q).reshape(-1,3)*cfg['metric_anchor_sigma_m']
            result=np.r_[result,1-np.sum(metric*metric,axis=1)/hard_metric_limit_m**2]
        return result
    def objective(z,distances):
        q=pose_delta(initial,z,pivot)
        residual=np.r_[distances*factor,image(q),anchors(q),cfg['prior_weight']*z/prior]
        return float(np.sum(2*(np.sqrt(1+residual*residual)-1)))
    feasibility=None
    if hard_image_limit_px is not None:
        def reference_cost(z):
            q=pose_delta(initial,z,pivot);r=np.r_[image(q),anchors(q),cfg['prior_weight']*z/prior]
            return float(np.sum(2*(np.sqrt(1+r*r)-1)))
        feasible=minimize(reference_cost,x,method='SLSQP',bounds=list(zip(-limit,limit)),
            constraints={'type':'ineq','fun':constraints},options={'maxiter':250,'ftol':1e-10})
        x=feasible.x;feasibility=dict(success=bool(feasible.success),message=str(feasible.message),minimum_constraint=float(constraints(x).min()))
        if constraints(x).min() < -1e-5:raise ValueError('ABC hard-anchor constraints are infeasible within the fixed search range')
    T=pose_delta(initial,x,pivot);distance,cp,normal,_=surface.query(transform_points(p,T));cost=objective(x,distance)
    for iteration in range(cfg['maximum_outer_iterations']):
        def residual(z):
            q=pose_delta(initial,z,pivot);posed=transform_points(p,q)
            return np.r_[np.sum((posed-cp)*normal,axis=1)*factor,image(q),anchors(q),cfg['prior_weight']*z/prior]
        if hard_image_limit_px is None:
            fit=least_squares(residual,x,bounds=(-limit,limit),loss='soft_l1',f_scale=1.,max_nfev=cfg['maximum_inner_evaluations'],
                ftol=1e-9,xtol=1e-9,gtol=1e-9,x_scale=prior)
        else:
            def scalar(z):
                r=residual(z);return float(np.sum(2*(np.sqrt(1+r*r)-1)))
            fit=minimize(scalar,x,method='SLSQP',bounds=list(zip(-limit,limit)),constraints={'type':'ineq','fun':constraints},
                options={'maxiter':150,'ftol':1e-10})
        accepted=False;previous=x.copy();before=cost
        # Geometry is re-queried before accepting; the frozen local tangent
        # residual alone may improve even while the actual mesh distance grows.
        for fraction in (1.,.5,.25,.125):
            candidate=previous+fraction*(fit.x-previous);q=pose_delta(initial,candidate,pivot)
            if constraints(candidate).min() < -1e-6:continue
            next_distance,next_cp,next_normal,_=surface.query(transform_points(p,q));next_cost=objective(candidate,next_distance)
            if next_cost<cost-1e-10:
                x=candidate;T=q;cost=next_cost;distance=next_distance;cp=next_cp;normal=next_normal;accepted=True;break
        row=dict(iteration=iteration,accepted=accepted,training_cost_before=before,training_cost_after=cost,
            delta_rotvec_rad=x[:3].tolist(),delta_translation_m=x[3:].tolist(),housing_p95_m=float(np.percentile(distance,95)),
            abc_pixel_errors=np.linalg.norm(image(T).reshape(-1,2)*cfg['pixel_sigma'],axis=1).tolist(),inner_evaluations=fit.nfev)
        trace.append(row)
        if callback:callback(row)
        if not accepted or np.max(abs((x-previous)/prior))<1e-5:break
    return dict(base_from_depth_camera=T.tolist(),initial_base_from_depth_camera=initial.tolist(),parameters=cfg,
        pivot_base_m=pivot.tolist(),delta_parameters=x.tolist(),training_cost=cost,trace=trace,
        hard_image_limit_px=hard_image_limit_px,hard_metric_limit_m=hard_metric_limit_m if hard_image_limit_px is not None else None,
        feasibility=feasibility,minimum_hard_constraint_margin=float(constraints(x).min()),
        optimization_uses_only=['housing_frame1','ABC_image_corners']+(['ABC_metric_corners'] if 'camera_abc_m' in training else []),heldout_data_used_in_objective=False,
        parameter_limit_reached=bool(np.any(abs(x)>=limit*.999)),solution_selected_by='training_objective_only')
