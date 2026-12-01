"""CPU kinematics and analytic IK residual Jacobian; no hardware interfaces."""
import math
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from offline_adapter import finite,pose_error


def skew(v):
    x,y,z=v
    return np.array([[0.,-z,y],[z,0.,-x],[-y,x,0.]])


class KinematicModel:
    def __init__(self,original):
        self.original=original
        self.prepared=[]
        for fixed,axis in original.specs:
            if axis is None:self.prepared.append((fixed,None,None))
            else:
                # Match Rotation.from_rotvec(axis*q), including its axis norm.
                norm=float(np.linalg.norm(axis));unit=axis/norm
                if not math.isfinite(norm) or abs(norm-1)>1e-8:raise ValueError('Unexpected joint axis')
                self.prepared.append((fixed,unit,norm))

    def __getattr__(self,name):return getattr(self.original,name)

    def _evaluate(self,q,with_jacobian):
        q=self.original.check_q(q);pose=np.eye(4);origins=[];axes=[];index=0
        for fixed,axis,norm in self.prepared:
            pose=pose@fixed
            if axis is None:continue
            if with_jacobian:
                origins.append(pose[:3,3].copy());axes.append((pose[:3,:3]@axis)*norm)
            angle=float(q[index])*norm;cross=skew(axis)
            rotation=np.eye(3)+math.sin(angle)*cross+(1-math.cos(angle))*(cross@cross)
            # Right multiplication by a rotation leaves translation unchanged.
            pose[:3,:3]=pose[:3,:3]@rotation;index+=1
        if not with_jacobian:return pose
        axes=np.asarray(axes);origins=np.asarray(origins)
        jacobian=np.vstack((np.cross(axes,pose[:3,3]-origins).T,axes.T))
        return pose,jacobian

    def fk(self,q):return self._evaluate(q,False)
    def fk_jacobian(self,q):return self._evaluate(q,True)


def residual_and_jacobian(model,target,q,seed):
    actual,j=model.fk_jacobian(q)
    rotation=Rotation.from_matrix(target[:3,:3]@actual[:3,:3].T).as_rotvec()
    theta=float(np.linalg.norm(rotation));cross=skew(rotation)
    factor=(1/12+theta*theta/720) if theta<1e-5 else (1-.5*theta/math.tan(.5*theta))/(theta*theta)
    inverse_right=np.eye(3)+.5*cross+factor*(cross@cross)
    residual=np.r_[actual[:3,3]-target[:3,3],.15*rotation,1e-7*(q-seed)]
    derivative=np.vstack((j[:3],-.15*inverse_right@j[3:],1e-7*np.eye(7)))
    return residual,derivative


def solve_ik(g,target,seed,lower,upper,limits,*,max_evaluations=400,restarts=True):
    seed=np.clip(finite(seed,(7,)),lower+1e-10,upper-1e-10)
    cached=[None,None]
    def evaluate(q):
        if cached[0] is None or not np.array_equal(q,cached[0]):
            cached[:]=[q.copy(),residual_and_jacobian(g.model,target,q,seed)]
        return cached[1]
    candidates=[seed]
    if not isinstance(max_evaluations,int) or not 1<=max_evaluations<=400:raise ValueError('Bounded solver effort required')
    for j in ((3,1,5) if restarts else ()):
        for sign in (-1,1):
            trial=seed.copy();trial[j]+=sign*min(.1,.2*(upper[j]-lower[j]))
            candidates.append(np.clip(trial,lower+1e-10,upper-1e-10))
    best=None;evaluations=0
    for initial in candidates:
        result=least_squares(lambda q:evaluate(q)[0],initial,jac=lambda q:evaluate(q)[1],
            bounds=(lower,upper),max_nfev=max_evaluations,ftol=1e-11,xtol=1e-11,gtol=1e-12)
        pe,re=pose_error(g.model.fk(result.x),target);evaluations+=int(result.nfev)
        score=max(pe/limits.position_tolerance_m,re/limits.rotation_tolerance_rad)
        item=dict(q=result.x.tolist(),position_error_m=pe,rotation_error_rad=re,
            reached=pe<=limits.position_tolerance_m and re<=limits.rotation_tolerance_rad,
            normalized_worst_error=score,optimizer_success=bool(result.success))
        if best is None or score<best['normalized_worst_error']:best=item
        if item['reached']:break
    best['total_function_evaluations']=evaluations
    return best

