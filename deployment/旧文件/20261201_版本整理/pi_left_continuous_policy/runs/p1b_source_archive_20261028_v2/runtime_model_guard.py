"""P1b pre-encoding model certificate for the complete NEXT100ms window."""
import time
import numpy as np

from p1_review import geom_radii,tube_clearance,REQUIRED,load_at
from scoped_references import polynomial_value


def range_times(coeff,duration,order=0):
    times={0.,float(duration)}
    for row in np.asarray(coeff):
        derivative=np.polynomial.polynomial.polyder(row,m=order+1)
        if len(derivative)>1:
            for root in np.polynomial.polynomial.polyroots(derivative):
                if abs(root.imag)<1e-8 and 0<root.real<duration:times.add(float(root.real))
    return sorted(times)


class RuntimeModelGuard:
    def __init__(self,modules,g,dynamics,scope,residual):
        self.modules=modules;self.g=g;self.dynamics=dynamics;self.scope=scope;self.radii=geom_radii(g)
        self.residual=np.asarray(residual,float);self.cycles=0;self.maximum_cpu_ms=0.
        self.minimum={k:10. for k in REQUIRED};self.peak_load=np.zeros(7)
    def review(self,sample,row,desired,*,gripper_velocity=0.):
        began=time.perf_counter();scope=self.scope
        if sample.get('scope_sha256')!=scope.sha256:raise ValueError('Reference not bound to runtime scope')
        q=np.asarray(sample['q']);v=np.asarray(sample['velocity'])
        windows=sample.get('polynomial_window',[dict(duration_s=.1,coefficients=q[:,None].tolist())])
        if abs(sum(w['duration_s'] for w in windows)-.1)>1e-9:raise ValueError('Incomplete future100ms review window')
        minimum={k:10. for k in REQUIRED};peak=np.zeros(7);offset=0.;previous=None
        for w in windows:
            duration=float(w['duration_s']);coeff=np.asarray(w['coefficients'],float)
            if duration<=0 or coeff.ndim!=2 or coeff.shape[0]!=7 or not 1<=coeff.shape[1]<=6 or not np.isfinite(coeff).all():raise ValueError('Invalid future polynomial')
            if previous is None:
                if np.max(np.abs(polynomial_value(coeff,0)-q))>1e-10 or np.max(np.abs(polynomial_value(coeff,0,1)-v))>1e-10:raise ValueError('Sample differs from future polynomial')
            elif any(np.max(np.abs(polynomial_value(coeff,0,order)-previous[order]))>1e-9 for order in (0,1)):
                raise ValueError('Future polynomial is discontinuous')
            previous=[polynomial_value(coeff,duration,order) for order in (0,1)]
            values=np.array([polynomial_value(coeff,t) for t in range_times(coeff,duration)])
            if np.any(values<scope.lower-1e-10) or np.any(values>scope.upper+1e-10):raise ValueError('Future reference outside scoped corridor')
            for order,limit in [(1,scope.speed),(2,scope.acceleration)]:
                peak_derivative=np.max(np.abs([polynomial_value(coeff,t,order) for t in range_times(coeff,duration,order)]),axis=0)
                if np.any(peak_derivative>limit+1e-9):raise ValueError('Future reference speed/acceleration exceeds plan')
            # Four local box certificates limit geometric over-conservatism.
            # Polynomial turning points give exact per-joint position ranges;
            # the mesh lever bound covers EVERY pose between the samples.
            for start,end in zip(np.linspace(0,duration,5)[:-1],np.linspace(0,duration,5)[1:]):
                center=(start+end)/2;mid=polynomial_value(coeff,center)
                times=[t for t in range_times(coeff,duration) if start<=t<=end]+[start,end]
                deviation=np.max(np.abs([polynomial_value(coeff,t)-mid for t in times]),axis=0)
                velocities=np.max(np.abs([polynomial_value(coeff,t,1) for t in range_times(coeff,duration,1)]),axis=0)
                reaction_v=np.minimum(scope.speed,velocities+scope.acceleration*.1)
                stopping=reaction_v*.1+reaction_v**2/(2*scope.acceleration)
                errors=np.repeat(np.deg2rad(.75),7);errors[1]=.005
                jaw_delta=.03+.025*(offset+end)+.025*.1+.025**2/(2*.05)
                point=dict(q=np.r_[mid,desired[7]],v=np.r_[polynomial_value(coeff,center,1),gripper_velocity],a=np.r_[polynomial_value(coeff,center,2),0.])
                self.g.set_q(mid,desired[7]);bound=tube_clearance(self.g,self.radii,np.r_[deviation+errors+stopping,jaw_delta])
                for k in minimum:minimum[k]=min(minimum[k],bound[k])
                if any(bound[k]<REQUIRED[k] for k in REQUIRED):raise ValueError('Future swept/braking model collision bound: '+repr(bound))
                _,load=load_at(self.dynamics,point);peak=np.maximum(peak,np.abs(load))
                budget=np.asarray(self.modules['plan']['command_budget_nm'])[:7]
                if (np.any(np.abs(load)>self.modules['execution_core'].BUDGET[:7]) or
                    abs(load[1])>.85*budget[1] or np.any(np.abs(load)+self.residual>.85*budget)):
                    raise ValueError('Future model load/residual reserve exceeded')
            offset+=duration
        self.cycles+=1;self.peak_load=np.maximum(self.peak_load,peak)
        for k in self.minimum:self.minimum[k]=min(self.minimum[k],minimum[k])
        elapsed=(time.perf_counter()-began)*1000;self.maximum_cpu_ms=max(self.maximum_cpu_ms,elapsed)
        return dict(passed=True,scope_sha256=scope.sha256,full_future_window_s=.1,
            lower_bounds_m=minimum,peak_nominal_inverse_dynamics_nm=peak.tolist(),cpu_ms=elapsed,
            physical_tracking_or_stop_qualified=False,historical_residual_is_not_a_validated_physical_bound=True)
