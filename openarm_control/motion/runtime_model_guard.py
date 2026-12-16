"""Future robot checks and separately recorded task-scene distance estimates."""
import time
import numpy as np

from openarm_control.motion.geometry import geom_radii,tube_clearance,robot_clearance_constraints,REQUIRED,load_at
from openarm_control.motion.scoped_references import polynomial_value
from openarm_control.servo.encode_only import GeometryStop


def geometry_velocity_limit(constraints,v0,requested,scope):
    """Use existing100ms motion/reaction/braking and error budgets, no new gap."""
    h=.1;v0=np.asarray(v0,float);requested=np.abs(np.asarray(requested,float))
    keys=[key for key,_,_ in constraints]
    gaps=np.asarray([gap for _,gap,_ in constraints])
    matrix=np.asarray([coeff for _,_,coeff in constraints])
    if not keys or matrix.shape!=(len(keys),8) or not np.isfinite(matrix).all() or not np.isfinite(gaps).all() or np.any(matrix<0):
        raise ValueError('Invalid robot clearance constraints')
    thresholds=np.array([REQUIRED[k]+scope.value['extra_model_clearance_m'] for k in keys])
    errors=np.repeat(np.deg2rad(.75),7);errors[1]=.005
    jaw=.03+.025*h+.025*h+.025**2/(2*.05)
    def margins(scale):
        peak=np.maximum(np.abs(v0),requested*scale)
        reaction=np.minimum(scope.speed,peak+scope.acceleration*h)
        joint=errors+peak*h+reaction*h+reaction**2/(2*scope.acceleration)
        return gaps-matrix@np.r_[joint,jaw]-thresholds
    full=margins(1.);minimum=margins(0.)
    if np.min(full)>=0:scale=1.
    elif np.min(minimum)<0:scale=0.
    else:
        low,high=0.,1.
        for _ in range(12):
            mid=(low+high)/2
            if np.min(margins(mid))>=0:low=mid
            else:high=mid
        scale=low
    # A cap must allow the current velocity to decelerate within the original
    # acceleration limit. The final future-model guard still decides dispatch.
    floor=np.maximum(0.,np.abs(v0)-scope.acceleration*h)
    cap=np.maximum(floor,requested*scale)
    governed=margins(scale);limiting=int(np.argmin(full))
    return dict(phase='NORMAL' if scale==1. else 'BRAKE' if scale==0. else 'SLOW',
        speed_scale=scale,terminal_velocity_cap=cap,
        limiting_key=keys[limiting],requested_margin_m=float(full[limiting]),
        governed_minimum_margin_m=float(np.min(governed)),braking_floor_margin_m=float(np.min(minimum)),
        required_clearance_m={k:REQUIRED[k]+scope.value['extra_model_clearance_m'] for k in set(keys)},
        forecast_window_s=h,reaction_window_s=h,thresholds_unchanged=True)


def range_times(coeff,duration,order=0):
    times={0.,float(duration)}
    coeff=np.asarray(coeff)
    if coeff.shape[1]<=3:
        if order==0 and coeff.shape[1]==3:
            for row in coeff:
                if abs(row[2])>1e-15:
                    t=-row[1]/(2*row[2])
                    if 0<t<duration:times.add(float(t))
        return sorted(times)
    power=order+1
    factors=np.array([np.prod(np.arange(k-power+1,k+1)) for k in range(power,coeff.shape[1])])
    for row in coeff:
        derivative=row[power:]*factors
        if len(derivative)>1 and np.any(derivative[1:]!=0.):
            for root in np.polynomial.polynomial.polyroots(derivative):
                if abs(root.imag)<1e-8 and 0<root.real<duration:times.add(float(root.real))
    return sorted(times)


class RuntimeModelGuard:
    def __init__(self,modules,g,dynamics,scope,residual):
        self.modules=modules;self.g=g;self.dynamics=dynamics;self.scope=scope;self.radii=geom_radii(g)
        self.residual=np.asarray(residual,float);self.cycles=0;self.maximum_cpu_ms=0.
        self.minimum={k:10. for k in REQUIRED};self.peak_load=np.zeros(7)
        self.scene_distance_role=scope.value.get('scene_distance_role','motion_gate')
        if self.scene_distance_role not in ('motion_gate','diagnostic_only'):
            raise ValueError('Unknown scene distance role')
        if self.scene_distance_role=='diagnostic_only' and scope.value['schema']!='pi05_robot_task_scope_v1':
            raise ValueError('Scene diagnostics require the bound task operating profile')
        # These are nominal external-scene estimates, not checkpoint inputs.
        # The task scope records them without stopping policy execution. Robot
        # self-distance and the right-arm reserved region remain enforced.
        self.diagnostic_keys=('pedestal_distance_m','table_height_m') if self.scene_distance_role=='diagnostic_only' else ()
        self.enforced_keys=tuple(k for k in REQUIRED if k not in self.diagnostic_keys)
        self.load_reserve_fraction=scope.value.get('model_load_reserve_fraction',.85)
        expected=1.0 if scope.value['schema']=='pi05_robot_task_scope_v1' else .85
        if self.load_reserve_fraction!=expected:raise ValueError('Unbound model load reserve fraction')
        self.residual_role=scope.value.get('historical_load_residual_role','enforced')
        expected_role='diagnostic_only' if scope.value['schema']=='pi05_robot_task_scope_v1' else 'enforced'
        if self.residual_role!=expected_role:raise ValueError('Unbound historical load residual role')
    def velocity_envelope(self,proposal,feedback,*,gripper_reference=None):
        began=time.perf_counter()
        if self.scope.value['schema']!='pi05_robot_task_scope_v1':raise ValueError('Geometry speed control requires task scope')
        q=np.asarray(proposal['reference_start_raw']);v=np.asarray(proposal['reference_velocity_start_raw'])
        jaw=feedback['qpos_rad'][7] if gripper_reference is None else gripper_reference
        self.g.set_q(q,jaw)
        constraints=[c for c in robot_clearance_constraints(self.g,self.radii) if c[0] in self.enforced_keys]
        report=geometry_velocity_limit(constraints,v,proposal['reference_velocity_raw'],self.scope)
        report['cpu_ms']=(time.perf_counter()-began)*1000
        return report
    def review(self,sample,row,desired,*,gripper_velocity=0.,braking_only=False):
        began=time.perf_counter();scope=self.scope
        if braking_only and (sample.get('source_kind')!='hold' or sample.get('local_reason')!='geometry_fault_hold'):
            raise ValueError('Geometry stop requires the latched local braking reference')
        if sample.get('scope_sha256')!=scope.sha256:raise ValueError('Reference not bound to runtime scope')
        q=np.asarray(sample['q']);v=np.asarray(sample['velocity'])
        windows=sample.get('polynomial_window',[dict(duration_s=.1,coefficients=q[:,None].tolist())])
        if abs(sum(w['duration_s'] for w in windows)-.1)>1e-9:raise ValueError('Incomplete future100ms review window')
        minimum={k:10. for k in REQUIRED};peak=np.zeros(7);offset=0.;previous=None;pieces=[]
        for w in windows:
            duration=float(w['duration_s']);coeff=np.asarray(w['coefficients'],float)
            if duration<=0 or coeff.ndim!=2 or coeff.shape[0]!=7 or not 1<=coeff.shape[1]<=6 or not np.isfinite(coeff).all():raise ValueError('Invalid future polynomial')
            if previous is None:
                if np.max(np.abs(polynomial_value(coeff,0)-q))>1e-10 or np.max(np.abs(polynomial_value(coeff,0,1)-v))>1e-10:raise ValueError('Sample differs from future polynomial')
            elif any(np.max(np.abs(polynomial_value(coeff,0,order)-previous[order]))>1e-9 for order in (0,1)):
                raise ValueError('Future polynomial is discontinuous')
            previous=[polynomial_value(coeff,duration,order) for order in (0,1)]
            extrema={order:range_times(coeff,duration,order) for order in (0,1,2)}
            values=np.array([polynomial_value(coeff,t) for t in extrema[0]])
            if np.any(values<scope.lower-1e-10) or np.any(values>scope.upper+1e-10):raise ValueError('Future reference outside scoped corridor')
            for order,limit in [(1,scope.speed),(2,scope.acceleration)]:
                peak_derivative=np.max(np.abs([polynomial_value(coeff,t,order) for t in extrema[order]]),axis=0)
                if np.any(peak_derivative>limit+1e-9):raise ValueError('Future reference speed/acceleration exceeds plan')
            if braking_only:
                for t in sorted(set(extrema[1]+extrema[2])):
                    speed=polynomial_value(coeff,t,1);acceleration=polynomial_value(coeff,t,2)
                    if np.any(speed*acceleration>1e-12) or np.any(speed*v < -1e-12):
                        raise ValueError('Geometry stop cannot accelerate or reverse the arm')
            pieces.append(dict(start=offset,end=offset+duration,coeff=coeff,
                position_times=extrema[0],velocity_times=extrema[1]))
            # Nominal inverse-dynamics samples include each piece boundary,
            # midpoint and acceleration extrema; they are not a physical bound.
            for t in sorted(set([0.,duration/2,duration]+extrema[2])):
                point=dict(q=np.r_[polynomial_value(coeff,t),desired[7]],v=np.r_[polynomial_value(coeff,t,1),gripper_velocity],a=np.r_[polynomial_value(coeff,t,2),0.])
                _,load=load_at(self.dynamics,point);peak=np.maximum(peak,np.abs(load))
            offset+=duration
        budget=np.asarray(scope.value['command_budget_nm'])[:7]
        reserve_limit=self.load_reserve_fraction*budget
        checked_load=peak+self.residual if self.residual_role=='enforced' else peak
        # Task actuation uses its bound installed-motor load profile. The old
        # module BUDGET constant describes the legacy J4 2Nm profile.
        model_budget=budget if scope.value['schema']=='pi05_robot_task_scope_v1' else self.modules['execution_core'].BUDGET[:7]
        if (np.any(peak>model_budget) or peak[1]>.85*budget[1] or np.any(checked_load>reserve_limit)):
            raise ValueError('Future model load/residual reserve exceeded')
        # Always FOUR geometric boxes for the whole window, including braking
        # with seven distinct joint stop times. All piece boundaries/extrema
        # enter each box; merging does not leave any interval unchecked.
        for start,end in zip(np.linspace(0,.1,5)[:-1],np.linspace(0,.1,5)[1:]):
            center=(start+end)/2;p=next(p for p in pieces if p['start']-1e-10<=center<=p['end']+1e-10)
            mid=polynomial_value(p['coeff'],center-p['start']);positions=[];speeds=[]
            for p in pieces:
                left=max(start,p['start']);right=min(end,p['end'])
                if left>right+1e-12:continue
                for key,order,dest in [('position_times',0,positions),('velocity_times',1,speeds)]:
                    times=[left-p['start'],right-p['start']]+[t for t in p[key] if left-p['start']<=t<=right-p['start']]
                    dest.extend(polynomial_value(p['coeff'],t,order) for t in times)
            deviation=np.max(np.abs(np.asarray(positions)-mid),axis=0);velocities=np.max(np.abs(speeds),axis=0)
            reaction_v=velocities if braking_only else np.minimum(scope.speed,velocities+scope.acceleration*.1)
            stopping=reaction_v*.1+reaction_v**2/(2*scope.acceleration)
            errors=np.repeat(np.deg2rad(.75),7);errors[1]=.005
            jaw_delta=.03+.025*end+.025*.1+.025**2/(2*.05)
            self.g.set_q(mid,desired[7]);bound=tube_clearance(self.g,self.radii,np.r_[deviation+errors+stopping,jaw_delta])
            if any(not np.isfinite(bound[k]) for k in REQUIRED):raise ValueError('Nonfinite model distance estimate')
            for k in minimum:minimum[k]=min(minimum[k],bound[k])
            if not braking_only and any(bound[k]<REQUIRED[k]+scope.value['extra_model_clearance_m'] for k in self.enforced_keys):
                raise GeometryStop('Future swept/braking model collision bound: '+repr(bound))
        self.cycles+=1;self.peak_load=np.maximum(self.peak_load,peak)
        for k in self.minimum:self.minimum[k]=min(self.minimum[k],minimum[k])
        elapsed=(time.perf_counter()-began)*1000;self.maximum_cpu_ms=max(self.maximum_cpu_ms,elapsed)
        return dict(passed=True,scope_sha256=scope.sha256,full_future_window_s=.1,
            geometry_box_certificates=4,polynomial_pieces=len(pieces),
            braking_only=braking_only,
            stopping_clearance_violations_m={k:dict(lower_bound_m=minimum[k],
                threshold_m=REQUIRED[k]+scope.value['extra_model_clearance_m'])
                for k in self.enforced_keys if minimum[k]<REQUIRED[k]+scope.value['extra_model_clearance_m']},
            scene_distance_role=self.scene_distance_role,
            enforced_clearance_keys=list(self.enforced_keys),diagnostic_clearance_keys=list(self.diagnostic_keys),
            diagnostic_threshold_violations_m={k:dict(lower_bound_m=minimum[k],
                threshold_m=REQUIRED[k]+scope.value['extra_model_clearance_m'],
                shortfall_m=REQUIRED[k]+scope.value['extra_model_clearance_m']-minimum[k])
                for k in self.diagnostic_keys if minimum[k]<REQUIRED[k]+scope.value['extra_model_clearance_m']},
            extra_model_clearance_m=scope.value['extra_model_clearance_m'],
            lower_bounds_m=minimum,peak_nominal_inverse_dynamics_nm=peak.tolist(),cpu_ms=elapsed,
            model_load_reserve_fraction=self.load_reserve_fraction,
            historical_residual_nm=self.residual.tolist(),model_plus_residual_nm=(peak+self.residual).tolist(),
            historical_load_residual_role=self.residual_role,checked_model_load_nm=checked_load.tolist(),
            model_reserve_limit_nm=reserve_limit.tolist(),
            physical_tracking_or_stop_qualified=False,historical_residual_is_not_a_validated_physical_bound=True)
