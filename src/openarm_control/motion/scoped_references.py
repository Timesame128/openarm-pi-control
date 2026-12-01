"""Plan-scoped forward provider and analytic brake/quintic return. No I/O."""
from dataclasses import replace
import copy
import math
import numpy as np

from openarm_control.motion.reference import CausalReferenceCandidate,profile
from openarm_control.motion.control_clock import sample_reference


def polynomial_value(coeff,t,order=0):
    coeff=np.asarray(coeff,float)
    if order>=coeff.shape[1]:return np.zeros(coeff.shape[0])
    for _ in range(order):coeff=coeff[:,1:]*np.arange(1,coeff.shape[1])[None,:]
    value=np.zeros(coeff.shape[0])
    for column in coeff.T[::-1]:value=value*t+column
    return value


def shifted(coeff,age):
    coeff=np.asarray(coeff,float);out=np.zeros_like(coeff)
    for k in range(coeff.shape[1]):
        for j in range(k,coeff.shape[1]):out[:,k]+=coeff[:,j]*math.comb(j,k)*age**(j-k)
    return out


def quadratic(q,v,a):return np.c_[q,v,.5*np.asarray(a)]


class ScopedNativeProvider:
    def __init__(self,modules,model,registration,scope,session,*,event_factory=None,geometry_governor=None,episode_contract=None,source_identity=None):
        cfg=replace(profile(1.),speed_rad_s=tuple(scope.speed),acceleration_rad_s2=tuple(scope.acceleration),
            cumulative_rad=tuple(scope.value['reference_envelope_rad']))
        if scope.value['schema']=='pi05_robot_task_scope_v1':cfg=replace(cfg,reference_lead_rad=None)
        if scope.value.get('braking_position_bounds')=='registered_joint_and_component_limits':cfg=replace(cfg,braking_uses_fixed_joint_bounds=True)
        follow=scope.value.get('following_governor')
        if follow is not None:cfg=replace(cfg,following_axes=tuple(follow['axes']),
            following_pause_rad=(follow['pause_rad'],)*7,following_resume_rad=(follow['resume_rad'],)*7)
        if 'continuous_support' in scope.value:cfg=replace(cfg,following_hard_priority=True)
        self.planner=CausalReferenceCandidate(model,registration,scope.start,session,
            scope.j2_anchor,cfg)
        self.scope=scope;self.session=session;self.pending=None;self.closed=False;self.last=None
        self.event_factory=event_factory;self.arm_hold_requested=False;self.last_policy_event=None
        self.policy_after_ns=0;self.stage_return=None
        self.renewal_enabled=False
        self.geometry_governor=geometry_governor
        self.keyboard_profile_sha256=(episode_contract or {}).get('action_source',{}).get('profile_sha256')
        self.source_identity=source_identity
    def require_policy_after(self,now):
        self.policy_after_ns=now
    def initial_or_current_reference(self,now):
        if self.stage_return is None and self.planner.segment is None:
            return dict(q=self.planner.engine.reference.copy(),velocity=self.planner.engine.velocity.copy(),session=self.session)
        return self.peek(now)
    def finish_stage_return(self,now):
        if self.stage_return is None or not self.stage_return.complete:raise ValueError('Stage return has not finished')
        if self.last is None or self.last['sampled_ns']>now:raise ValueError('Missing preceding stage sample')
        sample=self.stage_return.sample(now,now)
        if np.max(np.abs(sample['velocity']))>1e-10:raise ValueError('Stage handoff must be stationary')
        self.planner.engine.reference=np.asarray(sample['q']).copy();self.planner.engine.velocity=np.zeros(7)
        self.planner.engine.last_tick=self.last['sampled_ns'];self.planner.segment=None;self.stage_return=None
    def return_to_contact(self,target,seed,state,now):
        target=np.asarray(target,float)
        if target.shape!=(7,) or not np.isfinite(target).all() or np.any(target<self.scope.lower) or np.any(target>self.scope.upper):
            raise ValueError('Contact return target outside registered task range')
        local=copy.copy(self.scope);local.start=np.r_[target,self.scope.start[7]]
        self.stage_return=ScopedReturn(local,seed,state,now)
    def offer(self,event):
        if self.closed or self.pending is not None or self.event_factory is not None:raise ValueError('Closed provider or unconsumed input')
        self.pending=dict(event)
    def sample(self,now,state):
        if self.closed:raise ValueError('Closed policy provider cannot restart')
        event=self.event_factory(now,state) if self.event_factory is not None else self.pending
        event=event or dict(kind='hold',tick_ns=now,session=self.session,hardware_control=False,execution_eligible=False)
        self.pending=None
        from openarm_control.sensing.active_keyboard_profile import validate_keyboard_event
        validate_keyboard_event(event,state,self.keyboard_profile_sha256,self.source_identity)
        if event['tick_ns']!=now or event.get('session')!=self.session:raise ValueError('Scoped source tick/session mismatch')
        if event['kind']=='action_shadow' and (state.get('generation',0)<1 or event.get('generation')!=state['generation']):
            raise ValueError('Readonly/stale policy generation cannot enter active owner')
        if event['kind']=='action_shadow':self.last_policy_event=dict(event)
        if self.stage_return is not None:
            sample=self.stage_return.sample(now,now);sample['buffer_event']=event
            sample['local_reason']='bottle_return_to_contact_pose';self.last=sample;return sample
        arm_event=event
        phase_pending=event['kind']=='action_shadow' and event.get('observation_ns',0)<self.policy_after_ns
        if self.arm_hold_requested or phase_pending:
            arm_event=dict(kind='hold',tick_ns=now,session=self.session,hardware_control=False,execution_eligible=False,
                reason='phase_observation_pending' if phase_pending else 'supported_grasp_arm_hold')
        segment=self.planner.publish(arm_event,state,renewal_enabled=self.renewal_enabled,
            geometry_governor=self.geometry_governor);sample=sample_reference(segment,now)
        ref=segment['reference'];sample.update(valid_until_ns=segment['end_ns'],scope_sha256=self.scope.sha256,
            acceleration=np.asarray(ref['reference_acceleration_raw']),buffer_event=event,reference_proposal=ref,
            polynomial_window=[dict(duration_s=.1,coefficients=quadratic(sample['q'],sample['velocity'],ref['reference_acceleration_raw']).tolist())])
        if self.arm_hold_requested:sample['arm_suppression_reason']='supported_grasp_arm_hold'
        self.last=sample;return sample
    def peek(self,now):
        if self.stage_return is not None:return self.stage_return.sample(now,now)
        if self.closed or self.planner.segment is None:raise ValueError('No current reference for controlled return')
        result=sample_reference(self.planner.segment,now);result['source_kind']='hold';return result
    def close(self):self.closed=True;self.pending=None


class ScopedReturn:
    """Return to the reviewed CURRENT start, never the old frozen home.

    Every future window is an exact polynomial. No measured-q rebase, and no
    delayed tick restarts the brake/path clock. The gripper is locally braked
    by its existing persistent driver, not commanded to a new endpoint here.
    """
    def __init__(self,scope,seed,state,now_mono):
        self.scope=scope;self.session=seed['session'];self.start_ns=now_mono
        self.q0=np.asarray(seed['q'],float);self.v0=np.asarray(seed['velocity'],float)
        if self.q0.shape!=(7,) or self.v0.shape!=(7,) or not np.isfinite(np.r_[self.q0,self.v0]).all():raise ValueError('Invalid return seed')
        if np.any(np.abs(self.v0)>scope.speed+1e-10):raise ValueError('Return seed exceeds plan speed')
        self.stop_times=np.abs(self.v0)/scope.acceleration;self.brake_s=float(self.stop_times.max())
        self.stopped=self.q0+.5*self.v0*self.stop_times;self.home=scope.start[:7].copy()
        if np.any(self.stopped<scope.lower-1e-10) or np.any(self.stopped>scope.upper+1e-10):raise ValueError('Return brake outside plan reference envelope')
        delta=self.home-self.stopped
        duration=max(.2,float(np.max(1.875*np.abs(delta)/scope.speed)),float(np.max(np.sqrt(5.773502692*np.abs(delta)/scope.acceleration))))
        self.duration_s=math.ceil(duration/.05)*.05
        self.coefficients=np.c_[self.stopped,np.zeros((7,2)),10*delta/self.duration_s**3,-15*delta/self.duration_s**4,6*delta/self.duration_s**5]
        self.complete=False;self.settle_deadline_reached=False;self.phase='BRAKING';self.maximum_velocity=0.
    def _piece(self,elapsed):
        if elapsed<self.brake_s-1e-10:
            used=np.minimum(elapsed,self.stop_times);q=self.q0+self.v0*used-.5*np.sign(self.v0)*self.scope.acceleration*used**2
            v=np.sign(self.v0)*np.maximum(0.,np.abs(self.v0)-self.scope.acceleration*elapsed)
            a=np.where(elapsed<self.stop_times-1e-10,-np.sign(self.v0)*self.scope.acceleration,0.)
            next_end=min(t for t in self.stop_times if t>elapsed+1e-10)
            return quadratic(q,v,a),next_end-elapsed,'BRAKING'
        age=elapsed-self.brake_s
        if age<self.duration_s-1e-10:return shifted(self.coefficients,age),self.duration_s-age,'RETURNING'
        return self.home[:,None],1e9,'RETURN_HOLD'
    def sample(self,now_mono,wall):
        elapsed=(now_mono-self.start_ns)/1e9
        if elapsed<0:raise ValueError('Return clock went backwards')
        coeff,_,self.phase=self._piece(elapsed)
        q=polynomial_value(coeff,0.);v=polynomial_value(coeff,0.,1) if coeff.shape[1]>1 else np.zeros(7)
        a=polynomial_value(coeff,0.,2) if coeff.shape[1]>2 else np.zeros(7)
        windows=[];offset=0.
        while offset<.1-1e-10:
            c,left,_=self._piece(elapsed+offset);duration=min(left,.1-offset)
            if duration<=1e-10:raise ValueError('Empty return polynomial piece')
            windows.append(dict(duration_s=duration,coefficients=c.tolist()));offset+=duration
        self.complete=elapsed>=self.brake_s+self.duration_s+5.
        self.settle_deadline_reached=elapsed>=self.brake_s+self.duration_s+self.scope.value.get('return_settle_deadline_s',5.)
        self.maximum_velocity=max(self.maximum_velocity,float(np.max(np.abs(v))))
        return dict(q=q,velocity=v,acceleration=a,source_kind='hold',session=self.session,sequence=None,row=None,
            observation_ns=None,published_ns=wall,sampled_ns=wall,valid_until_ns=wall+100_000_000,
            scope_sha256=self.scope.sha256,polynomial_window=windows,local_reason='scoped_current_start_return')


def accepted_brake_seed(sample,wall):
    """Advance only the last ACCEPTED100ms polynomial, never a rejected goal."""
    elapsed=(wall-sample['sampled_ns'])/1e9
    if not 0<=elapsed<=.1:raise ValueError('Accepted braking seed is outside its100ms window')
    windows=sample.get('polynomial_window')
    if windows is None:
        if np.max(np.abs(sample['velocity']))>1e-12:raise ValueError('Moving seed requires its accepted polynomial')
        return dict(q=np.asarray(sample['q']).copy(),velocity=np.zeros(7),session=sample['session'])
    for w in windows:
        if elapsed<=w['duration_s']+1e-10:
            return dict(q=polynomial_value(w['coefficients'],elapsed),
                velocity=polynomial_value(w['coefficients'],elapsed,1),session=sample['session'])
        elapsed-=w['duration_s']
    raise ValueError('Accepted braking polynomial is incomplete')


class ScopedBrakeHold(ScopedReturn):
    """Reuse the reviewed deceleration, then hold indefinitely without return."""
    def __init__(self,scope,seed,state,now_mono):
        super().__init__(scope,seed,state,now_mono)
        self.home=self.stopped.copy();self.duration_s=0.
    def _piece(self,elapsed):
        if elapsed<self.brake_s-1e-10:
            coeff,left,_=super()._piece(elapsed)
            return coeff,left,'GEOMETRY_BRAKING'
        return self.stopped[:,None],1e9,'GEOMETRY_HOLD'
    def sample(self,now_mono,wall):
        sample=super().sample(now_mono,wall)
        sample['local_reason']='geometry_fault_hold'
        return sample
