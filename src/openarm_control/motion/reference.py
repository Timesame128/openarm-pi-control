"""P1显式离线候选：100ms向前覆盖，下一次发布从已发布曲线的当前值接续。"""
from dataclasses import replace
import copy
import numpy as np

from openarm_control.motion.cartesian_reference import ContinuousReference,ReferenceConfig,DEG,braking_velocity_bounds,continuous_range
from openarm_control.motion.control_clock import reserve_policy_headroom,schedule_reference,sample_reference
from openarm_control.policy.prediction_timing import approach_renewal
from openarm_control.policy.limits import POLICY_MAX_AGE_NS


def profile(speed_deg_s):
    speed=np.repeat(float(speed_deg_s)*DEG,7)
    accel=np.repeat((.25 if speed_deg_s==.25 else 2*speed_deg_s)*DEG,7)
    speed[1]=.25*DEG;accel[1]=.25*DEG
    envelope=np.repeat((.5 if speed_deg_s==.25 else 5.)*DEG,7);envelope[1]=.25*DEG
    return replace(ReferenceConfig(),speed_rad_s=tuple(speed),acceleration_rad_s2=tuple(accel),cumulative_rad=tuple(envelope))


class CausalReferenceCandidate:
    """连续参考生成器；使用配置来源时限和100ms前向覆盖。"""
    def __init__(self,model,registration,raw,session,joint2_origin,config):
        self.engine=ContinuousReference(model,registration,raw,session=session,config=config,
            joint2_reference_origin=joint2_origin)
        self.segment=None;self.fault=None;self.horizon_ns=100_000_000
    def publish(self,event,feedback,*,renewal_enabled=False,geometry_governor=None):
        if self.fault is not None:raise RuntimeError('P1 candidate fault latched: '+self.fault)
        try:
            now=event['tick_ns']
            if self.segment is not None:
                current=sample_reference(self.segment,now)
                # 从已发布参考的当前点接续；绝不把实测误差变为新参考起点。
                self.engine.reference=np.array(current['q']);self.engine.velocity=np.array(current['velocity'])
            effective,reason=reserve_policy_headroom(event,self.horizon_ns,POLICY_MAX_AGE_NS)
            renewal=None;scale=1.;cap=None
            if renewal_enabled:
                renewal=approach_renewal(effective,now,self.horizon_ns,self.engine.velocity,self.engine.acceleration)
                scale=renewal['speed_scale'];cap=renewal['terminal_velocity_cap']
                if not renewal.get('can_brake_in_source_window',True):
                    effective=dict(effective,kind='hold');reason='renewal_window_requires_local_braking'
                    cap=None;scale=0.;renewal['phase']='BRAKE_FOR_RENEWAL'
            # The preview has private mutable state; only the accepted solve
            # becomes the live reference. Consume this policy row just once.
            candidate=copy.copy(self.engine) if geometry_governor is not None and effective['kind']=='action_shadow' else self.engine
            proposed=candidate.step(effective,feedback,now,forward_horizon_s=.1,require_braking_viability=True,
                task_speed_scale=scale,terminal_velocity_cap=cap)
            if candidate is not self.engine:
                geometry=geometry_governor(proposed,feedback)
                geometry_cap=np.asarray(geometry['terminal_velocity_cap'])
                if geometry['speed_scale']<1.:
                    proposed=self.engine.step(effective,feedback,now,forward_horizon_s=.1,require_braking_viability=True,
                        task_speed_scale=scale*geometry['speed_scale'],terminal_velocity_cap=cap,
                        geometry_velocity_cap=geometry_cap)
                else:self.engine=candidate
                geometry=dict(geometry,terminal_velocity_cap=geometry_cap.tolist())
                geometry['safety_override_axes']=proposed['geometry_safety_override_axes']
                proposed['geometry_speed']=geometry
            if renewal is not None:
                renewal=dict(renewal)
                if renewal['terminal_velocity_cap'] is not None:renewal['terminal_velocity_cap']=renewal['terminal_velocity_cap'].tolist()
                proposed['renewal']=renewal
            self.segment=schedule_reference(proposed,now,reason)
            return self.segment
        except Exception as exc:self.fault=repr(exc);raise


class ShadowJawReference:
    """Collision-analysis reference only; never bypasses live generation admission.

    Source generation0 remains generation0. This mathematical empty-jaw model
    follows both recorded intent signs, with continuous velocity and bounded
    acceleration; it is not the qualified quintic endpoint execution controller.
    """
    def __init__(self,initial,closed,opened):
        if not closed<=initial<=opened:raise ValueError('Initial jaw outside measured interval')
        self.q=float(initial);self.v=0.;self.goal=self.q
        self.closed=closed;self.opened=opened;self.last=None;self.segment=None
        self.speed=.025;self.acceleration=.05;self.intent='hold';self.source=None
    def publish(self,event):
        now=event['tick_ns'];h=.1
        if self.segment is not None:
            dt=(now-self.segment['published_ns'])/1e9
            if not 0<dt<=h:raise ValueError('Jaw reference coverage exhausted')
            old=self.segment;self.q=old['q0']+old['v0']*dt+.5*old['acceleration']*dt*dt
            self.v=old['v0']+old['acceleration']*dt
        effective,_=reserve_policy_headroom(event,100_000_000,POLICY_MAX_AGE_NS)
        if effective['kind']=='action_shadow':
            value=effective['original_action'][6]
            self.intent='hold' if abs(value)<=1e-6 else 'close' if value>0 else 'open'
            self.goal=self.closed if self.intent=='close' else self.opened if self.intent=='open' else self.q
            self.source={k:event.get(k) for k in ('session','sequence','row','generation','observation_ns')}
        q=np.repeat(self.q,7);v=np.repeat(self.v,7);a=np.repeat(self.acceleration,7)
        lo,hi=braking_velocity_bounds(q,v,a,h,np.repeat(self.closed,7),np.repeat(self.opened,7))
        lower=max(-self.speed,self.v-self.acceleration*h,float(lo[0]))
        upper=min(self.speed,self.v+self.acceleration*h,float(hi[0]))
        if lower>upper+1e-12:raise ValueError('No viable jaw reference')
        desired=0. if self.intent=='hold' else float(np.sign(self.goal-self.q))*self.speed
        end_v=float(np.clip(desired,lower,upper));acc=(end_v-self.v)/h
        # An endpoint can return inside the interval after crossing a limit.
        # Check the interior turning point as well as endpoint brake viability.
        _,inside_low,inside_high,_=continuous_range(q,v,np.repeat(end_v,7),h)
        if inside_low[0]<self.closed-1e-12:
            end_v=max(end_v,self.v+h*self.v*self.v/(2*max(self.q-self.closed,1e-15)))
        if inside_high[0]>self.opened+1e-12:
            end_v=min(end_v,self.v-h*self.v*self.v/(2*max(self.opened-self.q,1e-15)))
        if not lower-1e-10<=end_v<=upper+1e-10:raise ValueError('Jaw interior-turning constraint infeasible')
        _,inside_low,inside_high,_=continuous_range(q,v,np.repeat(end_v,7),h)
        if inside_low[0]<self.closed-1e-10 or inside_high[0]>self.opened+1e-10:raise ValueError('Jaw interior limit exceeded')
        acc=(end_v-self.v)/h
        self.segment=dict(published_ns=now,end_ns=now+100_000_000,q0=self.q,v0=self.v,acceleration=acc,
            intent=self.intent,goal=self.goal,original_source=self.source,scope='kinematic_empty_jaw_only_not_live_executor')
        return dict(self.segment)
