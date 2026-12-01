"""Continuous gravity mapping across the larger reviewed initialization."""
import collections
import numpy as np
from execution_core import PhysicalBridge,array8,BUDGET,KP,DEG

def progress_axes(requested,moving,desired,actual):
    moving=np.asarray(moving,bool)
    if moving.ndim!=0 and moving.shape!=(8,):raise ValueError('Need scalar or eight-axis motion flags')
    return np.asarray(requested,bool)&(moving|(np.abs(array8(desired)-array8(actual))>.002))

def reference_motion_axes(goal,desired,start=None):
    # The progress stop demands two encoder counts. A smaller remaining tail
    # uses the existing hold check; any error outside the original 0.002 rad
    # endpoint tolerance still activates the same high-effort progress stop.
    active=np.abs(array8(goal)-array8(desired))>2*25/65535
    if start is not None:active&=np.abs(array8(desired)-array8(start))>2*25/65535
    return active

class DeploymentBridge(PhysicalBridge):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        self.trim_admission_rad=.70*DEG
        self.trim_cap[3]=.60*DEG
        self.trim_step_rad[3]=.02*DEG
        self.trim_cap[5]=.70*DEG
        self.motion_samples=collections.deque()
        self.directional_trim=np.zeros((2,8))
        self.travel_direction=np.zeros(8)

    def begin_motion(self,delta):
        delta=array8(delta)
        # Large reviewed travel can reuse measured direction-specific support.
        # Tiny checkpoint moves retain the v7 fine-settling behavior.
        self.travel_direction=np.where(np.abs(delta)>.5*DEG,np.sign(delta),0.)
        self.travel_direction[7]=0.

    def end_motion(self):
        self.travel_direction[:]=0.

    def update(self,desired,gravity,age,feedback_actual=None,moving_axes=None,actuator_limited=None):
        # Reuse the commissioned trim and anti-windup logic, then replace only
        # the small-pilot gravity delta caps by the full model delta mapping.
        old_ff=self.applied_ff.copy();old_correction=self.correction.copy();old_age=self.last_age
        old_trim=self.trim.copy();old_desired=self.last_desired.copy()
        super().update(desired,gravity,age,feedback_actual,moving_axes,actuator_limited)
        if moving_axes is not None:
            # Retain an already learned bias while continuing in its direction.
            # Reverse motion still releases it at the original bounded rate.
            motion=np.asarray(desired,float)-old_desired
            # The base small-pilot bridge releases bias during the first
            # second after any motion. Preserve that bias across both
            # same-direction travel and the travel-to-hold transition.
            # Once holding is established, retain new quiet-time learning.
            preserve=(motion*old_trim>=0)&(age-self.stable_since<1.)
            self.trim[preserve]=old_trim[preserve]
            if feedback_actual is not None:
                actual=array8(feedback_actual)
                self.motion_samples.append((age,actual.copy()))
                while self.motion_samples and self.motion_samples[0][0]<age-1.:
                    self.motion_samples.popleft()
                if len(self.motion_samples)>=2:
                    span=age-self.motion_samples[0][0]
                    progress=actual-self.motion_samples[0][1]
                    learned_limited=np.zeros(8,bool) if actuator_limited is None else np.asarray(actuator_limited,bool)
                    for i in range(7):
                        direction=float(np.sign(progress[i]))
                        if (self.trim_axes[i] and not learned_limited[i] and span>=.75 and abs(progress[i])>=2*25/65535-1e-12
                            and direction*old_trim[i]>0):
                            side=1 if direction>0 else 0
                            if abs(old_trim[i])>abs(self.directional_trim[side,i]):
                                self.directional_trim[side,i]=old_trim[i]
                # Learn only during measured directed movement. A stationary
                # joint cannot wind this bias up; the original 2 s high-effort
                # stop remains authoritative and unchanged.
                if len(self.motion_samples)>=10:
                    span=age-self.motion_samples[0][0]
                    progress=actual-self.motion_samples[0][1]
                    limited=np.zeros(8,bool) if actuator_limited is None else np.asarray(actuator_limited,bool)
                    for i in range(7):
                        error=desired[i]-actual[i]
                        direction=float(np.sign(motion[i]))
                        if (self.trim_axes[i] and moving_axes[i] and not limited[i]
                            and span>=.75 and direction*progress[i]>=2*25/65535-1e-12
                            and direction*error>.06*DEG and abs(error)<=self.trim_admission_rad
                            and age-self.last_trim_update[i]>=.2):
                            step=direction*min(.02*DEG,abs(error)-.06*DEG)
                            self.trim[i]=float(np.clip(self.trim[i]+step,-self.trim_cap[i],self.trim_cap[i]))
                            self.last_trim_update[i]=age
        dt=age-old_age;gravity=array8(gravity);desired=array8(desired)
        if feedback_actual is not None and moving_axes is not None:
            # A reached reference may need the opposite correction after a
            # friction breakaway. Release stale opposing bias at the existing
            # motion-reversal rate, only outside the original hold tolerance.
            error=desired-array8(feedback_actual)
            release=self.trim_axes&~np.asarray(moving_axes,bool)&(error*old_trim<0)&(np.abs(error)>.002)
            self.trim[release]=old_trim[release]+np.clip(-old_trim[release],-.5*DEG*dt,.5*DEG*dt)
            self.last_trim_update[release]=age
            limited=np.zeros(8,bool) if actuator_limited is None else np.asarray(actuator_limited,bool)
            for i in range(7):
                direction=self.travel_direction[i]
                cached=self.directional_trim[1 if direction>0 else 0,i]
                if (direction and self.trim_axes[i] and not limited[i]
                    and direction*cached>0 and direction*error[i]>0 and direction*(cached-old_trim[i])>0):
                    target=float(np.clip(cached,-self.trim_cap[i],self.trim_cap[i]))
                    self.trim[i]=old_trim[i]+float(np.clip(target-old_trim[i],-.5*DEG*dt,.5*DEG*dt))
                    self.last_trim_update[i]=age
        target_ff=np.clip(self.ff0+.65*(gravity-self.g0),-np.minimum(BUDGET,2.95),np.minimum(BUDGET,2.95));target_ff[7]=0.
        self.applied_ff=old_ff+np.clip(target_ff-old_ff,-.5*dt,.5*dt)
        cap=np.repeat(.10*DEG,8);cap[3]=.15*DEG;cap[7]=0.
        target_correction=np.clip((gravity-self.g0-(self.applied_ff-self.ff0))/KP,-cap,cap)
        self.correction=old_correction+np.clip(target_correction-old_correction,-.2*DEG*dt,.2*DEG*dt)
        wire=self.wire+(desired-self.actual)+self.correction+self.trim;wire[7]=desired[7]
        return wire,self.applied_ff.copy()

