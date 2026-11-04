"""J2-only conditional trim with bounded release at quantized arrival.

The control deadband stays strictly inside the unchanged two-count acceptance.
This changes the reference adapter, never the independent progress monitor.
"""
import math
import numpy as np
from execution_core import PhysicalBridge,array8
from j2_contract import PARAMETERS as P,Q


class J2Bridge(PhysicalBridge):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        if np.any(self.g0) or np.any(self.ff0) or np.any(self.trim_axes[[0,2,3,4,5,6,7]]):
            raise ValueError('J2-only zero-feedforward adapter required')

    def update(self,desired,gravity,age,feedback_actual=None,moving_axes=None,actuator_limited=None):
        desired,gravity=map(array8,(desired,gravity));dt=age-self.last_age
        if not math.isfinite(age) or not 0<dt<=.1 or np.any(gravity):raise ValueError('Invalid J2 bridge clock/gravity')
        if feedback_actual is None:raise ValueError('J2 actual feedback required')
        actual=array8(feedback_actual)
        moving=np.abs(desired-self.last_desired)>1e-10 if moving_axes is None else np.asarray(moving_axes,bool)
        limited=np.zeros(8,bool) if actuator_limited is None else np.asarray(actuator_limited,bool)
        if moving.shape!=(8,) or limited.shape!=(8,):raise ValueError('Need eight motion/limiter flags')
        error=float(desired[1]-actual[1]);bias=float(self.trim[1]);release=P['capture_unwind_rad_s']*dt
        moving_reference=bool(moving[1] or abs(desired[1]-self.last_desired[1])>1e-10)
        if moving_reference:self.stable_since[1]=age
        if not np.isfinite(self.quiet_anchor[1]) or abs(actual[1]-self.quiet_anchor[1])>=2*Q-1e-12:
            self.quiet_anchor[1]=actual[1];self.quiet_since[1]=age
        if moving_reference or age-self.stable_since[1]<1:
            self.trim[1]+=float(np.clip(-bias,-release,release))
        elif abs(error)<=self.trim_deadband_rad[1]+1e-12:
            # The motor's PD term already reduces effort as actual q moves.
            # Freeze the static compensation; subtracting encoder movement
            # here double-counted that response and erased load-holding bias.
            pass
        elif error*bias<0:
            self.trim[1]+=float(np.clip(-bias,-release,release))
        else:
            if (self.trim_axes[1] and age-self.stable_since[1]>=1 and age-self.quiet_since[1]>=.75
                and age-self.last_trim_update[1]>=P['trim_period_s']-1e-9 and not limited[1]
                and self.trim_deadband_rad[1]<abs(error)<=self.trim_admission_rad):
                step=math.copysign(min(self.trim_step_rad[1],abs(error)-self.trim_deadband_rad[1]),error)
                self.trim[1]=float(np.clip(bias+step,-self.trim_cap[1],self.trim_cap[1]));self.last_trim_update[1]=age
        self.last_desired=desired.copy();self.last_age=age
        wire=self.wire+(desired-self.actual)+self.trim;wire[7]=desired[7]
        return wire,np.zeros(8)
