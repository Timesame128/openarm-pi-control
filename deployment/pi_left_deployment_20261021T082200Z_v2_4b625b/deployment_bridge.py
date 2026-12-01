"""Continuous gravity mapping across the larger reviewed initialization."""
import numpy as np
from execution_core import PhysicalBridge,array8,BUDGET,KP,DEG

def progress_axes(requested,moving,desired,actual):
    return np.asarray(requested,bool)&(bool(moving)|(np.abs(array8(desired)-array8(actual))>.002))

class DeploymentBridge(PhysicalBridge):
    def update(self,desired,gravity,age,feedback_actual=None,moving_axes=None,actuator_limited=None):
        # Reuse the commissioned trim and anti-windup logic, then replace only
        # the small-pilot gravity delta caps by the full model delta mapping.
        old_ff=self.applied_ff.copy();old_correction=self.correction.copy();old_age=self.last_age
        super().update(desired,gravity,age,feedback_actual,moving_axes,actuator_limited)
        dt=age-old_age;gravity=array8(gravity);desired=array8(desired)
        target_ff=np.clip(self.ff0+.65*(gravity-self.g0),-np.minimum(BUDGET,2.95),np.minimum(BUDGET,2.95));target_ff[7]=0.
        self.applied_ff=old_ff+np.clip(target_ff-old_ff,-.5*dt,.5*dt)
        cap=np.repeat(.10*DEG,8);cap[3]=.15*DEG;cap[7]=0.
        target_correction=np.clip((gravity-self.g0-(self.applied_ff-self.ff0))/KP,-cap,cap)
        self.correction=old_correction+np.clip(target_correction-old_correction,-.2*DEG*dt,.2*DEG*dt)
        wire=self.wire+(desired-self.actual)+self.correction+self.trim;wire[7]=desired[7]
        return wire,self.applied_ff.copy()

