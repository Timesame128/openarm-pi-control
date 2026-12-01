"""Reviewed motor8 control inside the sole eight-axis CAN owner; no CAN I/O."""
import copy
import numpy as np
from compliant_gain import CompliantGain,PARAMETERS as GAIN,tail_settling
from progress_clock import ProgressClock,PARAMETERS as CLOCK
from qualified_hold import QualifiedHold,PARAMETERS as HOLD
from gripper_execution import execution_profile
from deployment_contract import canonical_hash

PROFILE=dict(mode='integrated_motor8_qualified_hold_v1',gain=GAIN,clock=CLOCK,hold=HOLD,
             hold_scope='measured_endpoints_only',
             accepted_component_plan_sha256='81eac6fd43aa42fe8b264b102123adf9d16f6f5433d76910243e892ed70bf12c')


def control_profile(container):
    value=container.get('gripper_control')
    if value is None:return None
    if value!=PROFILE or execution_profile(container) is None:raise ValueError('Unreviewed integrated gripper control')
    return value


def clock_certificate(path):
    v=np.asarray(path['analytic_peak_velocity_rad_s'],float);a=np.asarray(path['analytic_peak_acceleration_rad_s2'],float)
    if v.shape!=(8,) or a.shape!=(8,) or not np.isfinite(np.r_[v,a]).all():raise ValueError('Malformed common-clock envelope')
    clock=ProgressClock(0.,float(path['duration_s']),float(v[7]),float(a[7]))
    cap=np.r_[np.repeat(np.deg2rad(.25),7),.05]
    moving=v>1e-15
    bound=float(np.min(.9*(cap[moving]-a[moving])/v[moving])) if np.any(moving) else 1.
    slope=min(clock.slope,bound)
    if slope<.05:raise ValueError('No shared acceleration headroom; planner must reject before execution')
    upper=a+v*slope
    if np.any(upper>cap+1e-12):raise ValueError('Common clock changes reviewed acceleration ceiling')
    return dict(passed=True,rate_slope_limit=float(slope),acceleration_upper_bound_rad_s2=upper.tolist(),
                acceleration_ceiling_rad_s2=cap.tolist(),duration_s=float(path['duration_s']),
                controller_sha256=canonical_hash(PROFILE),geometry_reference_unchanged=True)


def make_clock(now,path):
    proof=clock_certificate(path);clock=ProgressClock(now,float(path['duration_s']),float(path['analytic_peak_velocity_rad_s'][7]),float(path['analytic_peak_acceleration_rad_s2'][7]))
    clock.slope=proof['rate_slope_limit'];clock.acceleration_bound=proof['acceleration_upper_bound_rad_s2'][7]
    return clock


class IntegratedGripper:
    def __init__(self,plan):
        if control_profile(plan) is None:raise ValueError('Explicit control profile required')
        self.profile=execution_profile(plan);self.gain=CompliantGain();self.arrival=None
        self.clock=None;self.tail=False;self.ready=False;self.limited=False;self.last={}

    def begin(self,before,start,goal,path,now):
        self.arrival=None;self.clock=None;self.tail=False
        if abs(float(goal[7])-float(start[7]))<1.5*25/65535:return
        self.ready=True;self.clock=make_clock(now,path)
        if float(goal[7]) in (self.profile['closed_rad'],self.profile['open_rad']):
            self.arrival=QualifiedHold(float(before[7]),float(goal[7]))

    def advance(self,now,start,goal,desired,actual):
        if self.clock is None:return None
        direction=np.sign(float(goal[7])-float(start[7]))
        virtual=self.clock.advance(now,direction*(float(desired[7])-float(actual[7])),self.limited)
        self.tail=tail_settling(virtual,self.clock.duration)
        return virtual

    def end_follow(self):
        self.clock=None;self.tail=False

    def finish_settle(self):
        self.arrival=None

    def command(self,reference,q,v,age,recent):
        settling=self.ready and (self.clock is None or self.tail)
        kp=self.gain.choose(float(reference),float(q),float(v),age,settling)
        arrived=bool(self.arrival and self.arrival.allow(age,float(reference),float(q),float(v),recent,settling))
        self.last=dict(self.gain.last,qualified_endpoint_hold=arrived,
                       clock=copy.deepcopy(self.clock.last) if self.clock else None)
        return kp,arrived
