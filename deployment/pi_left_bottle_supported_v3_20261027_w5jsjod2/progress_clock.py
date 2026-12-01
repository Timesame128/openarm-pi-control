"""Bounded monotone trajectory clock, driven by tracking headroom.

No CAN, gains, feedforward, compensation or feedback rewriting. The fixed
endpoint survives slowdown; virtual time never reverses or rebases to q.
"""
import math

PARAMETERS=dict(full_rate_error_rad=.015,minimum_rate_error_rad=.020,
    minimum_rate=.05,effort_limited_rate=.8,maximum_rate_slope_s_inv=1.)


class ProgressClock:
    def __init__(self,now,duration,peak_velocity,peak_acceleration,*,acceleration_limit=.05,maximum_wall_s=90.):
        values=(now,duration,peak_velocity,peak_acceleration,acceleration_limit,maximum_wall_s)
        if not all(math.isfinite(x) for x in values) or duration<=0 or duration>maximum_wall_s or peak_velocity<0 or peak_acceleration<0:
            raise ValueError('Invalid governed trajectory')
        if peak_velocity>.025+1e-12 or peak_acceleration>acceleration_limit+1e-12:raise ValueError('Unreviewed reference limits')
        headroom=acceleration_limit-peak_acceleration
        self.slope=min(1.,.9*headroom/peak_velocity) if peak_velocity>0 else 1.
        if self.slope<.05:raise ValueError('Insufficient acceleration headroom for bounded slowdown')
        self.began=self.previous=now;self.duration=duration;self.maximum_wall=maximum_wall_s
        self.virtual=0.;self.rate=1.;self.faulted=False;self.minimum_rate_seen=1.;self.slowed_ticks=0
        self.acceleration_bound=peak_acceleration+peak_velocity*self.slope
        self.last={}

    def advance(self,now,directed_reference_error,effort_limited=False):
        if self.faulted:raise ValueError('Faulted trajectory clock cannot resume')
        dt=now-self.previous
        reason=None
        if not all(math.isfinite(x) for x in (now,directed_reference_error)):reason='Nonfinite trajectory clock input'
        elif dt<0 or dt>.1:reason='Original100ms trajectory clock interval violated'
        elif now-self.began>self.maximum_wall:reason='Original90second motion wall limit reached'
        if reason:self.faulted=True;raise ValueError(reason)
        # A small positive rate prevents waiting forever for a static P-only
        # residual below the release threshold. Real no-progress/torque and
        # tracking guards remain authoritative on every control tick.
        low=PARAMETERS['full_rate_error_rad'];high=PARAMETERS['minimum_rate_error_rad']
        target=max(PARAMETERS['minimum_rate'],min(1.,(high-directed_reference_error)/(high-low)))
        if effort_limited:target=min(target,PARAMETERS['effort_limited_rate'])
        old=self.rate;step=self.slope*dt
        self.rate=max(old-step,min(old+step,target))
        self.virtual=min(self.duration,self.virtual+.5*(old+self.rate)*dt)
        self.previous=now;self.minimum_rate_seen=min(self.minimum_rate_seen,self.rate)
        if self.rate<1.-1e-12:self.slowed_ticks+=1
        self.last=dict(virtual_s=self.virtual,rate=self.rate,target_rate=target,directed_error_rad=directed_reference_error,
            effort_limited=bool(effort_limited),wall_s=now-self.began,rate_slope_limit=self.slope,
            acceleration_upper_bound_rad_s2=self.acceleration_bound)
        return self.virtual
