"""Bounded bootstrap for a quiet joint following a changing policy reference.

No new torque, speed, trim cap, timeout or target tolerance. Do not pretend the
reference has been stationary. Only the explicitly bound new scope enables this
adapter; its output still enters original SDK slew/budget/progress guards.
"""
import numpy as np

LEGACY_PROFILE=dict(mode='quiet_joint_continuous_reference_bootstrap_v1',actual_quiet_s=.75,
    same_error_direction_s=.75,update_period_s=.2,quiet_range_rad=float(np.deg2rad(.03)),
    moving_away_reset_rad=float(np.deg2rad(.005)),limits='existing_bridge_deadband_step_admission_and_combined_cap',
    learn_only_from_fresh_policy=True,joint2_and_gripper_excluded=True,
    preserve_same_error_support=True,opposing_bias_release_deg_s=.5,
    following_conflict_resolution='nearest_hard_feasible_braking_velocity')

PROFILE=dict(LEGACY_PROFILE,mode='quiet_joint_continuous_reference_bootstrap_v2',
    learn_only_from_fresh_policy=False,local_hold_requires_prior_policy=True,
    local_hold_increment_cap='measured_error_within_original_combined_cap',
    local_hold_progress_guard='original_high_effort_two_second_guard_applies')


class ContinuousSupport:
    def __init__(self,bridge,*,profile=None):
        self.profile=dict(PROFILE if profile is None else profile)
        if self.profile not in (PROFILE,LEGACY_PROFILE):raise ValueError('Unreviewed continuous support profile')
        self.accepted_reference=False
        self.bridge=bridge;self.last_age=None;self.last_desired=None
        self.anchor=np.full(8,np.nan);self.quiet_since=np.zeros(8)
        self.direction=np.zeros(8);self.direction_since=np.zeros(8);self.updated=np.full(8,-np.inf)
        self.last_report={}

    def update(self,desired,gravity,age,actual,moving,limited,*,fresh_policy,local_hold=False,reviewed_native_reference=False):
        desired=np.asarray(desired,float);actual=np.asarray(actual,float)
        if desired.shape!=(8,) or actual.shape!=(8,) or not np.isfinite([desired,actual]).all():raise ValueError('Malformed support feedback')
        if type(fresh_policy) is not bool:raise ValueError('Explicit fresh policy context required')
        if type(local_hold) is not bool or fresh_policy and local_hold:raise ValueError('Conflicting local support context')
        if type(reviewed_native_reference) is not bool or reviewed_native_reference and (fresh_policy or local_hold):
            raise ValueError('Conflicting reviewed native support context')
        if reviewed_native_reference and self.profile!=PROFILE:raise ValueError('Reviewed native support requires active v2 profile')
        if fresh_policy:self.accepted_reference=True
        elif not local_hold:self.accepted_reference=False
        qualified_hold=bool(local_hold and self.accepted_reference and self.profile.get('local_hold_requires_prior_policy'))
        if self.last_age is not None and not 0<age-self.last_age<=.1:raise ValueError('Continuous support clock gap')
        limited=np.asarray(limited,bool)
        if limited.shape!=(8,):raise ValueError('Eight limiter feedback flags required')
        b=self.bridge
        old=b.trim.copy();old_age=b.last_age
        wire,ff=b.update(desired,gravity,age,actual,moving,limited)
        before=b.trim.copy();learned=np.zeros(8,bool);preserved=np.zeros(8,bool)
        for i in range(7):
            if i==1 or not b.trim_axes[i]:continue
            error=desired[i]-actual[i];direction=float(np.sign(error))
            # Reference ripple is not a reversal of the required support if
            # its error still needs the same sign. Never preserve saturation
            # or opposing bias, and never grow a cap through this handoff.
            if (not limited[i] and error*old[i]>0 and b.trim_deadband_rad[i]<abs(error)<=b.trim_admission_rad
                and b.trim[i]*old[i]>=0 and abs(b.trim[i])<abs(old[i])):
                b.trim[i]=old[i];preserved[i]=True
            elif old[i]*error<0 and abs(error)>b.trim_deadband_rad[i] and b.trim[i]*old[i]>0:
                rate=np.deg2rad(PROFILE['opposing_bias_release_deg_s'])*(age-old_age)
                target=old[i]+float(np.clip(-old[i],-rate,rate))
                b.trim[i]=float(np.copysign(min(abs(b.trim[i]),abs(target)),old[i]))
            if not np.isfinite(self.anchor[i]) or abs(actual[i]-self.anchor[i])>=PROFILE['quiet_range_rad']:
                self.anchor[i]=actual[i];self.quiet_since[i]=age
            away=self.last_desired is not None and direction*(desired[i]-self.last_desired[i]) < -PROFILE['moving_away_reset_rad']
            eligible=b.trim_deadband_rad[i]<abs(error)<=b.trim_admission_rad
            if not eligible or direction!=self.direction[i] or away:
                self.direction[i]=direction if eligible and not away else 0.;self.direction_since[i]=age
            # Respect the frozen bridge's own update clock too: never learn
            # twice in one period if its quiet-target learner already updated.
            if ((fresh_policy or reviewed_native_reference or qualified_hold) and eligible and not away and self.direction[i]==direction and not limited[i]
                and age-self.direction_since[i]>=PROFILE['same_error_direction_s']
                and age-self.quiet_since[i]>=PROFILE['actual_quiet_s']
                and age-max(self.updated[i],b.last_trim_update[i])>=PROFILE['update_period_s']):
                step=direction*min(b.trim_step_rad[i],abs(error)-b.trim_deadband_rad[i])
                cap=b.trim_cap[i]
                if qualified_hold:
                    cap=min(cap,abs(error))
                    # Only add support toward this already accepted local
                    # target. Do not clip an inherited larger bias abruptly.
                    if direction*b.trim[i]<0 or abs(b.trim[i])>=cap:continue
                b.trim[i]=float(np.clip(b.trim[i]+step,-cap,cap))
                self.updated[i]=age;b.last_trim_update[i]=age;learned[i]=b.trim[i]!=before[i]
        wire=np.asarray(wire,float)+(b.trim-before)
        self.last_age=age;self.last_desired=desired.copy()
        self.last_report=dict(mode=self.profile['mode'],fresh_policy=fresh_policy,qualified_local_hold=qualified_hold,
            reviewed_native_reference=reviewed_native_reference,trim_cap_rad=b.trim_cap.tolist(),learned_axes=learned.tolist(),
            preserved_axes=preserved.tolist(),combined_trim_rad=b.trim.tolist(),limits_unchanged=True)
        return wire,ff
