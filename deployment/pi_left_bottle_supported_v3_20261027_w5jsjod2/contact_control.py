"""Candidate bottle-contact supervisor. Pure calculations; no CAN or lift.

An external, reviewed owner must retain its feedback, packet, collision and
unchanged progress guards. Contact evidence is required before closing; a
model's close sign alone is never sufficient. No runtime installs this module.
"""
from collections import deque
from dataclasses import dataclass
import math


Q = 25 / 65535


class ContactStop(ValueError):
    pass


@dataclass(frozen=True)
class Profile:
    diameter_m: float = .065
    diameter_uncertainty_m: float = .005
    maximum_compression_m: float = .002
    closing_speed_rad_s: float = .010
    acceleration_rad_s2: float = .05
    kp: float = 15.
    kd: float = .1
    request_budget_nm: float = .2
    feedback_stop_nm: float = .35
    candidate_request_nm: float = .10
    candidate_feedback_nm: float = .08
    candidate_duration_s: float = .35
    hold_feedforward_nm: float = .06
    feedforward_rate_nm_s: float = .05
    hold_qualification_s: float = 2.
    maximum_contact_window_s: float = 20.
    maximum_transaction_s: float = 90.

    def validate(self):
        if self != Profile():
            raise ValueError('This candidate is limited to the confirmed65mm empty bottle')


def duration(start, goal, p):
    delta = abs(goal - start)
    required = max(1., 1.875 * delta / p.closing_speed_rad_s,
                   math.sqrt(5.774 * delta / p.acceleration_rad_s2))
    return math.ceil(required / .05) * .05


def reference(start, goal, elapsed, total):
    u = min(max(elapsed / total, 0.), 1.)
    return start + (goal - start) * (10*u**3 - 15*u**4 + 6*u**5)


class UnloadProfile:
    """Brake the existing closing velocity, then return to contact position.

    Position and velocity stay continuous at the contact transition. The
    finite acceleration limit applies to braking as well as the return.
    """
    def __init__(self, start, velocity, goal, p):
        if velocity > 1e-10 or goal < start or abs(velocity) > p.closing_speed_rad_s + 1e-10:
            raise ValueError('Expected a closing reference followed by bounded unloading')
        self.start, self.velocity, self.goal = start, velocity, goal
        self.acceleration = p.acceleration_rad_s2
        self.brake_s = -velocity / self.acceleration
        self.bottom = start - velocity*velocity/(2*self.acceleration)
        distance = goal - self.bottom
        self.peak_velocity = min(p.closing_speed_rad_s, math.sqrt(distance*self.acceleration))
        self.ramp_s = self.peak_velocity/self.acceleration
        self.flat_s = (max(0., distance/self.peak_velocity-self.ramp_s)
                       if self.peak_velocity > 0 else 0.)
        self.duration = self.brake_s + 2*self.ramp_s + self.flat_s

    def at(self, elapsed):
        t = max(0., elapsed)
        a = self.acceleration
        if t <= self.brake_s:
            return self.start+self.velocity*t+.5*a*t*t
        t -= self.brake_s
        if t <= self.ramp_s:
            return self.bottom+.5*a*t*t
        if t <= self.ramp_s+self.flat_s:
            return self.bottom+.5*self.peak_velocity*self.ramp_s+self.peak_velocity*(t-self.ramp_s)
        remaining = max(0., self.duration-elapsed)
        return self.goal-.5*a*remaining*remaining


def verify_alignment(evidence, now_ns, session, generation, diameter_m, *, operator_max_age_s=.6):
    if not isinstance(evidence, dict):
        raise ContactStop('No verified local grasp alignment')
    if (type(now_ns) is not int or now_ns <= 0 or type(generation) is not int or generation < 1
            or not isinstance(session, str) or not session):
        raise ContactStop('Invalid owner or time identity')
    if (type(evidence.get('generation')) is not int or
            any(evidence.get(k) is not True for k in ('arms_held',
                'target_between_fingers_verified','local_scene_clear_verified'))):
        raise ContactStop('Explicit local alignment booleans required')
    required = dict(target_id='red_capped_empty_bottle', session=session,
                    generation=generation, arms_held=True,
                    target_between_fingers_verified=True,
                    local_scene_clear_verified=True, diameter_m=diameter_m)
    if any(evidence.get(k) != v for k, v in required.items()):
        raise ContactStop('Model close sign is not local grasp alignment')
    if evidence.get('source') not in ('operator_confirmed', 'qualified_local_perception'):
        raise ContactStop('Unqualified alignment evidence source')
    stamp = evidence.get('observed_at_ns')
    if not .6 <= operator_max_age_s <= 90.:
        raise ContactStop('Unreviewed operator alignment window')
    window=operator_max_age_s if evidence['source']=='operator_confirmed' else .6
    if type(stamp) is not int or not 0 <= now_ns - stamp <= window*1e9:
        raise ContactStop('Grasp alignment expired')


class BottleContact:
    def __init__(self, mapping, start, evidence, now_ns, session, generation,
                 profile=Profile(), *, operator_alignment_valid_s=.6):
        profile.validate()
        verify_alignment(evidence, now_ns, session, generation, profile.diameter_m,
                         operator_max_age_s=operator_alignment_valid_s)
        self.mapping, self.p = mapping, profile
        self.start = mapping.check_position(float(start))
        width = mapping.aperture(self.start)
        if not profile.diameter_m + .008 <= width <= profile.diameter_m + .030:
            raise ContactStop('Preshape73-95mm must be completed before contact transaction')
        self.width_low = (profile.diameter_m - profile.diameter_uncertainty_m
                          - profile.maximum_compression_m)
        self.width_high = profile.diameter_m + profile.diameter_uncertainty_m
        self.goal = mapping.motor_for_aperture(self.width_low)
        self.total = duration(self.start, self.goal, profile)
        self.phase = 'closing'
        self.last_age = 0.
        self.previous_reference = self.start
        self.candidate_since = None
        self.contact_at = None
        self.anchor = None
        self.transfer_start = None
        self.transfer_at = None
        self.unload = None
        self.hold_ramp_at = None
        self.qualified_since = None
        self.hold_qualified = False
        self.samples = deque()

    def stop(self, message):
        self.phase = 'fault'
        self.hold_qualified = False
        raise ContactStop(message)

    def step(self, age, q, velocity, torque, previous_nominal_nm, *,
             feedback_age_s, motor_enabled, arms_held):
        if self.phase == 'fault':
            raise ContactStop('Fault is latched; no automatic restart')
        p = self.p
        values = (age, q, velocity, torque, previous_nominal_nm, feedback_age_s)
        if not all(math.isfinite(x) for x in values):
            self.stop('Nonfinite contact input')
        if not 0 < age - self.last_age <= .1000000001:
            self.stop('Original100ms cycle protection')
        self.last_age = age
        if not 0 <= feedback_age_s <= .1 or not motor_enabled or not arms_held:
            self.stop('Fresh local feedback and stationary arm required')
        if age > p.maximum_transaction_s:
            self.stop('Contact transaction timed out')
        if abs(torque) > p.feedback_stop_nm or abs(previous_nominal_nm) > p.request_budget_nm + 1e-9:
            self.stop('Original request/feedback budget exceeded')
        if abs(velocity) > .5 or not self.mapping.closed - .003 <= q <= self.mapping.open + .003:
            self.stop('Original velocity/stroke protection')
        width = self.mapping.aperture(min(max(q, self.mapping.closed), self.mapping.open))
        self.samples.append((age, q))
        while self.samples and self.samples[0][0] < age - .35 - 1e-9:
            self.samples.popleft()
        stable = (len(self.samples) >= 7 and self.samples[-1][0] - self.samples[0][0] >= .30 - 1e-9
                  and max(x[1] for x in self.samples) - min(x[1] for x in self.samples) <= 2*Q + 1e-10
                  and abs(velocity) <= .03)
        ff = 0.
        if self.phase == 'closing':
            target = reference(self.start, self.goal, age, self.total)
            candidate = (self.width_low <= width <= self.width_high and stable
                         and target < q - 2*Q
                         and previous_nominal_nm <= -p.candidate_request_nm
                         and torque <= -p.candidate_feedback_nm)
            if candidate:
                if self.candidate_since is None:
                    self.candidate_since = age
                if age - self.candidate_since >= p.candidate_duration_s - 1e-9:
                    self.anchor = q
                    self.contact_at = age
                    self.transfer_at = age
                    self.transfer_start = target
                    u = min(age / self.total, 1.)
                    closing_velocity = (self.goal-self.start)*30*u*u*(1-u)*(1-u)/self.total
                    self.unload = UnloadProfile(target, closing_velocity, self.anchor, p)
                    self.phase = 'unloading'
            else:
                self.candidate_since = None
            if age > self.total + 1.:
                self.stop('No verified contact before minimum allowed width')
        elif self.phase == 'unloading':
            target = self.unload.at(age-self.transfer_at)
            if age - self.transfer_at >= self.unload.duration:
                self.phase = 'hold_ramp'
                self.hold_ramp_at = age
        else:
            target = self.anchor
            ff = -min(p.hold_feedforward_nm,
                      p.feedforward_rate_nm_s * (age - self.hold_ramp_at))
            if abs(ff) >= p.hold_feedforward_nm - 1e-10:
                self.phase = 'holding'
            good = (self.phase == 'holding' and stable and -.10 <= torque <= -.03
                    and abs(previous_nominal_nm) < .12)
            if good:
                if self.qualified_since is None:
                    self.qualified_since = age
                self.hold_qualified = age - self.qualified_since >= p.hold_qualification_s - 1e-9
            else:
                self.qualified_since = None
                self.hold_qualified = False
        if self.anchor is not None:
            if age - self.contact_at > p.maximum_contact_window_s:
                self.stop('Contact hold deadline is not renewable')
            if (not self.width_low <= width <= self.width_high or
                    abs(width - self.mapping.aperture(self.anchor)) > p.maximum_compression_m):
                self.stop('Contact lost, compression or slip outside approved candidate range')
        if abs(target - q) > .03:
            self.stop('Original tracking error protection')
        self.previous_reference = target
        return dict(phase=self.phase,position_rad=target,kp=p.kp,kd=p.kd,
                    feedforward_nm=ff,contact_candidate=self.anchor is not None,
                    low_output_hold_qualified=self.hold_qualified,
                    qualified_endpoint_hold=False,reset_progress_history=False,
                    arm_motion_authorized=False,lift_authorized=False,
                    grasp_success_verified=False,hardware_control=False)


def apply_motor8_only(reference_vector, kp_vector, kd_vector, ff_vector, decision):
    vectors = [list(v) for v in (reference_vector, kp_vector, kd_vector, ff_vector)]
    if any(len(v) != 8 for v in vectors):
        raise ValueError('Need eight-axis vectors')
    for vector, key in zip(vectors, ('position_rad','kp','kd','feedforward_nm')):
        vector[7] = decision[key]
    return tuple(vectors)
