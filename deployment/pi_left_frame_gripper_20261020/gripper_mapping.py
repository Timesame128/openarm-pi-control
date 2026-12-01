"""Bounded full usable-stroke mapping. Geometry proxy, not Panda dynamics."""
import math
import numpy as np


class FullStrokeMapping:
    def __init__(self, profile):
        if (profile.get('schema') != 'openarm_left_fullstroke_gripper_v1' or
                profile.get('arm_side') != 'left' or profile.get('motor_id') != 8 or
                profile.get('usable_endpoints_recorded') is not True):
            raise ValueError('Need an audited left motor-8 endpoint profile')
        self.data = profile
        self.points = np.asarray([[p['motor_rad'],p['aperture_m']] for p in profile['samples']],dtype=float)
        if self.points.ndim != 2 or self.points.shape[1] != 2 or len(self.points) < 3 or not np.isfinite(self.points).all():
            raise ValueError('Need at least three finite real samples')
        if (np.any(np.diff(self.points[:,0]) <= 0) or np.any(np.diff(self.points[:,1]) <= 0) or
                self.points[0,0] < -.01 or self.points[-1,0] > .7954 or
                self.points[0,1] < 0 or self.points[-1,1] > .20):
            raise ValueError('Expected monotonic left pinch-gripper measurements within official bounds')
        self.closed, self.open = self.points[[0,-1],0]
        if (abs(self.closed - float(profile['closed_motor_rad'])) > 1e-9 or
                abs(self.open - float(profile['open_motor_rad'])) > 1e-9):
            raise ValueError('Endpoint records and sample table disagree')
        if profile.get('source_audits_passed') is not True:
            raise ValueError('Endpoint motion and measurement audits must pass')

    def check_position(self, motor_rad):
        if not math.isfinite(motor_rad) or not self.closed <= motor_rad <= self.open:
            raise ValueError('Feedback outside measured usable stroke; no extrapolation')
        return float(motor_rad)

    def aperture(self, motor_rad):
        q = self.check_position(motor_rad)
        return float(np.interp(q,self.points[:,0],self.points[:,1]))

    def fingers(self, motor_rad):
        # Endpoints are the usable physical stroke. The closed endpoint can have
        # a small real gap; proxy zero does not mean a measured zero-mm aperture.
        w = self.aperture(motor_rad)
        fraction = (w-self.points[0,1])/(self.points[-1,1]-self.points[0,1])
        return np.array([.04*fraction,-.04*fraction])

    def motor_for_aperture(self, aperture_m):
        if not math.isfinite(aperture_m) or not self.points[0,1] <= aperture_m <= self.points[-1,1]:
            raise ValueError('Requested aperture outside measured range')
        return float(np.interp(aperture_m,self.points[:,1],self.points[:,0]))

    def next_target(self, motor_rad, action, *, dt_s=.05, observation_age_s=0):
        q = self.check_position(motor_rad)
        if (not math.isfinite(action) or not math.isfinite(dt_s) or not 0 < dt_s <= .1 or
                not math.isfinite(observation_age_s) or not 0 <= observation_age_s <= .2):
            raise ValueError('Invalid action, cycle time, or stale observation')
        # Positive LIBERO closes. Preserve sign-based commands; zero holds.
        direction = 0 if abs(action) <= 1e-6 else (-1 if action > 0 else 1)
        endpoint = self.closed if direction < 0 else self.open if direction > 0 else q
        target = q + float(np.clip(endpoint-q,-.025*dt_s,.025*dt_s))
        return dict(motor_id=8, motor_rad=target, endpoint_rad=float(endpoint),
                    speed_limit_rad_s=.025, action_semantics='positive_close_negative_open_zero_hold',
                    arm_motor_commands=[], persistent_register_writes=[],
                    hardware_control=False, execution_eligible=False,
                    note='Target calculation only; requires a supervised runtime and fresh CAN feedback')
