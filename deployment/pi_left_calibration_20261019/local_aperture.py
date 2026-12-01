"""Measured LOCAL aperture interpolation; never assumes full-stroke endpoints."""
import argparse
import json
import math
from pathlib import Path
import numpy as np


class LocalApertureCurve:
    def __init__(self, records):
        if len(records) < 3: raise ValueError('Need at least three real opening measurements')
        rows, issues = [], []
        for i, record in enumerate(records):
            if (record.get('schema') != 'openarm_left_physical_measurement_v1'
                    or record.get('arm_side') != 'left' or record.get('source_audit_passed') is not True
                    or record.get('feedback_stable') is not True or record.get('hardware_control') is not False):
                raise ValueError('Need stable, audited real measurement records')
            m = record['measurement']
            q, width = float(record['motor_median_rad'][7]), float(m['aperture_mm']) / 1000
            if not math.isfinite(q) or not math.isfinite(width) or not 0 <= width <= .08:
                raise ValueError('Finite width in virtual Panda range 0..80 mm is required')
            rows.append((q, width))
            if m.get('approximate') or m.get('uncertainty_mm') is None: issues.append(f'point_{i + 1}_approximate_or_unknown_uncertainty')
            if m.get('surface') != 'minimum_inner_contact_surfaces': issues.append(f'point_{i + 1}_contact_surface_unconfirmed')
        self.points = np.array(sorted(rows))
        if np.any(np.diff(self.points[:, 0]) < .02): raise ValueError('Need distinct motor positions separated by >=0.02 rad')
        differences = np.diff(self.points[:, 1])
        if not (np.all(differences > .0005) or np.all(differences < -.0005)):
            raise ValueError('Measured aperture must be strictly monotonic and resolve >=0.5 mm changes')
        self.issues = issues

    def width(self, motor_rad):
        if not math.isfinite(motor_rad) or not self.points[0, 0] <= motor_rad <= self.points[-1, 0]:
            raise ValueError('Feedback outside measured local range; extrapolation prohibited')
        return float(np.interp(motor_rad, self.points[:, 0], self.points[:, 1]))

    def virtual_panda_fingers(self, motor_rad):
        # Absolute aperture proxy in meters. The smallest locally sampled width
        # remains nonzero; it is NOT mislabeled as fully closed.
        half = self.width(motor_rad) / 2
        return np.array([half, -half])

    def shadow_next_motor(self, motor_rad, action, dt_s=.05):
        self.width(motor_rad)
        if not math.isfinite(action) or not math.isfinite(dt_s) or not 0 < dt_s <= .1:
            raise ValueError('Invalid action or time step')
        opening_motor_direction = np.sign(self.points[-1, 1] - self.points[0, 1])
        # LIBERO positive closes, negative opens. This is a rate-limited local
        # diagnostic mapping, not a reproduction of Panda actuator dynamics.
        target = motor_rad - np.sign(action) * opening_motor_direction * .025 * dt_s
        return {'motor_rad': float(np.clip(target, self.points[0, 0], self.points[-1, 0])),
                'hardware_control': False, 'execution_eligible': False}

    def report(self):
        return {'schema': 'openarm_left_local_aperture_curve_v1',
                'points': [{'motor_rad': float(q), 'aperture_m': float(w)} for q, w in self.points],
                'numeric_monotonicity_passed': True, 'quality_issues': self.issues,
                'measurement_quality_verified': not self.issues,
                'full_stroke_endpoints_verified': False, 'hardware_control': False,
                'execution_eligible': False, 'extrapolation_allowed': False,
                'virtual_finger_definition': '[aperture_m/2, -aperture_m/2]; physical-width proxy, not actual Panda encoders'}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('measurements', nargs='+', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    curve = LocalApertureCurve([json.loads(path.read_text()) for path in args.measurements])
    result = curve.report()
    result['source_files'] = [str(path.resolve()) for path in args.measurements]
    with args.output.open('x') as stream: json.dump(result, stream, indent=2)
    print(json.dumps(result, indent=2))


if __name__ == '__main__': main()
