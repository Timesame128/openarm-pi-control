"""Read-only physical measurement records and rigid-frame fitting.

No motor command implementation. Measurements never set verification flags by
themselves; historical snapshots, reports and configuration are preserved.
"""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import time
import uuid

import numpy as np
from scipy.spatial.transform import Rotation

TASK = Path(__file__).resolve().parent
ROOT = TASK.parent
sys.path.insert(0, str(ROOT / 'pi_left_adapter_20261019'))
from adapter import LeftArmModel, transform


def rigid_fit(base_points_m, policy_points_m, heldout_base_m, heldout_policy_m, tolerance_m=.003):
    """Fit T_policy_base; require separate measured validation points."""
    a, b = np.asarray(base_points_m, float), np.asarray(policy_points_m, float)
    va, vb = np.asarray(heldout_base_m, float), np.asarray(heldout_policy_m, float)
    if (a.ndim != 2 or a.shape[1] != 3 or len(a) < 4 or a.shape != b.shape
            or va.ndim != 2 or va.shape[1] != 3 or len(va) < 1 or va.shape != vb.shape
            or not all(np.isfinite(x).all() for x in (a, b, va, vb))
            or not np.isfinite(tolerance_m) or not 0 < tolerance_m <= .01):
        raise ValueError('Need >=4 finite fit pairs and >=1 held-out pair, units meters')
    ca, cb = a.mean(axis=0), b.mean(axis=0)
    if min(np.linalg.svd(a - ca, compute_uv=False)[1], np.linalg.svd(b - cb, compute_uv=False)[1]) < .01:
        raise ValueError('Reference points are collinear or have insufficient spatial spread')
    if min(np.linalg.norm(a - v, axis=1).min() for v in va) < .005:
        raise ValueError('Held-out points must be distinct from fit points by >=5 mm')
    u, _, vt = np.linalg.svd((a - ca).T @ (b - cb))
    correction = np.eye(3)
    correction[2, 2] = np.linalg.det(vt.T @ u.T)
    r = vt.T @ correction @ u.T
    t = cb - r @ ca
    matrix = np.eye(4)
    matrix[:3, :3], matrix[:3, 3] = r, t
    fit_errors = np.linalg.norm(a @ r.T + t - b, axis=1)
    validation_errors = np.linalg.norm(va @ r.T + t - vb, axis=1)
    if max(fit_errors.max(), validation_errors.max()) > tolerance_m:
        raise ValueError(f'Rigid frame residual exceeds {tolerance_m * 1000:g} mm')
    return {'matrix': transform(matrix).tolist(), 'fit_errors_m': fit_errors.tolist(),
            'heldout_errors_m': validation_errors.tolist(), 'tolerance_m': tolerance_m,
            'numeric_fit_passed': True, 'frame_alignment_verified': False,
            'note': 'Numeric agreement alone does not verify chosen policy origin or tool axes'}


def gripper_points(records):
    if len(records) < 3: raise ValueError('Need at least three distinct measured openings')
    rows = []
    for record in records:
        if (record.get('schema') != 'openarm_left_physical_measurement_v1'
                or not record.get('feedback_stable') or record.get('hardware_control') is not False):
            raise ValueError('Invalid or unstable measurement record')
        measured = record['measurement']
        if measured['aperture_mm'] is None or measured['surface'] != 'minimum_inner_contact_surfaces':
            raise ValueError('All openings must refer to the same inner contact surface definition')
        if measured['approximate'] or measured['uncertainty_mm'] is None:
            raise ValueError('Approximate points without an uncertainty are retained as notes, not verified calibration')
        uncertainty = float(measured['uncertainty_mm'])
        width = float(measured['aperture_mm'])
        if not 0 < uncertainty <= 1 or not 0 <= width <= 150: raise ValueError('Invalid aperture/uncertainty')
        rows.append((float(record['motor_median_rad'][7]), width, uncertainty))
    rows.sort()
    values = np.asarray(rows)
    if np.any(np.diff(values[:, 0]) < .02): raise ValueError('Motor openings are too close to distinguish')
    deltas = np.diff(values[:, 1])
    if not (np.all(deltas > 0) or np.all(deltas < 0)): raise ValueError('Aperture mapping is not strictly monotonic')
    if np.any(np.abs(deltas) <= values[:-1, 2] + values[1:, 2]):
        raise ValueError('Opening differences are not resolved by the stated measurement uncertainty')
    return [{'motor_rad': float(q), 'aperture_m': float(w / 1000)} for q, w, _ in rows]


def draw_model(model, q, destination):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    def centers(values):
        pose, points, index = np.eye(4), [np.zeros(3)], 0
        for fixed, axis in model.specs:
            pose = pose @ fixed
            if axis is not None:
                points.append(pose[:3, 3].copy())
                move = np.eye(4)
                move[:3, :3] = Rotation.from_rotvec(axis * values[index]).as_matrix()
                pose = pose @ move
                index += 1
        points.append(pose[:3, 3].copy())
        return np.array(points)
    current, zero = centers(q), centers(np.zeros(7))
    fig = plt.figure(figsize=(11, 6))
    ax = fig.add_subplot(121, projection='3d')
    ax.plot(*zero.T, '--', color='#9ca3af', label='URDF zero pose')
    ax.plot(*current.T, 'o-', color='#2563eb', label='Current encoders; provisional zero')
    for i, p in enumerate(current[1:-1], 1): ax.text(*p, f'J{i}', fontsize=8)
    ax.text(*current[-1], ' TCP', fontsize=10)
    ax.set(xlabel='Base X (m)', ylabel='Base Y (m)', zlabel='Base Z (m)',
           xlim=(-.35, .35), ylim=(-.25, .45), zlim=(-.65, .05))
    ax.set_box_aspect((1, 1, 1)); ax.view_init(20, -60); ax.legend(fontsize=8, loc='upper left')
    side = fig.add_subplot(122)
    side.plot(zero[:, 1], zero[:, 2], '--', color='#9ca3af', label='URDF zero')
    side.plot(current[:, 1], current[:, 2], 'o-', color='#2563eb', label='Current model')
    side.set(xlabel='Base Y (m)', ylabel='Base Z (m)', title='Front projection (Y-Z)')
    side.set_aspect('equal'); side.grid(alpha=.2); side.legend()
    fig.suptitle('Left arm geometry check — physical zero / frame alignment NOT verified', fontsize=12)
    fig.tight_layout(rect=(0, 0, 1, .94)); fig.savefig(destination, dpi=150); plt.close(fig)


def check_measured_pose(current_gripper_rad, expected_gripper_rad):
    if expected_gripper_rad is not None:
        if (not np.isfinite(expected_gripper_rad) or not np.isfinite(current_gripper_rad)
                or abs(current_gripper_rad - expected_gripper_rad) > .002):
            raise ValueError('Gripper differs from the measured pose; remeasure the current opening')


def snapshot(args):
    if args.aperture_mm is not None and (not np.isfinite(args.aperture_mm) or not 0 <= args.aperture_mm <= 150):
        raise ValueError('aperture-mm must be within 0..150')
    if args.uncertainty_mm is not None and (not np.isfinite(args.uncertainty_mm) or args.uncertainty_mm <= 0):
        raise ValueError('uncertainty-mm must be positive')
    run = TASK / 'sessions' / (time.strftime('%Y%m%dT%H%M%SZ', time.gmtime()) + '_' + uuid.uuid4().hex[:8])
    run.mkdir(parents=True, exist_ok=False)
    env = os.environ.copy(); env.update(ROS_DOMAIN_ID='78', ROS_LOCALHOST_ONLY='1')
    proc = subprocess.run(['flock', '-n', str(ROOT / 'left_arm_commissioning/can1-control.lock'),
                           '/usr/bin/python3', str(ROOT / 'ros2_single_arm_20261019/verify_real_readonly.py')],
                          env=env, capture_output=True, text=True, timeout=35)
    (run / 'capture_stdout.log').write_text(proc.stdout)
    (run / 'capture_stderr.log').write_text(proc.stderr)
    if proc.returncode: raise RuntimeError(f'Read-only capture failed; see {run}')
    capture = json.loads(proc.stdout)
    if (capture['passed'] is not True or capture['motor_commands_enabled'] is not False
            or capture['checks']['all_motors_report_disabled'] is not True):
        raise ValueError('Read-only CAN audit failed')
    source = Path(capture['run_dir'])
    samples = json.loads((source / 'ros2_samples.json').read_text())['joint']
    values = np.array([r['position'] for r in samples])
    if values.ndim != 2 or values.shape[1] != 8 or not np.isfinite(values).all() or len(values) < 20:
        raise ValueError('Missing finite stable feedback')
    median, spread = np.median(values, axis=0), np.ptp(values, axis=0)
    check_measured_pose(float(median[7]), args.expected_gripper_rad)
    model = LeftArmModel.load()
    record = {'schema': 'openarm_left_physical_measurement_v1', 'created_ns': time.time_ns(),
              'arm_side': 'left', 'hardware_control': False, 'actions_executed': 0,
              'capture_dir': str(source), 'source_audit_passed': True,
              'sample_time_ns': [min(s['stamp_ns'] for s in samples), max(s['stamp_ns'] for s in samples)],
              'motor_median_rad': median.tolist(), 'motor_peak_to_peak_rad': spread.tolist(),
              'feedback_stable': bool(np.max(spread) <= .002),
              'expected_gripper_rad': args.expected_gripper_rad,
              'measurement': {'aperture_mm': args.aperture_mm, 'approximate': args.approximate,
                              'uncertainty_mm': args.uncertainty_mm, 'surface': args.surface,
                              'source': 'onsite_user_manual_measurement', 'note': args.note},
              'zero_verified': False, 'frame_alignment_verified': False,
              'gripper_mapping_verified': False, 'urdf_sha256': model.urdf_sha256,
              'provisional_base_tcp_matrix': model.fk(median[:7]).tolist(),
              'note': 'Feedback acquired after manual measurement; user must keep the same opening. Approximate/unknown surface points cannot verify a mapping.'}
    (run / 'measurement.json').write_text(json.dumps(record, indent=2, ensure_ascii=False))
    (run / 'capture_summary.json').write_text(json.dumps(capture, indent=2))
    (run / 'joint_table.csv').write_text('motor,median_rad,median_deg,peak_to_peak_rad\n' + ''.join(
        f'{i+1},{q:.10f},{np.rad2deg(q):.6f},{d:.10f}\n' for i, (q, d) in enumerate(zip(median, spread))))
    draw_model(model, median[:7], run / 'model_check.png')
    print(json.dumps({'passed': record['feedback_stable'], 'measurement': str(run / 'measurement.json'),
                      'gripper_motor_rad': float(median[7]), 'aperture_mm': args.aperture_mm,
                      'gripper_mapping_verified': False, 'actions_executed': 0}))
    return 0 if record['feedback_stable'] else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='command', required=True)
    snap = sub.add_parser('snapshot')
    snap.add_argument('--aperture-mm', type=float)
    snap.add_argument('--approximate', action='store_true')
    snap.add_argument('--uncertainty-mm', type=float)
    snap.add_argument('--expected-gripper-rad', type=float,
                      help='Reject pairing if current gripper differs by >0.002 rad from the measured pose')
    snap.add_argument('--surface', choices=['unknown', 'minimum_inner_contact_surfaces'], default='unknown')
    snap.add_argument('--note', default='')
    frame = sub.add_parser('fit-frame')
    frame.add_argument('pairs', type=Path)
    frame.add_argument('output', type=Path)
    grip = sub.add_parser('gripper-table')
    grip.add_argument('measurements', type=Path, nargs='+')
    grip.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.command == 'snapshot': return snapshot(args)
    if args.command == 'fit-frame':
        data = json.loads(args.pairs.read_text())
        result = rigid_fit(data['base_points_m'], data['policy_points_m'],
                           data['heldout_base_m'], data['heldout_policy_m'])
    else:
        result = {'gripper_samples': gripper_points([json.loads(p.read_text()) for p in args.measurements]),
                  'gripper_aperture_verified': False, 'note': 'Candidate interpolation table; no endpoint or motor-zero changes'}
    with args.output.open('x') as stream: json.dump(result, stream, indent=2)
    print(json.dumps(result, indent=2))
    return 0


if __name__ == '__main__': raise SystemExit(main())
