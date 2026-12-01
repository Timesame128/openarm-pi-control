"""Deterministic supervised direction-check trajectory; no CAN or ROS imports."""
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
import sys
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'pi_left_adapter_20261019'))
from adapter import JOINTS, LeftArmModel


def roundtrip_ok(excursion, end_delta, amplitude):
    if amplitude not in (.5, 1., 3.) or not np.isfinite([excursion, end_delta]).all():
        return False
    return bool(excursion >= np.deg2rad(amplitude - .15)
                and excursion <= np.deg2rad(amplitude + .25)
                and abs(end_delta) <= .002 and excursion - end_delta >= np.deg2rad(.05))


def make_plan(model, raw_anchor, joint=4, excursion_deg=1.):
    anchor = np.asarray(raw_anchor, float)
    if joint != 4 or anchor.shape != (8,) or not np.isfinite(anchor).all():
        raise ValueError('Need eight finite raw angles and J4 only')
    if excursion_deg not in (.5, 1., 3.): raise ValueError('Only staged amplitudes .5, 1, 3 are allowed')
    model.check_q(anchor[:7])
    target = anchor.copy(); target[joint - 1] += np.deg2rad(excursion_deg)
    model.check_q(target[:7])
    current_pose, target_pose = model.fk(anchor[:7]), model.fk(target[:7])
    rows = [anchor.copy(), target.copy(), target.copy(), anchor.copy(), anchor.copy()]
    moving_s = 6 * excursion_deg
    times = [.1, moving_s + .1, moving_s + 8.1, 2 * moving_s + 8.1, 2 * moving_s + 16.1]
    # Zero endpoint velocities produce cubic interpolation, whose peak is 1.5*dq/dt.
    peak = max(1.5 * np.max(abs(b[:7] - a[:7])) / (tb - ta)
               for a, b, ta, tb in zip(rows, rows[1:], times, times[1:]))
    if peak > np.deg2rad(.25) + 1e-10:
        raise ValueError('Cubic interpolation would exceed the speed cap')
    return {'schema': 'openarm_left_single_joint_direction_plan_v1', 'joint': joint,
            'joint_order': JOINTS, 'raw_anchor_rad': anchor.tolist(),
            'times_s': times, 'hold_window_s': [times[2] - 1.5, times[2] - .1], 'positions_rad': [r[:7].tolist() for r in rows],
            'gripper_target_changed': False, 'commanded_excursion_deg': excursion_deg,
            'maximum_command_speed_deg_s': float(np.rad2deg(peak)),
            'nominal_tcp_delta_base_mm': ((target_pose[:3, 3] - current_pose[:3, 3]) * 1000).tolist(),
            'nominal_tcp_rotation_change_deg': float(np.rad2deg(np.linalg.norm(
                Rotation.from_matrix(target_pose[:3, :3] @ current_pose[:3, :3].T).as_rotvec()))),
            'zero_or_direction_verified': False, 'model_geometry_is_provisional': True,
            'learned_policy': False, 'urdf_sha256': model.urdf_sha256}
