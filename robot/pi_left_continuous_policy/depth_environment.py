"""Camera-frame observed surfaces and conservative collision rejection.

No camera, robot, network or policy constructor. Missing depth is UNKNOWN,
not free space. Factory depth/RGB calibration is not camera/robot registration.
"""
import hashlib
import json
import numpy as np


def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()).hexdigest()


def points_checked(points):
    p = np.asarray(points, float)
    if p.ndim != 2 or p.shape[1] != 3 or len(p) < 3 or not np.isfinite(p).all():
        raise ValueError('Expected finite observed Nx3 depth points')
    if np.any(p[:, 2] <= 0): raise ValueError('Optical-frame points must have positive depth')
    return p


def fit_planes(points, *, threshold_m=.006, iterations=180, maximum_planes=4, seed=20261028):
    """RANSAC plus SVD on observed points; no semantics or gravity assumed."""
    p = points_checked(points); remaining = np.arange(len(p)); rng = np.random.default_rng(seed)
    planes = []
    for _ in range(maximum_planes):
        if len(remaining) < 500: break
        ids = rng.choice(remaining, min(5000, len(remaining)), replace=False); sample = p[ids]
        best = None; best_count = 0
        for _ in range(iterations):
            a, b, c = sample[rng.choice(len(sample), 3, replace=False)]
            normal = np.cross(b - a, c - a); length = np.linalg.norm(normal)
            if length < 1e-8: continue
            normal /= length; offset = -float(normal @ a)
            count = int(np.sum(np.abs(sample @ normal + offset) <= threshold_m))
            if count > best_count: best_count = count; best = (normal, offset)
        if best is None or best_count < 300: break
        inliers = remaining[np.abs(p[remaining] @ best[0] + best[1]) <= threshold_m]
        for _ in range(2):
            center = p[inliers].mean(axis=0)
            _, _, vt = np.linalg.svd(p[inliers] - center, full_matrices=False)
            normal = vt[-1]; offset = -float(normal @ center)
            if offset < 0: normal = -normal; offset = -offset
            inliers = remaining[np.abs(p[remaining] @ normal + offset) <= threshold_m]
        if len(inliers) < 500: break
        residual = np.abs(p[inliers] @ normal + offset)
        planes.append(dict(normal_camera=normal.tolist(), offset_m=offset, observed_inliers=len(inliers),
            fit_residual_p95_m=float(np.percentile(residual, 95)),
            observed_aabb_camera_m=[p[inliers].min(axis=0).tolist(), p[inliers].max(axis=0).tolist()]))
        remaining = remaining[np.abs(p[remaining] @ normal + offset) > threshold_m]
    separations = []
    for i, a in enumerate(planes):
        for j, b in enumerate(planes[i+1:], i+1):
            n, m = np.asarray(a['normal_camera']), np.asarray(b['normal_camera'])
            angle = np.arccos(np.clip(abs(n @ m), -1, 1))
            if angle < np.deg2rad(8):
                separations.append(dict(plane_a=i, plane_b=j, normal_angle_deg=float(np.rad2deg(angle)),
                    approximate_separation_m=abs(a['offset_m'] - np.sign(n @ m) * b['offset_m']),
                    semantic_identity_verified=False))
    return planes, separations


def observed_scene(points, *, receipt_ns, camera_sha256, frame_sha256, frame_id, view_epoch, valid_fraction):
    p = points_checked(points)
    if type(receipt_ns) is not int or receipt_ns <= 0: raise ValueError('Missing original receipt time')
    if not 0 <= valid_fraction <= 1: raise ValueError('Invalid coverage')
    for h in (camera_sha256, frame_sha256):
        if len(h) != 64: raise ValueError('Missing source identity')
    if not frame_id or not view_epoch: raise ValueError('Missing frame/view epoch')
    voxel_m = .01
    keys = np.unique(np.floor(p / voxel_m).astype(np.int64), axis=0)
    centers = (keys + .5) * voxel_m
    planes, separations = fit_planes(p)
    value = dict(schema='pi05_observed_camera_depth_scene_v1', receipt_ns=receipt_ns,
        camera_serial_sha256=camera_sha256, frame_sha256=frame_sha256, frame_id=frame_id, view_epoch=view_epoch,
        voxel_size_m=voxel_m, occupied_centers_camera_m=centers.tolist(),
        observed_points=len(p), valid_depth_fraction=valid_fraction,
        planes=planes, parallel_plane_separations=separations,
        unseen_and_missing_depth_are_unknown=True, transparent_objects_not_cleared_by_depth_holes=True,
        free_space_certified=False, camera_robot_transform=None,
        object_target_xyz=None, supplied_bottle_position_used=False,
        collision_motion_authorized=False)
    value['scene_sha256'] = digest(value)
    return value


def verify_scene(scene):
    value = dict(scene); claim = value.pop('scene_sha256', None)
    if digest(value) != claim: raise ValueError('Depth scene changed')
    if not value['unseen_and_missing_depth_are_unknown'] or value['free_space_certified']:
        raise ValueError('Partial observed depth cannot certify free space')


def register_observations(scene, registration, *, now_ns, max_age_ns=500_000_000):
    """Return observed voxels only after a separately validated rigid transform.

    A table-plane fit has insufficient observability for full extrinsics. A
    camera adjustment changes view_epoch and invalidates earlier registration.
    This function never infers an absent transform or broadens sensor coverage.
    """
    verify_scene(scene)
    if type(now_ns) is not int or not 0 <= now_ns - scene['receipt_ns'] <= max_age_ns:
        raise ValueError('Depth scene stale or future')
    if registration is None: raise ValueError('Verified camera-to-arm registration unavailable')
    if registration.get('source_frame') != scene['frame_id'] or registration.get('target_frame') != 'openarm_left_base_link':
        raise ValueError('Registration frames differ')
    if registration.get('camera_serial_sha256') != scene['camera_serial_sha256'] or registration.get('view_epoch') != scene['view_epoch']:
        raise ValueError('Camera/view changed after registration')
    if (registration.get('validated') is not True or registration.get('observability_rank') != 6
            or registration.get('independent_validation') is not True
            or not isinstance(registration.get('evidence_sha256'), str)
            or len(registration['evidence_sha256']) != 64):
        raise ValueError('Full camera/arm transform lacks independent validation')
    if registration.get('validated_frame_sha256') != scene['frame_sha256']:
        raise ValueError('Current camera pose has not been validated for this frame')
    t = np.asarray(registration.get('base_from_depth_camera'), float)
    if (t.shape != (4, 4) or not np.isfinite(t).all() or not np.allclose(t[3], [0, 0, 0, 1], atol=1e-10)
            or not np.allclose(t[:3, :3].T @ t[:3, :3], np.eye(3), atol=1e-9)
            or abs(np.linalg.det(t[:3, :3]) - 1) > 1e-9):
        raise ValueError('Invalid rigid camera/arm transform')
    uncertainty = registration.get('position_uncertainty_bound_m')
    if type(uncertainty) not in (float, int) or not np.isfinite(uncertainty) or uncertainty < 0:
        raise ValueError('Registration requires explicit uncertainty bound')
    p = points_checked(scene['occupied_centers_camera_m'])
    return p @ t[:3, :3].T + t[:3, 3], float(uncertainty)


def reject_observed_collision(scene, registration, robot_boxes_base_m, *, now_ns):
    """Conservative AABB/occupied-voxel rejection, never a free-space permit.

    robot_boxes must already enclose future swept/error/stopping volumes from
    the controller. Absence of an observed collision does not clear unknown
    depth, transparent objects, occluded surfaces or off-camera right-arm space.
    """
    result = dict(passed=False, collision_rejected=False, motion_clearance_qualified=False,
                  observation_check_completed=False, execution_eligible=False,
                  reason=None, scene_sha256=scene.get('scene_sha256'))
    try:
        points, uncertainty = register_observations(scene, registration, now_ns=now_ns)
        boxes = np.asarray(robot_boxes_base_m, float)
        if (boxes.ndim != 3 or boxes.shape[1:] != (2, 3) or not len(boxes)
                or not np.isfinite(boxes).all() or np.any(boxes[:, 0] > boxes[:, 1])):
            raise ValueError('Expected conservative swept robot AABBs')
        # Rotation can turn a voxel: its half diagonal safely bounds every axis.
        padding = np.sqrt(3) * scene['voxel_size_m'] / 2 + uncertainty
        for box in boxes:
            if np.any(np.all((points >= box[0] - padding) & (points <= box[1] + padding), axis=1)):
                result.update(collision_rejected=True, observation_check_completed=True,
                              reason='Observed obstacle intersects swept robot envelope')
                return result
        # Keep even the generic passed flag FALSE: a future caller must not
        # accidentally use successful observation processing as motion permit.
        result.update(observation_check_completed=True,
                      reason='No observed overlap; unknown space remains unqualified')
    except (ValueError, KeyError, TypeError) as exc: result['reason'] = str(exc)
    return result
