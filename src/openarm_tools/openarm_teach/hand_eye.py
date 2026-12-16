"""Fixed-camera OpenArm hand-eye calibration. All translations are in metres."""

import argparse
from itertools import product
import json
import os
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from .realsense_intrinsics import rectification_map


COUNT = 18
ROOT = Path(__file__).resolve().parents[3]
DEFAULT_BOARD_CONFIG = ROOT / "config/hand-eye-board.json"
DEFAULT_COLLECTION_DIR = Path.home() / "openarm-field/数据与回放/手眼标定/左臂固定主相机"
RESULT = "extrinsics.json"
SAMPLES = "samples.jsonl"
BASE_FRAME = "arm_origin"
TOOL_FRAME = "left_ee_control_point"
CAMERA_FRAME = "realsense_main_rgb_optical"
WRIST_CAMERA_FRAME = "left_wrist_rgb_optical"
MIN_ROTATION_DEG = 5.0
MAX_REPROJECTION_PX = 1.0


def transform(rotation, translation):
    matrix = np.eye(4)
    matrix[:3, :3] = rotation
    matrix[:3, 3] = np.asarray(translation).reshape(3)
    return matrix


def checked_transform(value):
    matrix = np.asarray(value, dtype=float)
    if (matrix.shape != (4, 4) or not np.isfinite(matrix).all()
            or not np.allclose(matrix[3], [0, 0, 0, 1], atol=1e-6)):
        raise ValueError("Expected a finite homogeneous 4x4 transform")
    rotation = matrix[:3, :3]
    if (not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6)
            or not np.isclose(np.linalg.det(rotation), 1., atol=1e-6)):
        raise ValueError("Expected a proper rotation")
    return matrix


def wrist_poses(captured, limits, angle_deg):
    """Generate a nearby 2 × 3 × 3 wrist sweep within the active joint bounds."""
    from openarm_motor_manager.utils.teleop_limits import session_limits

    captured = np.asarray(captured, dtype=float)
    if (captured.shape != (8,) or not np.isfinite(captured).all()
            or np.any(captured < limits[:, 0]) or np.any(captured > limits[:, 1])):
        raise ValueError("起点超出左臂标定范围")
    # Leave half a degree inside the workspace, which the smoother also centers on measured feedback.
    bounds = session_limits(limits, captured)[4:7] + np.deg2rad([.5, -.5])
    travel = np.minimum(np.deg2rad(angle_deg), np.ptp(bounds, axis=1) / 2.)
    if np.any(travel < np.deg2rad(MIN_ROTATION_DEG)):
        raise ValueError("当前腕部行程不足以提供标定所需的旋转幅度")
    low, high = bounds[:, 0] + travel, bounds[:, 1] - travel
    center = np.clip(captured[4:7], low, high)
    grid = center + travel * np.array(list(product((-1, 1), (-1, 0, 1), (-1, 0, 1))))
    remaining = list(grid)
    wrist = captured[4:7]
    ordered = []
    while remaining:
        nearest = np.argmin(np.linalg.norm(np.asarray(remaining) - wrist, axis=1))
        wrist = remaining.pop(nearest)
        ordered.append(np.r_[captured[:4], wrist])
    return np.array(ordered)


def make_board(board):
    squares = tuple(board["squares"])
    square, marker = float(board["square_length_m"]), float(board["marker_length_m"])
    if (len(squares) != 2 or any(type(n) is not int or n < 4 for n in squares)
            or not np.isfinite([square, marker]).all() or not 0 < marker < square):
        raise ValueError("ChArUco 棋盘尺寸无效，须使用实测米制边长")
    aruco = cv2.aruco
    dictionary = getattr(aruco, board["dictionary"], None)
    if type(dictionary) is not int or not board["dictionary"].startswith("DICT_"):
        raise ValueError("未知的 ArUco 字典")
    target = aruco.CharucoBoard(squares, square, marker, aruco.getPredefinedDictionary(dictionary))
    target.setLegacyPattern(board.get("legacy_pattern", False))
    return target


def match_charuco(board, detector, gray):
    corners, ids, marker_corners, marker_ids = detector.detectBoard(gray)
    if ids is None or len(ids) < 8:
        return None
    object_points, image_points = board.matchImagePoints(corners, ids)
    xy = object_points.reshape(-1, 3)[:, :2]
    if np.linalg.matrix_rank(xy - xy[0]) < 2:
        return None
    return object_points, image_points, ids, marker_corners, marker_ids


class WristCharucoTarget:
    """Collect raw wrist-image corners before the intrinsics are known."""

    def __init__(self, board):
        self.board = board
        self.detector = cv2.aruco.CharucoDetector(board)

    def observe(self, jpeg):
        gray = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_GRAYSCALE)
        if gray is None:
            raise ValueError("腕相机 JPEG 无法解码")
        matched = match_charuco(self.board, self.detector, gray)
        if matched is None:
            return None
        _, image_points, ids, _, _ = matched
        return {"camera_frame": WRIST_CAMERA_FRAME, "image_size": list(gray.shape[::-1]),
                "corner_ids": ids.ravel().tolist(), "corners_px": image_points.reshape(-1, 2).tolist()}


class CharucoTarget:
    def __init__(self, settings, board=None):
        self.size = tuple(settings["image_size"])
        if self.size != (640, 480):
            raise ValueError("主相机内参须对应现场 640×480 RGB 原图")
        self.camera_matrix = np.asarray(settings["camera_matrix"], dtype=float)
        self.dist = np.asarray(settings["dist_coeffs"], dtype=float).reshape(-1)
        if (self.camera_matrix.shape != (3, 3) or not np.isfinite(self.camera_matrix).all()
                or not np.allclose(self.camera_matrix[2], [0, 0, 1])
                or min(self.camera_matrix[0, 0], self.camera_matrix[1, 1]) <= 0
                or len(self.dist) not in (4, 5, 8, 12, 14) or not np.isfinite(self.dist).all()):
            raise ValueError("相机内参或 OpenCV 畸变系数无效")

        self.rgb_map = None
        model = settings.get("intrinsics_source", {}).get("distortion_model", "opencv")
        if model == "none":
            self.dist = np.zeros_like(self.dist)
        elif model in ("inverse_brown_conrady", "modified_brown_conrady"):
            if self.dist.any():
                self.rgb_map = rectification_map(self.size, self.camera_matrix, self.dist, model)
                self.dist = np.zeros_like(self.dist)
        elif model not in ("brown_conrady", "opencv"):
            raise ValueError(f"主相机 RGB 畸变模型不受支持：{model}")

        self.board = board if board is not None else make_board(settings["board"])
        self.marker_board = cv2.aruco.Board(self.board.getObjPoints(), self.board.getDictionary(), self.board.getIds())
        params = cv2.aruco.CharucoParameters()
        params.cameraMatrix = self.camera_matrix
        params.distCoeffs = self.dist
        self.detector = cv2.aruco.CharucoDetector(self.board, params)

    def observe(self, jpeg):
        gray = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_GRAYSCALE)
        if gray is None or gray.shape[::-1] != self.size:
            raise ValueError("主相机帧尺寸与内参不同，或 JPEG 无法解码")
        if self.rgb_map is not None:
            gray = cv2.remap(gray, self.rgb_map, None, cv2.INTER_LINEAR)
        matched = match_charuco(self.board, self.detector, gray)
        if matched is None:
            return None
        object_points, image_points, ids, marker_corners, marker_ids = matched
        pose = None
        marker_count = 0
        if marker_ids is not None:
            marker_obj, marker_img = self.marker_board.matchImagePoints(marker_corners, marker_ids)
            if marker_obj is not None:
                # The marker borders spread the single fixed-camera PnP fit across the whole printed pattern.
                pose = self.estimate_pose(np.concatenate((object_points, marker_obj)),
                                          np.concatenate((image_points, marker_img)))
                if pose is not None:
                    marker_count = len(marker_obj)
        if pose is None:
            pose = self.estimate_pose(object_points, image_points)
        if pose is None:
            return None
        matrix, rms_px = pose
        return {"T_camera_target": matrix.tolist(), "reprojection_rms_px": rms_px,
                "marker_corner_count": marker_count,
                "corner_pixel_space": "rectified_rgb" if self.rgb_map is not None else "raw_rgb",
                "corner_ids": ids.ravel().tolist(), "corners_px": image_points.reshape(-1, 2).tolist()}

    def estimate_pose(self, object_points, image_points):
        board_points = object_points.reshape(-1, 3)
        ok, rvec, tvec = cv2.solvePnP(object_points, image_points, self.camera_matrix, self.dist)
        if not ok:
            return None
        rotation = cv2.Rodrigues(rvec)[0]
        points_in_camera = board_points @ rotation.T + tvec.ravel()
        if not np.isfinite(points_in_camera).all() or np.min(points_in_camera[:, 2]) <= 0:
            return None
        projected, _ = cv2.projectPoints(object_points, rvec, tvec, self.camera_matrix, self.dist)
        residual = projected.reshape(-1, 2) - image_points.reshape(-1, 2)
        rms_px = float(np.sqrt(np.mean(np.sum(residual ** 2, axis=1))))
        if not np.isfinite(rms_px) or rms_px > MAX_REPROJECTION_PX:
            return None
        return transform(rotation, tvec), rms_px


def require_solver():
    if not hasattr(cv2, "calibrateHandEye"):
        raise RuntimeError(f"OpenCV {cv2.__version__} 缺少 calibrateHandEye，请使用 OpenCV 4.11 或 5.1")


def check_sample_count(samples):
    if len(samples) != COUNT:
        raise ValueError(f"需要恰好 {COUNT} 组有效样本，当前有 {len(samples)} 组")


def opencv_hand_eye(robot, camera_target):
    # Require rotation diversity on both sides of AX=XB, using the actual captured poses.
    for name, matrices in (("末端", robot), ("标定板", camera_target)):
        rotations = matrices[:, :3, :3]
        vectors = Rotation.from_matrix(rotations[0].T @ rotations).as_rotvec()
        centered = vectors - vectors.mean(axis=0)
        spread = np.linalg.svd(centered, compute_uv=False) / np.sqrt(COUNT)
        if spread[1] < np.deg2rad(2):
            raise ValueError(f"{name}旋转不足，至少需要两个明显的非平行旋转轴")

    r, t = cv2.calibrateHandEye(
        list(robot[:, :3, :3].copy()), list(robot[:, :3, 3].copy()),
        list(camera_target[:, :3, :3].copy()), list(camera_target[:, :3, 3].copy()),
        method=cv2.CALIB_HAND_EYE_PARK,
    )
    return checked_transform(transform(r, t))


def mean_pose(poses):
    rotations = Rotation.from_matrix(poses[:, :3, :3])
    mean_rotation = rotations.mean()
    mean_position = poses[:, :3, 3].mean(axis=0)
    translation_mm = np.linalg.norm(poses[:, :3, 3] - mean_position, axis=1) * 1000.
    rotation_deg = np.rad2deg((mean_rotation.inv() * rotations).magnitude())
    return transform(mean_rotation.as_matrix(), mean_position), {
        "translation_rms_mm": float(np.sqrt(np.mean(translation_mm ** 2))),
        "translation_max_mm": float(translation_mm.max()),
        "rotation_rms_deg": float(np.sqrt(np.mean(rotation_deg ** 2))),
        "rotation_max_deg": float(rotation_deg.max()),
    }


def camera_result(base_camera, mode, method):
    return {
        "mode": mode, "method": method, "samples": COUNT,
        "base_frame": BASE_FRAME, "tool_frame": TOOL_FRAME, "camera_frame": CAMERA_FRAME,
        "translation_unit": "metre", "matrix_convention": "p_destination = T_destination_source @ p_source",
        "T_base_camera": base_camera.tolist(), "T_camera_base": np.linalg.inv(base_camera).tolist(),
    }


def solve(samples):
    """Re-solve captures made with the target attached to the arm."""
    require_solver()
    check_sample_count(samples)
    base_tool = np.array([checked_transform(s["T_base_tool"]) for s in samples])
    camera_target = np.array([checked_transform(s["T_camera_target"]) for s in samples])
    # Invert FK for the original fixed-camera, moving-target capture.
    tool_base = np.linalg.inv(base_tool)
    base_camera = opencv_hand_eye(tool_base, camera_target)
    tool_target, consistency = mean_pose(tool_base @ base_camera @ camera_target)
    result = camera_result(base_camera, "eye_to_hand", "OpenCV CALIB_HAND_EYE_PARK")
    result.update(T_tool_target_mean=tool_target.tolist(), tool_target_consistency=consistency)
    return result


def solve_fixed_board(samples, settings):
    require_solver()
    check_sample_count(samples)
    board = make_board(settings["board"])
    image_size = tuple(samples[0]["image_size"])
    if any(s.get("camera_frame") != WRIST_CAMERA_FRAME or tuple(s["image_size"]) != image_size for s in samples):
        raise ValueError("腕相机样本来源或分辨率不一致")
    views = [board.matchImagePoints(np.asarray(s["corners_px"], dtype=np.float32).reshape(-1, 1, 2),
                                    np.asarray(s["corner_ids"], dtype=np.int32).reshape(-1, 1)) for s in samples]
    object_points, image_points = map(list, zip(*views))
    rms, matrix, dist, rvecs, tvecs, _, _, view_errors = cv2.calibrateCameraExtended(
        object_points, image_points, image_size, None, None,
    )
    errors = view_errors.ravel()
    if (not np.isfinite(rms) or not np.isfinite(matrix).all() or not np.isfinite(dist).all()
            or min(matrix[0, 0], matrix[1, 1]) <= 0 or not np.isfinite(errors).all()
            or errors.max() > MAX_REPROJECTION_PX):
        raise ValueError("腕相机内参拟合失败，需重新采集清晰且覆盖不同倾角的标定板图像")

    base_tool = np.array([checked_transform(s["T_base_tool"]) for s in samples])
    wrist_target = np.array([checked_transform(transform(cv2.Rodrigues(r)[0], t)) for r, t in zip(rvecs, tvecs)])
    tool_wrist = opencv_hand_eye(base_tool, wrist_target)
    base_target, consistency = mean_pose(base_tool @ tool_wrist @ wrist_target)
    main_reference = settings["main_reference"]
    main_target = checked_transform(main_reference["T_camera_target"])
    base_camera = base_target @ np.linalg.inv(main_target)
    result = camera_result(base_camera, "fixed_board_dual_camera", "OpenCV calibrateCamera + CALIB_HAND_EYE_PARK")
    result.update(
        wrist_camera_frame=WRIST_CAMERA_FRAME, T_tool_wrist_camera=tool_wrist.tolist(),
        T_base_target=base_target.tolist(), base_target_consistency=consistency,
        wrist_intrinsics={"image_size": image_size, "camera_matrix": matrix.tolist(),
                          "dist_coeffs": dist.ravel().tolist(), "fit_rms_px": float(rms)},
        reprojection_rms_px=errors.tolist(), main_reprojection_rms_px=main_reference["reprojection_rms_px"],
    )
    return result


def write_result(directory, output=None):
    rows = [json.loads(line) for line in (directory / SAMPLES).read_text(encoding="utf-8").splitlines()]
    if rows and rows[0].get("camera_frame") == WRIST_CAMERA_FRAME:
        settings = json.loads((directory / "config.json").read_text(encoding="utf-8"))
        result = solve_fixed_board(rows, settings)
    else:
        result = solve(rows)
        result["reprojection_rms_px"] = [row["reprojection_rms_px"] for row in rows]
    path = output if output is not None else directory / RESULT
    with path.open("x", encoding="utf-8") as out:
        json.dump(result, out, indent=2, allow_nan=False)
        out.write("\n")
    return path


def load_config(path):
    require_solver()
    settings = json.loads(path.read_text(encoding="utf-8"))
    angle = float(settings.get("wrist_rotation_deg", 8.0))
    if not np.isfinite(angle) or angle < MIN_ROTATION_DEG:
        raise ValueError(f"wrist_rotation_deg 须至少为 {MIN_ROTATION_DEG:g}°，以提供足够的旋转激励")
    return settings, make_board(settings["board"]), angle


def main():
    parser = argparse.ArgumentParser(description="OpenArm 左臂固定主相机手眼标定")
    modes = parser.add_subparsers(dest="mode", required=True)
    collect = modes.add_parser("collect", help="打开 18 组自动采集窗口")
    collect.add_argument("--config", type=Path, default=DEFAULT_BOARD_CONFIG, help="标定板配置，默认 %(default)s")
    collect.add_argument("--output", type=Path, default=DEFAULT_COLLECTION_DIR, help="新的标定输出目录，默认 %(default)s")
    offline = modes.add_parser("solve", help="使用采集目录中的 18 组样本离线求解")
    offline.add_argument("directory", type=Path)
    offline.add_argument("--output", type=Path, help="外参文件路径，默认写入采集目录")
    args = parser.parse_args()
    try:
        if args.mode == "solve":
            print(write_result(args.directory, args.output))
            return
        load_config(args.config)
        if args.output.exists():
            raise ValueError(f"输出目录已存在：{args.output}")
        from follower import read_field_plan
        from openarm_motor_manager.utils.teleop_limits import config_path

        # Automatic capture uses the existing reviewed field support plan.
        os.environ.update(OPENARM_VR_DATASET="left_main_hand_eye", OPENARM_VR_PROMPT="桌面固定板手眼标定")
        os.environ["OPENARM_LEFT_CONFIG"] = str(config_path().resolve())
        os.environ.pop("OPENARM_VR_EMPTY_CONFIRMED", None)
        config, plan = read_field_plan()
        plan.validate(config)
        os.environ.update(OPENARM_HAND_EYE_CONFIG=str(args.config.resolve()),
                          OPENARM_HAND_EYE_OUTPUT=str(args.output.resolve()))
        os.chdir(ROOT / "teaching")
        os.execlp("dora", "dora", "run", "dataflow-left-hand-eye.yaml")
    except (AttributeError, ImportError, KeyError, OSError, RuntimeError, TypeError, ValueError, cv2.error) as exc:
        parser.exit(2, f"手眼标定：{exc}\n")


if __name__ == "__main__":
    main()
