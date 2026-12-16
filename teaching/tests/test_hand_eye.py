"""Offline checks for fixed-camera transform direction and the capture gate."""

import json
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import cv2
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.append(str(Path(__file__).resolve().parents[2] / "src"))

from openarm_motor_manager.utils.teleop_limits import target_limits
from openarm_tools.openarm_teach.hand_eye import (
    COUNT, SAMPLES, WRIST_CAMERA_FRAME, CharucoTarget, WristCharucoTarget, load_config,
    make_board, solve, solve_fixed_board, transform, wrist_poses,
)
from openarm_tools.openarm_teach.hand_eye_node import Capture
from openarm_tools.openarm_teach.realsense_intrinsics import read_factory_rgb_intrinsics


def pose(rpy, xyz):
    return transform(Rotation.from_euler("xyz", rpy, degrees=True).as_matrix(), xyz)


def test_factory_intrinsics_match_v4l_usb_and_color_profile(tmp_path, monkeypatch):
    usb = tmp_path / "video4"
    (usb / "device").mkdir(parents=True)
    (usb / "idVendor").touch()
    (usb / "serial").write_text("selected", encoding="utf-8")
    calibration = SimpleNamespace(fx=629.5, fy=630.5, ppx=319.5, ppy=240.5, width=640, height=480,
                                  model=SimpleNamespace(name="inverse_brown_conrady"),
                                  coeffs=[.12, -.05, .003, -.004, .02])

    def profile(kind="color", format="yuyv", fps=15, width=640):
        stream = Mock()
        stream.stream_type.return_value = kind
        stream.format.return_value = format
        stream.fps.return_value = fps
        stream.as_video_stream_profile.return_value = stream
        stream.width.return_value = width
        stream.height.return_value = 480
        stream.get_intrinsics.return_value = calibration
        return stream

    selected = Mock()
    selected.get_info.side_effect = {"port": str(usb / "depth_interface"), "serial": "selected"}.__getitem__
    color = profile()
    other_profiles = [profile(kind="depth"), profile(format="rgb8"), profile(fps=30), profile(width=848)]
    selected.first_color_sensor.return_value.get_stream_profiles.return_value = [*other_profiles, color]
    other = Mock()
    other.get_info.side_effect = {"port": str(tmp_path / "another_camera"), "serial": "other"}.__getitem__
    sdk = SimpleNamespace(camera_info=SimpleNamespace(physical_port="port", serial_number="serial"),
                          stream=SimpleNamespace(color="color"), format=SimpleNamespace(yuyv="yuyv"),
                          context=lambda: SimpleNamespace(query_devices=lambda: [other, selected]))
    monkeypatch.setitem(sys.modules, "pyrealsense2", sdk)

    result = read_factory_rgb_intrinsics("video4", (640, 480), 15, sys_video=tmp_path)
    assert result["camera_matrix"] == [[629.5, 0., 319.5], [0., 630.5, 240.5], [0., 0., 1.]]
    assert result["dist_coeffs"] == calibration.coeffs
    assert result["intrinsics_source"]["distortion_model"] == "inverse_brown_conrady"
    assert result["intrinsics_source"]["serial"] == "selected"
    color.get_intrinsics.assert_called_once()
    other.first_color_sensor.assert_not_called()
    for unused in other_profiles:
        unused.get_intrinsics.assert_not_called()
    with pytest.raises(RuntimeError, match="30 fps YUYV"):
        read_factory_rgb_intrinsics("video4", (848, 480), 30, sys_video=tmp_path)


def test_board_only_config_uses_sdk_projection_for_inverse_brown(tmp_path):
    rs = pytest.importorskip("pyrealsense2")
    path = tmp_path / "board.json"
    path.write_text(json.dumps({"board": {"squares": [5, 7], "square_length_m": .025,
                                          "marker_length_m": .017, "dictionary": "DICT_4X4_50"}}))
    settings, board, angle = load_config(path)
    assert angle == 8. and set(settings) == {"board"}
    matrix = [[630., 0., 320.], [0., 630., 240.], [0., 0., 1.]]
    coeffs = [.15, -.06, .01, -.015, .02]
    settings.update(image_size=[640, 480], camera_matrix=matrix, dist_coeffs=coeffs,
                    intrinsics_source={"distortion_model": "inverse_brown_conrady"})
    target = CharucoTarget(settings, board)
    intrinsics = rs.intrinsics()
    intrinsics.width, intrinsics.height = 640, 480
    intrinsics.fx = intrinsics.fy = 630.
    intrinsics.ppx, intrinsics.ppy = 320., 240.
    intrinsics.model = rs.distortion.inverse_brown_conrady
    intrinsics.coeffs = coeffs
    for x, y in ((300, 250), (30, 40), (550, 410)):
        projected = rs.rs2_project_point_to_pixel(intrinsics, [(x - 320.) / 630., (y - 240.) / 630., 1.])
        np.testing.assert_array_equal(target.rgb_map[y, x], np.asarray(projected, dtype=np.float32))
    assert not target.dist.any()
    assert settings["dist_coeffs"] == coeffs


def test_wrist_sweep_handles_a_start_near_the_limits():
    limits = target_limits()
    start = np.array([.1, -.5, 0., .6, limits[4, 1] - .003, limits[5, 0] + .004, -.1, .2])
    goals = wrist_poses(start, limits, 8.)
    assert goals.shape == (COUNT, 7)
    assert len(np.unique(goals, axis=0)) == COUNT
    np.testing.assert_array_equal(goals[:, :4], np.tile(start[:4], (COUNT, 1)))
    assert np.all(goals > limits[:7, 0]) and np.all(goals < limits[:7, 1])
    np.testing.assert_allclose(np.rad2deg(np.ptp(goals[:, 4:7], axis=0)),
                               [14. + np.rad2deg(.003), 16., 16.])


def test_eye_to_hand_recovers_camera_to_base_and_rejects_single_axis():
    base_camera = pose([14., -23., 35.], [.4, -.2, .8])
    tool_target = pose([-9., 17., 21.], [.01, .02, .08])
    rows = []
    for i in range(COUNT):
        base_tool = pose([8 * (i % 3), -9 * (i // 3 % 3), 6 * (i // 9)], [.2, .02 * i, .2])
        camera_target = np.linalg.inv(base_camera) @ base_tool @ tool_target
        rows.append(dict(T_base_tool=base_tool, T_camera_target=camera_target))
    result = solve(rows)
    np.testing.assert_allclose(result["T_base_camera"], base_camera, atol=1e-9)
    np.testing.assert_allclose(result["T_camera_base"], np.linalg.inv(base_camera), atol=1e-9)
    np.testing.assert_allclose(result["T_tool_target_mean"], tool_target, atol=1e-9)
    with pytest.raises(ValueError, match="18"):
        solve(rows[:-1])
    for i, row in enumerate(rows):
        row["T_base_tool"] = pose([0., 0., 2. * i], [.2, .02 * i, .2])
    with pytest.raises(ValueError, match="旋转不足"):
        solve(rows)


def test_fixed_board_calibrates_wrist_and_recovers_fixed_main_extrinsics():
    settings = {"board": {"squares": [7, 5], "square_length_m": .026957,
                          "marker_length_m": .0194, "dictionary": "DICT_4X4_50"}}
    base_target = pose([13., -6., 18.], [.36, .18, .055])
    main_target = pose([13., 3., -8.], [-.07, -.08, .58])
    tool_wrist = pose([10., -12., 23.], [.032, -.018, .04])
    wrist_home_target = pose([3., -4., 7.], [-.08, -.065, .44])
    home = base_target @ np.linalg.inv(wrist_home_target) @ np.linalg.inv(tool_wrist)
    camera_matrix = np.array([[585., 0., 472.], [0., 580., 298.], [0., 0., 1.]])
    dist = np.array([-.09, .04, .003, -.002, -.01])
    board_points = make_board(settings["board"]).getChessboardCorners()
    samples = []
    settings["main_reference"] = {"T_camera_target": main_target.tolist(), "reprojection_rms_px": .2}
    for index in range(COUNT):
        rpy = [-12. + 12. * (index % 3), -10. + 10. * (index // 3 % 3), -11. + 22. * (index // 9)]
        base_tool = home @ pose(rpy, [.002 * rpy[0], .002 * rpy[1], .002 * rpy[2]])
        wrist_target = np.linalg.inv(base_tool @ tool_wrist) @ base_target
        rvec = cv2.Rodrigues(wrist_target[:3, :3])[0]
        corners, _ = cv2.projectPoints(board_points, rvec, wrist_target[:3, 3], camera_matrix, dist)
        samples.append({"camera_frame": WRIST_CAMERA_FRAME, "image_size": [960, 600],
                        "corner_ids": list(range(len(board_points))), "corners_px": corners.reshape(-1, 2).tolist(),
                        "T_base_tool": base_tool.tolist()})

    result = solve_fixed_board(samples, settings)
    np.testing.assert_allclose(result["wrist_intrinsics"]["camera_matrix"], camera_matrix, atol=.005)
    np.testing.assert_allclose(result["T_tool_wrist_camera"], tool_wrist, atol=2e-5)
    np.testing.assert_allclose(result["T_base_target"], base_target, atol=2e-5)
    expected = base_target @ np.linalg.inv(main_target)
    np.testing.assert_allclose(result["T_base_camera"], expected, atol=2e-5)
    np.testing.assert_allclose(result["T_camera_base"], np.linalg.inv(expected), atol=2e-5)


def test_capture_uses_fresh_encoder_and_wrist_image_for_each_pose(tmp_path):
    settings = {"image_size": [640, 480], "camera_matrix": [[630., 0., 320.], [0., 630., 240.], [0., 0., 1.]],
                "dist_coeffs": [0.] * 5, "board": {"squares": [7, 5], "square_length_m": .025,
                "marker_length_m": .017, "dictionary": "DICT_4X4_50"}}
    main = CharucoTarget(settings)
    wrist = WristCharucoTarget(main.board)
    board_image = main.board.generateImage((700, 500))
    board_corners = np.array([[0., 0., 0.], [.175, 0., 0.], [.175, .125, 0.], [0., .125, 0.]])
    wrist_matrix = np.array([[610., 0., 480.], [0., 615., 300.], [0., 0., 1.]])
    base_target = pose([11., -28., 27.], [.24, .17, .07])
    tool_wrist = pose([2., -5., 12.], [.023, -.01, .04])
    main_target = pose([6., -9., 4.], [-.08, -.06, .52])
    base_camera = base_target @ np.linalg.inv(main_target)
    home = base_target @ np.linalg.inv(pose([4., 2., -3.], [-.07, -.06, .4])) @ np.linalg.inv(tool_wrist)
    start = np.array([.1, -.5, 0., .6, 0., 0., 0., .2])

    def base_tool(q):
        angles = np.rad2deg(q[4:7])
        return home @ pose(angles, [0., .04 * q[4], .04 * q[5]])

    def fk(q):
        matrix = base_tool(q)
        quat = Rotation.from_matrix(matrix[:3, :3]).as_quat()
        return np.r_[matrix[:3, 3], quat[3], quat[:3]]

    def image(camera_target, camera_matrix, size):
        rvec = cv2.Rodrigues(camera_target[:3, :3])[0]
        corners, _ = cv2.projectPoints(board_corners, rvec, camera_target[:3, 3], camera_matrix, np.zeros(5))
        homography = cv2.getPerspectiveTransform(
            np.float32([[-.5, -.5], [699.5, -.5], [699.5, 499.5], [-.5, 499.5]]),
            corners.reshape(4, 2).astype(np.float32),
        )
        frame = cv2.warpPerspective(board_image, homography, size, borderValue=255)
        return cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 100])[1].tobytes()

    settings["main_reference"] = main.observe(image(main_target, main.camera_matrix, main.size))
    assert settings["main_reference"]["marker_corner_count"] > 0
    (tmp_path / "config.json").write_text(json.dumps(settings), encoding="utf-8")
    published = []
    capture = Capture(wrist, tmp_path, 8., fk, lambda q, meta: published.append((q, meta)))
    capture.begin("epoch", start, target_limits())
    stamp = 1_000_000_000
    for i, goal in enumerate(capture.poses):
        measured = np.r_[goal, start[7]]
        measured[5] += .005
        wrist_target = np.linalg.inv(base_tool(measured) @ tool_wrist) @ base_target
        jpeg = image(wrist_target, wrist_matrix, (960, 600))
        capture.frame = stamp, jpeg
        capture.tick(stamp, stamp)
        assert capture.index == i  # no fresh feedback or dispatch acknowledgement yet
        capture.ack = goal
        for _ in range(7):
            stamp += 80_000_000
            capture.feedback(measured, stamp, stamp)
            capture.frame = stamp - 100_000_000, jpeg
            capture.tick(stamp, stamp)
        assert capture.index == i  # these frames precede the end of the stationary interval
        capture.frame = stamp, jpeg
        capture.tick(stamp, stamp)
        assert capture.index == i + 1
        stamp += 80_000_000

    assert not capture.active
    assert published[-1][0] is None and published[-1][1]["vr_hold"] is True
    for command, meta in published[:-1]:
        assert command.shape == (8,) and command[7] == start[7]
        assert meta["start_epoch"] == "epoch" and meta["vr_speed_percent"] == 10
    samples = [json.loads(line) for line in (tmp_path / SAMPLES).read_text(encoding="utf-8").splitlines()]
    assert len(samples) == len(list(tmp_path.glob("sample_*.jpg"))) == COUNT
    assert all(s["camera_frame"] == WRIST_CAMERA_FRAME for s in samples)
    np.testing.assert_allclose(samples[-1]["T_base_tool"], base_tool(measured), atol=1e-9)
    result = json.loads((tmp_path / "extrinsics.json").read_text(encoding="utf-8"))
    recovered = np.array(result["T_base_camera"])
    assert np.linalg.norm(recovered[:3, 3] - base_camera[:3, 3]) < .008
    rotation_error = Rotation.from_matrix(recovered[:3, :3].T @ base_camera[:3, :3]).magnitude()
    assert np.rad2deg(rotation_error) < 1.
