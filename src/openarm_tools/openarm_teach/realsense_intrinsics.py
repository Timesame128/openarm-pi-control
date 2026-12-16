"""Read the factory calibration for a V4L2 RealSense RGB stream."""

from pathlib import Path

import numpy as np


RGB_INTRINSICS_METADATA = "rgb_intrinsics"


def _sdk():
    try:
        import pyrealsense2 as rs
    except ImportError as exc:
        raise RuntimeError("读取主相机出厂内参需要在现场 Python 环境安装 pyrealsense2") from exc
    return rs


def read_factory_rgb_intrinsics(device, size, fps, sys_video=Path("/sys/class/video4linux")):
    """Query the selected device and color profile without opening an SDK stream."""
    rs = _sdk()
    video_device = Path(device).resolve()
    interface = (sys_video / video_device.name / "device").resolve(strict=True)
    usb_device = next((path for path in (interface, *interface.parents) if (path / "idVendor").is_file()), None)
    if usb_device is None:
        raise RuntimeError(f"找不到 {video_device} 对应的 USB 设备")

    context = rs.context()
    devices = list(context.query_devices())
    port = rs.camera_info.physical_port
    serial = rs.camera_info.serial_number
    # The SDK reports the depth interface's sysfs path. RGB is on the same USB device.
    matches = [camera for camera in devices if camera.supports(port)
               and Path(camera.get_info(port)).is_relative_to(usb_device)]
    usb_serial_file = usb_device / "serial"
    if not matches and usb_serial_file.is_file():
        usb_serial = usb_serial_file.read_text().strip()
        matches = [camera for camera in devices if usb_serial and camera.supports(serial)
                   and camera.get_info(serial) == usb_serial]
    if len(matches) != 1:
        raise RuntimeError(f"RealSense SDK 无法唯一匹配 {video_device}")
    camera, = matches

    for stream in camera.first_color_sensor().get_stream_profiles():
        if (stream.stream_type(), stream.format(), stream.fps()) != (rs.stream.color, rs.format.yuyv, fps):
            continue
        profile = stream.as_video_stream_profile()
        if (profile.width(), profile.height()) != size:
            continue
        intrinsics = profile.get_intrinsics()
        return {
            "image_size": [intrinsics.width, intrinsics.height],
            "camera_matrix": [[intrinsics.fx, 0., intrinsics.ppx], [0., intrinsics.fy, intrinsics.ppy], [0., 0., 1.]],
            "dist_coeffs": list(intrinsics.coeffs),
            "intrinsics_source": {
                "provider": "realsense_sdk", "serial": camera.get_info(serial), "video_device": str(video_device),
                "stream": "color", "fourcc": "YUYV", "fps": fps, "distortion_model": intrinsics.model.name,
            },
        }
    raise RuntimeError(f"RealSense RGB 无 {size[0]}×{size[1]}／{fps} fps YUYV 内参")


def rectification_map(size, matrix, coeffs, model):
    """Map rectified pixels to raw pixels using the firmware's projection model."""
    rs = _sdk()
    intrinsics = rs.intrinsics()
    intrinsics.width, intrinsics.height = size
    intrinsics.fx, intrinsics.fy = float(matrix[0, 0]), float(matrix[1, 1])
    intrinsics.ppx, intrinsics.ppy = float(matrix[0, 2]), float(matrix[1, 2])
    intrinsics.model = getattr(rs.distortion, model)
    intrinsics.coeffs = coeffs.tolist()
    width, height = size
    xs = (np.arange(width) - intrinsics.ppx) / intrinsics.fx
    ys = (np.arange(height) - intrinsics.ppy) / intrinsics.fy
    pixels = [rs.rs2_project_point_to_pixel(intrinsics, [x, y, 1.]) for y in ys for x in xs]
    mapping = np.asarray(pixels, dtype=np.float32).reshape(height, width, 2)
    if not np.isfinite(mapping).all():
        raise ValueError("主相机出厂畸变参数产生了无效的像素映射")
    return mapping
