"""Inspect installed depth tooling and sysfs identity; do not open cameras."""
import importlib.util
import json
from pathlib import Path
import sys

result = dict(python=sys.version.split()[0], camera_stream_started=False,
              can_opened=False, inference_requested=False,
              modules={}, intel_usb_devices=[], realsense_ros_packages=[])
for name in ('pyrealsense2', 'cv2', 'rclpy'):
    spec = importlib.util.find_spec(name)
    result['modules'][name] = None if spec is None else spec.origin
for device in Path('/sys/bus/usb/devices').iterdir():
    vendor = device / 'idVendor'
    if vendor.exists() and vendor.read_text().strip() == '8086':
        result['intel_usb_devices'].append({name: (device / name).read_text().strip()
            for name in ('idVendor', 'idProduct', 'product', 'manufacturer') if (device / name).exists()})
result['realsense_ros_packages'] = [str(path) for path in Path('/opt/ros').glob('*/share/*realsense*')]
print(json.dumps(result))
