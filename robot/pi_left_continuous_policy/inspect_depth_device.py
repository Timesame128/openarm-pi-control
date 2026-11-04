"""Read D436 factory capabilities using isolated SDK; no stream or motor I/O."""
import argparse
import hashlib
import importlib.metadata
import json
from pathlib import Path
import sys
import traceback
from encode_only import forbid_hardware_io
from observations import sha256

SDK = Path(__file__).parent / 'vendor/realsense_2_57_7_10387'


def inspect(output):
    output = Path(output); output.mkdir(parents=True, exist_ok=False)
    result = dict(passed=False, hardware_control=False, can_opened=False,
                  camera_stream_started=False, firmware_or_options_changed=False,
                  sdk_directory=str(SDK), error=None, devices=[])
    try:
        with forbid_hardware_io() as attempts:
            sys.path.insert(0, str(SDK))
            import pyrealsense2 as rs
            ctx = rs.context()
            for device in ctx.query_devices():
                item = dict(name=device.get_info(rs.camera_info.name),
                    firmware=device.get_info(rs.camera_info.firmware_version),
                    product_id=device.get_info(rs.camera_info.product_id),
                    usb_type=device.get_info(rs.camera_info.usb_type_descriptor), sensors=[])
                serial = device.get_info(rs.camera_info.serial_number)
                item['serial_sha256'] = hashlib.sha256(serial.encode()).hexdigest()
                for sensor in device.query_sensors():
                    s = dict(name=sensor.get_info(rs.camera_info.name), profiles=[])
                    if sensor.is_depth_sensor(): s['depth_scale_m_per_unit'] = sensor.as_depth_sensor().get_depth_scale()
                    for p in sensor.get_stream_profiles():
                        profile = dict(stream=str(p.stream_type()), format=str(p.format()), fps=p.fps(), index=p.stream_index())
                        if p.is_video_stream_profile():
                            video = p.as_video_stream_profile(); intr = video.get_intrinsics()
                            profile.update(width=video.width(), height=video.height(),
                                intrinsics=dict(width=intr.width, height=intr.height, fx=intr.fx, fy=intr.fy,
                                    ppx=intr.ppx, ppy=intr.ppy, model=str(intr.model), coeffs=list(intr.coeffs)))
                        s['profiles'].append(profile)
                    item['sensors'].append(s)
                result['devices'].append(item)
            result.update(passed=len(result['devices']) == 1 and '436' in result['devices'][0]['name'],
                          hardware_io_attempts=attempts,
                          sdk_version=importlib.metadata.version('pyrealsense2'),
                          sdk_files_sha256={str(p.relative_to(SDK)):sha256(p) for p in SDK.rglob('*.so')})
    except Exception as exc: result.update(error=repr(exc), traceback=traceback.format_exc())
    with (output / 'summary.json').open('x') as f: json.dump(result, f, indent=2)
    brief = {k:v for k,v in result.items() if k != 'devices'}
    brief['devices'] = [dict(name=d['name'], firmware=d['firmware'], usb_type=d['usb_type'],
        sensors=[dict(name=s['name'], profiles=len(s['profiles']), depth_scale=s.get('depth_scale_m_per_unit')) for s in d['sensors']]) for d in result['devices']]
    print(json.dumps(brief)); return result


if __name__ == '__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--output',required=True)
    args=parser.parse_args();r=inspect(args.output);raise SystemExit(0 if r['passed'] else 1)
