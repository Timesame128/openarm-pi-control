"""Real recorded camera frames -> AutoDL checkpoint; explicit diagnostic state.

No motor, ROS2 action or controller API is imported. Predictions are saved only.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import time
import urllib.request
import uuid

import numpy as np
from PIL import Image
from openpi_client import msgpack_numpy
from websockets.sync.client import connect


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--capture-dir', type=Path, required=True)
    parser.add_argument('--endpoint', default='ws://127.0.0.1:18800')
    parser.add_argument('--diagnostic-zero-state', action='store_true',
                        help='Explicitly use a zero LIBERO pose/finger diagnostic state; not the robot state')
    parser.add_argument('--prompt', default='pick up the object')
    parser.add_argument('--count', type=int, default=3)
    args = parser.parse_args()
    if not args.diagnostic_zero_state:
        parser.error('A calibrated LIBERO state adapter is not available; explicit --diagnostic-zero-state is required')
    if not 1 <= args.count <= 10: parser.error('count must be 1..10')
    run = Path(__file__).resolve().parent / 'runs' / (time.strftime('%Y%m%dT%H%M%SZ', time.gmtime()) + '_' + uuid.uuid4().hex[:8])
    run.mkdir(parents=True, exist_ok=False)
    result = {'passed': False, 'motor_control': False, 'actions_executed': 0,
              'real_camera_images': True, 'real_robot_state_saved': True,
              'model_state_source': 'EXPLICIT_ZERO_LIBERO_DIAGNOSTIC_NOT_ROBOT_STATE',
              'state_adapter_verified': False, 'action_adapter_verified': False,
              'checkpoint': '/root/autodl-tmp/openpi/checkpoints/fullft-seed42/299999',
              'config': 'pi05_libero_all40_full', 'endpoint': args.endpoint,
              'capture_dir': str(args.capture_dir), 'requests': []}
    try:
        summary = json.loads((args.capture_dir / 'summary.json').read_text())
        if summary['passed'] is not True or summary['motor_commands_enabled'] is not False:
            raise ValueError('Capture did not pass the real CAN/ROS2/camera read-only checks')
        if summary['checks']['all_motors_report_disabled'] is not True:
            raise ValueError('Capture did not confirm all motors disabled')
        records = [json.loads(line) for line in (args.capture_dir / 'observations.jsonl').read_text().splitlines()]
        if len(records) < args.count: raise ValueError('Not enough distinct real camera observations')
        selected = records[-args.count:]
        for name in ('NO_PROXY', 'no_proxy'): os.environ[name] = '127.0.0.1,localhost'
        health_url = args.endpoint.replace('ws://', 'http://', 1) + '/healthz'
        if urllib.request.urlopen(health_url, timeout=10).read().strip() != b'OK':
            raise RuntimeError('Unexpected server health response')
        packer = msgpack_numpy.Packer()
        with connect(args.endpoint, compression=None, max_size=8_000_000, proxy=None,
                     ping_interval=None, open_timeout=15) as connection:
            metadata = msgpack_numpy.unpackb(connection.recv(timeout=15))
            result['server_metadata'] = metadata
            for index, record in enumerate(selected):
                if record['schema'] != 'openarm_left_real_readonly_v1' or record['hardware_control'] is not False:
                    raise ValueError('Not a real read-only observation record')
                raw = np.asarray(record['state'], dtype=np.float32)
                if raw.shape != (8,) or not np.isfinite(raw).all(): raise ValueError('Invalid recorded real motor feedback')
                images, hashes = {}, {}
                for view in ('main', 'left_wrist'):
                    path = (args.capture_dir / record['images'][view]['jpeg_file']).resolve()
                    if args.capture_dir.resolve() not in path.parents: raise ValueError('Image path escapes capture directory')
                    hashes[view] = hashlib.sha256(path.read_bytes()).hexdigest()
                    with Image.open(path) as image: images[view] = np.asarray(image.convert('RGB'), dtype=np.uint8)
                    if images[view].shape != (224, 224, 3): raise ValueError('Unexpected image dimensions')
                state = np.zeros(8, dtype=np.float32)
                observation = {'observation/image': images['main'], 'observation/wrist_image': images['left_wrist'],
                               'observation/state': state, 'prompt': args.prompt}
                np.savez_compressed(run / f'input_{index}.npz', main_rgb=images['main'], wrist_rgb=images['left_wrist'],
                                    model_diagnostic_state=state, raw_robot_motor_rad=raw)
                start = time.perf_counter()
                connection.send(packer.pack(observation))
                response = connection.recv(timeout=90)
                if isinstance(response, str): raise RuntimeError(response)
                reply = msgpack_numpy.unpackb(response)
                actions = np.asarray(reply['actions'])
                elapsed_ms = (time.perf_counter() - start) * 1000
                if actions.shape != (10, 7) or not np.isfinite(actions).all():
                    raise ValueError('Model did not return finite 10x7 LIBERO actions')
                np.save(run / f'predicted_actions_{index}.npy', actions, allow_pickle=False)
                result['requests'].append({
                    'shape': list(actions.shape), 'finite': True, 'roundtrip_ms': elapsed_ms,
                    'server_timing': reply.get('server_timing', {}), 'input_jpeg_sha256': hashes,
                    'raw_motor_rad': raw.tolist(), 'model_diagnostic_state': state.tolist(),
                    'capture_age_ms_at_response': (time.time_ns() - record['state_timestamp_ns']) / 1e6,
                    'min': float(actions.min()), 'max': float(actions.max())})
                print(f'REAL_IMAGE_INFERENCE_{index + 1}_PASS shape=10x7 wall_ms={elapsed_ms:.1f} actions_executed=0', flush=True)
        result['passed'] = len(result['requests']) == args.count
    except Exception as error: result['error'] = repr(error)
    (run / 'summary.json').write_text(json.dumps(result, indent=2))
    print(json.dumps({'passed': result['passed'], 'summary': str(run / 'summary.json'),
                      'error': result.get('error'), 'model_state_source': result['model_state_source'],
                      'actions_executed': 0}), flush=True)
    return 0 if result['passed'] else 1


if __name__ == '__main__': raise SystemExit(main())
