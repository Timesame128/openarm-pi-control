"""Transport client for prepared shadow requests. No robot or ROS imports."""
import argparse
import hashlib
import json
from pathlib import Path
import time

import numpy as np
from PIL import Image
from openpi_client import msgpack_numpy
from websockets.sync.client import connect


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--requests', type=Path, required=True)
    parser.add_argument('--endpoint', default='ws://127.0.0.1:18800')
    args = parser.parse_args()
    run = args.requests.parent
    payload = json.loads(args.requests.read_text())
    capture = Path(payload['capture_dir']).resolve()
    summary = {'passed': False, 'requests': [], 'actions_executed': 0, 'error': None}
    try:
        packer = msgpack_numpy.Packer()
        with connect(args.endpoint, compression=None, max_size=8_000_000, proxy=None,
                     ping_interval=None, open_timeout=15) as connection:
            summary['server_metadata'] = msgpack_numpy.unpackb(connection.recv(timeout=15))
            for i, request in enumerate(payload['requests']):
                images, hashes = {}, {}
                for view in ('main', 'left_wrist'):
                    path = (capture / request['observation']['images'][view]['jpeg_file']).resolve()
                    if capture not in path.parents: raise ValueError('Image escaped capture directory')
                    hashes[view] = hashlib.sha256(path.read_bytes()).hexdigest()
                    with Image.open(path) as image: images[view] = np.asarray(image.convert('RGB'), dtype=np.uint8)
                    if images[view].shape != (224, 224, 3): raise ValueError('Unexpected image dimensions')
                state = np.asarray(request['model_state'], dtype=np.float32)
                if state.shape != (8,) or not np.isfinite(state).all(): raise ValueError('Invalid state')
                element = {'observation/state': state, 'observation/image': images['main'],
                           'observation/wrist_image': images['left_wrist'], 'prompt': payload['prompt']}
                np.savez_compressed(run / f'input_{i}.npz', model_state=state,
                                    raw_motor_rad=request['observation']['state'],
                                    main_rgb=images['main'], wrist_rgb=images['left_wrist'])
                start = time.perf_counter()
                connection.send(packer.pack(element))
                response = connection.recv(timeout=90)
                if isinstance(response, str): raise RuntimeError(response)
                reply = msgpack_numpy.unpackb(response)
                elapsed = (time.perf_counter() - start) * 1000
                actions = np.asarray(reply['actions'])
                if actions.shape != (10, 7) or not np.isfinite(actions).all():
                    raise ValueError('Expected finite 10x7 checkpoint actions')
                np.save(run / f'actions_{i}.npy', actions, allow_pickle=False)
                summary['requests'].append({'index': i, 'roundtrip_ms': elapsed, 'shape': [10, 7],
                                            'image_sha256': hashes, 'server_timing': reply.get('server_timing'),
                                            'capture_age_at_response_ms': (time.time_ns() - request['observation']['state_timestamp_ns']) / 1e6})
                print(f'CHECKPOINT_SHADOW_RESPONSE_{i + 1} wall_ms={elapsed:.1f} actions_executed=0', flush=True)
        summary['passed'] = bool(summary['requests']) and len(summary['requests']) == len(payload['requests'])
    except Exception as error:
        summary['error'] = repr(error)
    (run / 'inference.json').write_text(json.dumps(summary, indent=2))
    return 0 if summary['passed'] else 1


if __name__ == '__main__': raise SystemExit(main())
