"""Real read-only capture -> provisional FK state -> checkpoint -> bounded IK.

Output is an analysis artifact, never a ROS2 trajectory command. Unknown frame /
finger calibration is explicitly labeled and blocks execution eligibility.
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
from adapter import Calibration, LeftArmModel, analyze_chunk

TASK = Path(__file__).resolve().parent
ROOT = TASK.parent


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--capture-dir', type=Path)
    parser.add_argument('--calibration', type=Path, default=TASK / 'calibration.template.json')
    parser.add_argument('--diagnostic-frame-and-gripper', action='store_true')
    parser.add_argument('--endpoint', default='ws://127.0.0.1:18800')
    parser.add_argument('--prompt', default='pick up the object')
    args = parser.parse_args()
    run = TASK / 'runs' / (time.strftime('%Y%m%dT%H%M%SZ', time.gmtime()) + '_' + uuid.uuid4().hex[:8])
    run.mkdir(parents=True, exist_ok=False)
    result = {'passed': False, 'validation_scope': 'read_only_shadow_pipeline',
              'hardware_control': False, 'execution_eligible': False, 'actions_executed': 0,
              'error': None, 'checks': {}, 'run_dir': str(run)}
    try:
        calibration_data = json.loads(args.calibration.read_text())
        calibration = Calibration(calibration_data, diagnostic=args.diagnostic_frame_and_gripper)
        model = LeftArmModel.load()
        result['pending_calibrations'] = calibration.pending
        result['urdf_sha256'] = model.urdf_sha256
        (run / 'calibration_used.json').write_text(json.dumps(calibration_data, indent=2))
        capture_dir = args.capture_dir
        if capture_dir is None:
            proc = subprocess.run(['bash', str(ROOT / 'ros2_single_arm_20261019/run_real_readonly.sh')],
                                  capture_output=True, text=True, timeout=45)
            (run / 'capture_stdout.log').write_text(proc.stdout)
            (run / 'capture_stderr.log').write_text(proc.stderr)
            if proc.returncode != 0: raise RuntimeError('Read-only camera/CAN capture failed; see capture logs')
            capture_dir = Path(json.loads(proc.stdout)['run_dir'])
        result['capture_dir'] = str(capture_dir)
        summary = json.loads((capture_dir / 'summary.json').read_text())
        if (summary['passed'] is not True or summary['motor_commands_enabled'] is not False
                or summary['checks']['all_motors_report_disabled'] is not True):
            raise ValueError('Read-only capture or disabled motor audit failed')
        result['checks']['read_only_capture_passed'] = True
        records = [json.loads(line) for line in (capture_dir / 'observations.jsonl').read_text().splitlines()]
        if len(records) < 3: raise ValueError('Need three real dual-view observations')
        requests = []
        for record in records[-3:]:
            if (record['schema'] != 'openarm_left_real_readonly_v1' or record['hardware_control'] is not False
                    or record['joint_order'] != [f'motor_{i}' for i in range(1, 9)]):
                raise ValueError('Unexpected observation identity or motor order')
            state, info = calibration.state(model, record['state'])
            requests.append({'observation': record, 'model_state': state.tolist(), 'state_metadata': info})
        request_path = run / 'requests.json'
        request_path.write_text(json.dumps({'capture_dir': str(capture_dir), 'prompt': args.prompt,
                                          'requests': requests}, indent=2))
        result['checks']['fk_states_finite'] = all(np.isfinite(r['model_state']).all() for r in requests)
        clean = os.environ.copy()
        for name in ('PYTHONPATH', 'PYTHONHOME', 'VIRTUAL_ENV'): clean.pop(name, None)
        proc = subprocess.run([str(ROOT / 'pi_checkpoint_bridge_20261019/.venv/bin/python'),
                               str(TASK / 'infer_request.py'), '--requests', str(request_path),
                               '--endpoint', args.endpoint], env=clean, capture_output=True, text=True, timeout=300)
        (run / 'inference_stdout.log').write_text(proc.stdout)
        (run / 'inference_stderr.log').write_text(proc.stderr)
        inference = json.loads((run / 'inference.json').read_text())
        if proc.returncode != 0 or inference['passed'] is not True:
            raise RuntimeError(f'Checkpoint inference failed: {inference.get("error")}')
        result['inference'] = inference
        result['checks']['real_checkpoint_three_roundtrips'] = len(inference['requests']) == 3
        analyses = []
        for i, request in enumerate(requests):
            analysis = analyze_chunk(model, calibration, request['observation']['state'],
                                     np.load(run / f'actions_{i}.npy', allow_pickle=False))
            (run / f'analysis_{i}.json').write_text(json.dumps(analysis, indent=2))
            analyses.append(analysis)
        result['checks']['all_thirty_actions_analyzed'] = sum(len(a['steps']) for a in analyses) == 30
        result['checks']['rejected_chunks_expose_no_trajectory_prefix'] = all(
            a['all_steps_kinematically_accepted'] or not a['candidate_motor_rad'] for a in analyses)
        result['checks']['no_execution_contract_produced'] = all(a['execution_eligible'] is False for a in analyses)
        result['kinematically_accepted_chunks'] = sum(a['all_steps_kinematically_accepted'] for a in analyses)
        result['kinematically_rejected_chunks'] = len(analyses) - result['kinematically_accepted_chunks']
        result['model_state_first'] = requests[0]['model_state']
        result['state_metadata_first'] = requests[0]['state_metadata']
        result['anchor_jacobian_singular_values'] = analyses[0]['jacobian_singular_values']
        result['passed'] = all(result['checks'].values())
    except Exception as error:
        result['error'] = repr(error)
    (run / 'summary.json').write_text(json.dumps(result, indent=2))
    print(json.dumps({'passed': result['passed'], 'summary': str(run / 'summary.json'),
                      'error': result['error'], 'actions_executed': 0,
                      'execution_eligible': False,
                      'pending_calibrations': result.get('pending_calibrations'),
                      'kinematically_accepted_chunks': result.get('kinematically_accepted_chunks'),
                      'kinematically_rejected_chunks': result.get('kinematically_rejected_chunks')}), flush=True)
    return 0 if result['passed'] else 1


if __name__ == '__main__': raise SystemExit(main())
