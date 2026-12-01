"""Real cameras/FK + local measured aperture -> checkpoint; actions saved only."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import time
import uuid
import numpy as np

from pathlib import Path as _ProfilePath
import sys as _profile_sys
_profile_sys.path.insert(0, str(_ProfilePath(__file__).resolve().parent.parent / "pi_left_calibration_20261019"))

from calibration import ROOT
TASK = Path(__file__).resolve().parent
from adapter import Calibration, LeftArmModel, analyze_chunk
from registered_calibration import RegisteredCalibration
from gripper_mapping import FullStrokeMapping

class RegisteredCurve:
    def __init__(self,path):
        self.path=path
        self.data=json.loads(path.read_text())
        self.mapping=FullStrokeMapping(self.data)
        self.issues=['coarse_ruler_aperture_precision_unverified']
    def report(self): return self.data
    def width(self,q): return self.mapping.aperture(q)
    def virtual_panda_fingers(self,q): return self.mapping.fingers(q)
    def shadow_next_motor(self,q,action): return self.mapping.next_target(q,action)



def discover_camera_profiles():
    sys.path.insert(0, str(ROOT / 'ros2_multicam_20261019'))
    from camera_io import check_profile, load_profiles
    profiles = load_profiles()
    for view, template in profiles.items():
        matches = []
        for node in sorted(Path('/dev').glob('video[0-9]*')):
            candidate = dict(template, device=str(node))
            try:
                check_profile(candidate)
            except (OSError, ValueError, RuntimeError):
                continue
            stable = [p for p in Path('/dev/v4l/by-path').glob('*video-index0') if p.resolve() == node.resolve()]
            if len(stable) != 1: raise ValueError(f'No unique stable RGB path for {view}: {node}')
            matches.append(dict(template, device=str(stable[0])))
        if len(matches) != 1: raise ValueError(f'Expected one camera matching {view} identity and RGB profile, got {len(matches)}')
        profiles[view] = matches[0]
    if len({str(Path(p['device']).resolve()) for p in profiles.values()}) != 2:
        raise ValueError('Main and wrist must be different devices')
    return profiles


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--gripper-profile', type=Path, default=TASK/'gripper_fullstroke.json')
    parser.add_argument('--calibration', type=Path, default=TASK/'task_tool_gripper_calibration.json')
    parser.add_argument('--diagnostic-coarse-registration', action='store_true')
    parser.add_argument('--endpoint', default='ws://127.0.0.1:18800')
    args = parser.parse_args()
    if not args.diagnostic_coarse_registration:
        parser.error('Ruler precision and checkpoint environment version remain unverified; use the explicit diagnostic flag')
    run = TASK / 'registered_shadow_runs' / (time.strftime('%Y%m%dT%H%M%SZ', time.gmtime()) + '_' + uuid.uuid4().hex[:8])
    run.mkdir(parents=True, exist_ok=False)
    result = {'passed': False, 'scope': 'read_only_registered_fullstroke_state_diagnostic',
              'hardware_control': False, 'execution_eligible': False, 'actions_executed': 0,
              'error': None, 'checks': {}}
    try:
        curve = RegisteredCurve(args.gripper_profile)
        curve_report = curve.report()
        curve_report['source_profile'] = str(args.gripper_profile.resolve())
        (run / 'local_aperture_curve.json').write_text(json.dumps(curve_report, indent=2))
        original = ROOT / 'pi_left_adapter_20261019'
        calibration_data = json.loads(args.calibration.read_text())
        calibration = RegisteredCalibration(args.calibration, diagnostic=True)
        result['calibration_file'] = str(args.calibration.resolve())
        result['joint_calibration_basis'] = calibration_data.get('reuse_provenance', {})
        (run / 'calibration_used.json').write_text(json.dumps(calibration_data, indent=2))
        model = LeftArmModel.load()
        # RegisteredCalibration retains explicit precision and deployment checks.
        result['pending_calibrations'] = calibration.pending
        profiles_file = run / 'camera_profiles_used.json'
        profiles_file.write_text(json.dumps(discover_camera_profiles(), indent=2))
        capture_env = os.environ.copy()
        capture_env.update(ROS_DOMAIN_ID='78', ROS_LOCALHOST_ONLY='1')
        proc = subprocess.run(['flock', '-n', str(ROOT / 'left_arm_commissioning/can1-control.lock'),
                               '/usr/bin/python3', str(ROOT / 'pi_left_calibration_20261019/capture_local_readonly.py'),
                               '--with-cameras', '--camera-profiles', str(profiles_file)],
                              env=capture_env, capture_output=True, text=True, timeout=45)
        (run / 'capture_stdout.log').write_text(proc.stdout)
        (run / 'capture_stderr.log').write_text(proc.stderr)
        if proc.returncode: raise RuntimeError('Read-only camera/CAN capture failed')
        capture = Path(json.loads(proc.stdout)['run_dir'])
        audit = json.loads((capture / 'summary.json').read_text())
        if (audit['passed'] is not True or audit['motor_commands_enabled'] is not False
                or audit['checks']['all_motors_report_disabled'] is not True):
            raise ValueError('Read-only/disabled motor audit failed')
        result['capture_dir'] = str(capture)
        result['checks']['real_cameras_and_disabled_motor_audit_passed'] = True
        observations = [json.loads(line) for line in (capture / 'observations.jsonl').read_text().splitlines()]
        if len(observations) < 3: raise ValueError('Need three real dual-view observations')
        requests = []
        for observation in observations[-3:]:
            if (observation['schema'] != 'openarm_left_real_readonly_v1' or observation['hardware_control'] is not False
                    or observation['joint_order'] != [f'motor_{i}' for i in range(1, 9)]):
                raise ValueError('Unexpected observation identity')
            state, info = calibration.state(model, observation['state'])
            motor = observation['state'][7]
            state[6:] = curve.virtual_panda_fingers(motor)
            info.update(finger_source='MEASURED_FULL_USABLE_STROKE_FRACTION_PROXY',
                        estimated_aperture_m=curve.width(motor), measured_curve_quality_issues=curve.issues)
            requests.append({'observation': observation, 'model_state': state.tolist(), 'state_metadata': info})
        request_file = run / 'requests.json'
        request_file.write_text(json.dumps({'capture_dir': str(capture), 'prompt': 'pick up the object',
                                           'requests': requests}, indent=2))
        clean = os.environ.copy()
        for key in ('PYTHONPATH', 'PYTHONHOME', 'VIRTUAL_ENV'): clean.pop(key, None)
        proc = subprocess.run([str(ROOT / 'pi_checkpoint_bridge_20261019/.venv/bin/python'),
                               str(original / 'infer_request.py'), '--requests', str(request_file),
                               '--endpoint', args.endpoint], env=clean, capture_output=True, text=True, timeout=300)
        (run / 'inference_stdout.log').write_text(proc.stdout)
        (run / 'inference_stderr.log').write_text(proc.stderr)
        inference = json.loads((run / 'inference.json').read_text())
        if proc.returncode or inference['passed'] is not True: raise ValueError(inference.get('error'))
        result['inference'] = inference
        analyses = []
        for i, request in enumerate(requests):
            actions = np.load(run / f'actions_{i}.npy', allow_pickle=False)
            analysis = analyze_chunk(model, calibration, request['observation']['state'], actions)
            motor = request['observation']['state'][7]
            gripper_shadow = []
            for action in actions:
                proposal = curve.shadow_next_motor(motor, float(action[6]))
                gripper_shadow.append(proposal)
                motor = proposal['motor_rad']
            analysis['separate_local_gripper_proposals_not_executed'] = gripper_shadow
            (run / f'analysis_{i}.json').write_text(json.dumps(analysis, indent=2))
            analyses.append(analysis)
        result['checks']['three_finite_10x7_checkpoint_responses'] = len(inference['requests']) == 3
        result['checks']['thirty_actions_checked'] = sum(len(a['steps']) for a in analyses) == 30
        result['checks']['fullstroke_proxy_with_valid_bounds'] = all(0 <= r['model_state'][6] <= .04 and abs(r['model_state'][6]+r['model_state'][7]) < 1e-9 for r in requests)
        result['checks']['no_execution_contract_produced'] = all(a['execution_eligible'] is False for a in analyses)
        result['kinematically_accepted_chunks'] = sum(a['all_steps_kinematically_accepted'] for a in analyses)
        result['model_state_first'] = requests[0]['model_state']
        result['estimated_aperture_m_first'] = requests[0]['state_metadata']['estimated_aperture_m']
        result['passed'] = all(result['checks'].values())
    except Exception as error:
        result['error'] = repr(error)
    (run / 'summary.json').write_text(json.dumps(result, indent=2))
    print(json.dumps({'passed': result['passed'], 'summary': str(run / 'summary.json'),
                      'error': result['error'], 'actions_executed': 0, 'execution_eligible': False,
                      'estimated_aperture_m': result.get('estimated_aperture_m_first')}))
    return 0 if result['passed'] else 1


if __name__ == '__main__': raise SystemExit(main())
