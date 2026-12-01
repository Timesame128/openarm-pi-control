"""Derive a read-only observation/inference entry; preserve original scripts."""
from pathlib import Path
import difflib

HERE=Path(__file__).resolve().parent
ROOT=HERE.parent
source=(ROOT/'pi_left_joint_calibration_20261020/shadow_official.py').read_text()
s=source


def replace(old,new):
    global s
    if s.count(old)!=1:raise ValueError('Source anchor changed: '+old[:80])
    s=s.replace(old,new)


replace('from calibration import TASK, ROOT','from calibration import ROOT\nTASK = Path(__file__).resolve().parent')
replace('from local_aperture import LocalApertureCurve', '''from registered_calibration import RegisteredCalibration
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
''')
replace("parser.add_argument('--measurements', type=Path, nargs='+', required=True)",
        "parser.add_argument('--gripper-profile', type=Path, default=TASK/'gripper_fullstroke.json')")
replace("default=Path(__file__).with_name('official_joint_calibration.json')", "default=TASK/'task_tool_gripper_calibration.json'")
s=s.replace('--diagnostic-unverified-frames','--diagnostic-coarse-registration').replace('args.diagnostic_unverified_frames','args.diagnostic_coarse_registration')
replace("parser.error('The frame/zero calibration is still pending; explicit diagnostic flag is required')", "parser.error('Ruler precision and checkpoint environment version remain unverified; use the explicit diagnostic flag')")
s=s.replace("'local_shadow_runs'","'registered_shadow_runs'").replace('read_only_local_gripper_state_diagnostic','read_only_registered_fullstroke_state_diagnostic')
replace('records = [json.loads(path.read_text()) for path in args.measurements]\n        curve = LocalApertureCurve(records)', 'curve = RegisteredCurve(args.gripper_profile)')
replace("curve_report['source_files'] = [str(p.resolve()) for p in args.measurements]", "curve_report['source_profile'] = str(args.gripper_profile.resolve())")
replace('calibration = Calibration(calibration_data, diagnostic=True)', 'calibration = RegisteredCalibration(args.calibration, diagnostic=True)')
replace("calibration.pending = [item for item in calibration.pending if item != 'measured_gripper_aperture']\n        calibration.pending += ['full_stroke_gripper_endpoints']\n        if curve.issues: calibration.pending += ['local_gripper_measurement_quality']", "# RegisteredCalibration retains explicit precision and deployment checks.")
replace("str(TASK / 'capture_local_readonly.py')", "str(ROOT / 'pi_left_calibration_20261019/capture_local_readonly.py')")
s=s.replace('MEASURED_LOCAL_APERTURE_HALF_WIDTH_PROXY_NOT_ACTUAL_PANDA_ENCODERS', 'MEASURED_FULL_USABLE_STROKE_FRACTION_PROXY')
replace("result['checks']['no_gripper_zero_placeholder'] = all(r['model_state'][6] > 0 and r['model_state'][7] < 0 for r in requests)", "result['checks']['fullstroke_proxy_with_valid_bounds'] = all(0 <= r['model_state'][6] <= .04 and abs(r['model_state'][6]+r['model_state'][7]) < 1e-9 for r in requests)")
with (HERE/'shadow_registered.py').open('x') as f:f.write(s)
with (HERE/'provenance/registered_entry.diff').open('x') as f:f.write(''.join(difflib.unified_diff(source.splitlines(True),s.splitlines(True),fromfile='official_joint_readonly_entry',tofile='registered_fullstroke_readonly_entry')))
with (HERE/'run_registered_shadow.sh').open('x') as f:f.write('''#!/usr/bin/env bash
set -eo pipefail
task_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source /home/timesame/ros2_ws/install/setup.bash
export PYTHONDONTWRITEBYTECODE=1
exec /usr/bin/python3 "$task_dir/shadow_registered.py" --diagnostic-coarse-registration "$@"
''')
print('Read-only registered shadow entry generated; no inference or hardware commands run.')
