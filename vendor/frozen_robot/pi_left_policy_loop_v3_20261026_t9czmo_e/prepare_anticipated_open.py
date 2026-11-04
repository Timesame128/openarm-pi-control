"""CPU review fixture with an anticipated gripper opening, never a live plan."""
import argparse,json,subprocess,sys
from pathlib import Path
import numpy as np

def main():
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True)
    p.add_argument('--snapshot',type=Path,required=True);p.add_argument('--plan-run',type=Path,required=True)
    p.add_argument('--return-reference',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    sys.path.insert(0,str(a.root));sys.path.insert(0,str(a.root/'pi_left_offline_adapter_20261021_v2'))
    from deployment_geometry import geometry
    from scene import continuous_margin_certificate
    from deployment_geometry import reviewed_path
    actual=json.loads(a.snapshot.read_text());reference=json.loads(a.return_reference.read_text())
    if actual['motor_status_codes']!=[0]*8:raise ValueError('Expected all left motors disabled')
    a.output.mkdir(exist_ok=False);(a.output/'actual_disabled_snapshot.json').write_text(json.dumps(actual,indent=2))
    expected=json.loads(json.dumps(actual));expected['qpos_rad'][7]=reference['home_raw'][7]
    expected['source']='CPU fixture: anticipated full opening, not a measured future pose'
    (a.output/'anticipated_open_snapshot.json').write_text(json.dumps(expected,indent=2))
    g=geometry(a.root,a.plan_run,official_finger_geometry=True)
    positions=np.linspace(actual['qpos_rad'],expected['qpos_rad'],129);limits=reviewed_path([positions[0],positions[0]])[1]
    reports=[g.collision(g.calibration.arm_q(q),q[7],limits) for q in positions]
    minima=dict(self_distance_m=min(r['self_minimum_distance_m'] for r in reports),
        pedestal_distance_m=min(r['pedestal_minimum_distance_m'] for r in reports),
        table_height_m=min(r['table_minimum_height_m'] for r in reports),
        right_reserved_distance_m=min(r['right_reserved_halfspace_clearance_m'] for r in reports))
    continuous=continuous_margin_certificate(positions,minima,limits,g.maximum_point_lever_arm())
    assert all(r['passed'] for r in reports) and continuous['passed']
    subprocess.run([sys.executable,str(Path(__file__).with_name('prepare_deployment.py')),'--root',str(a.root),
        '--plan-run',str(a.plan_run),'--snapshot',str(a.output/'anticipated_open_snapshot.json'),
        '--return-reference',str(a.return_reference),'--output',str(a.output/'preparation'),
        '--actuator-profile','supervised_j4_3p5nm_v1','--maximum-policy-steps','3'],check=True)
    summary=dict(passed=True,hardware_control=False,can_socket_opened=False,actions_executed=0,
        actual_gripper_rad=actual['qpos_rad'][7],anticipated_open_rad=expected['qpos_rad'][7],opening_geometry=continuous,
        scope='Anticipated-opening CPU fixture. After approved opening, take fresh disabled feedback and generate/qualify a new execution plan.')
    (a.output/'summary.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary),flush=True)

if __name__=='__main__':main()
