"""Combine endpoint audits and operator measurements without precision claims."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import numpy as np

HERE=Path(__file__).resolve().parent
ROOT=HERE.parent
from gripper_mapping import FullStrokeMapping


def read(p): return json.loads(Path(p).read_text())


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--open-measurement',type=Path,required=True)
    parser.add_argument('--open-run',type=Path,required=True)
    args=parser.parse_args()
    closed_path=ROOT/'pi_left_calibration_20261019/sessions/20261020T145937Z_0a352624/measurement.json'
    closed_run=HERE/'endpoint_runs/20261020T145737Z_df33d6ce'
    paths=[closed_path]+[ROOT/f'pi_left_calibration_20261019/sessions/{session}/measurement.json' for session in
                           ['20261019T130733Z_fd49dab5','20261019T143534Z_b49c1fb6',
                            '20261019T131233Z_a57e02c2','20261020T150235Z_951e8b64']]+[args.open_measurement]
    points=[]
    for p in paths:
        r=read(p)
        if (r['schema']!='openarm_left_physical_measurement_v1' or r['arm_side']!='left' or
                r['source_audit_passed'] is not True or r['feedback_stable'] is not True or
                r['hardware_control'] is not False or r['measurement']['surface']!='minimum_inner_contact_surfaces'):
            raise ValueError(f'Invalid measured point {p}')
        points.append(dict(motor_rad=r['motor_median_rad'][7], aperture_m=r['measurement']['aperture_mm']/1000,
                           source_file=str(p), source_sha256=hashlib.sha256(p.read_bytes()).hexdigest(),
                           approximate=r['measurement']['approximate'], uncertainty_mm=r['measurement']['uncertainty_mm']))
    points.sort(key=lambda p:p['motor_rad'])
    c,o=read(closed_run/'summary.json'),read(args.open_run/'summary.json')
    for r in [c,o]:
        if not (r['passed'] and r['all_disabled_after'] and r['stop_confirmed_raw_disabled'] and
                r['no_new_bus_errors_or_drops'] and r['motor_ids_permitted_for_motion']==[8] and
                r['motor_zero_writes']==0 and r['mode_writes']==0 and not r['unexpected_local_frames']):
            raise ValueError('Endpoint hardware audit failed')
    if o['endpoint_stop_reason']!='official_model_endpoint_settled' or abs(points[-1]['motor_rad']-.7854)>.012:
        raise ValueError('Full official usable-open limit was not reached; do not relabel an intermediate point')
    data=dict(schema='openarm_left_fullstroke_gripper_v1',arm_side='left',motor_id=8,
              usable_endpoints_recorded=True,source_audits_passed=True,
              closed_motor_rad=points[0]['motor_rad'],open_motor_rad=points[-1]['motor_rad'],
              samples=points,full_official_usable_stroke_mapping_ready=True,
              mechanical_hard_stops_forced=False,fully_closed_zero_gap_verified=False,
              closed_definition='near-contact endpoint under low effort; measured residual gap about 1mm',
              open_definition='official left URDF soft upper limit reached; no attempt to force mechanical stop',
              motor_zero_unchanged=True,control_mode_unchanged=True,action_positive='close',action_negative='open',
              action_zero='hold',speed_limit_rad_s=.025,max_feedback_age_s=.2,
              hardware_effort_guard_nm=.35,hardware_position_tracking_guard_rad=.06,
              proportional_torque_demand_cap_nm=.20,derivative_gain=.1,
              endpoint_motion_audits=[str(closed_run/'summary.json'),str(args.open_run/'summary.json')],
              aperture_interpolation='monotonic piecewise linear; no extrapolation',
              physical_width_accuracy_verified=False,physical_width_uncertainty_mm=None,
              ruler_division_mm=1,measurements_approximate=True,
              virtual_panda_fingers='[+0.04*f,-0.04*f], f=(measured_width-closed_width)/(open_width-closed_width)',
              proxy_semantics_change='Full usable-stroke fraction replaces the prior absolute physical half-width proxy.',
              hardware_control=False,execution_eligible=False,
              note='Bounded target mapping is ready. Approximate ruler observations do not certify precision or arbitrary learned-policy execution.')
    mapping=FullStrokeMapping(data)
    combined=read(HERE/'task_tool_calibration.json')
    combined.update(gripper_samples=[dict(motor_rad=p['motor_rad'],aperture_m=p['aperture_m']) for p in points],
                    gripper_execution_mapping_verified=True,gripper_aperture_verified=False,
                    fullstroke_gripper_profile=str(HERE/'gripper_fullstroke.json'),execution_eligible=False)
    combined['notes']='Operator tabletop registration and official nominal tool transform installed. Full usable gripper stroke and rate-limited action mapping recorded. Aperture is a coarse ruler interpolation; precision is unverified. Learned-policy hardware execution remains disabled.'
    checks={
        'positive_closes':mapping.next_target(.21,1)['motor_rad']<.21,
        'negative_opens':mapping.next_target(.21,-1)['motor_rad']>.21,
        'zero_holds':mapping.next_target(.21,0)['motor_rad']==.21,
        'closed_proxy_is_zero':np.allclose(mapping.fingers(mapping.closed),[0,0]),
        'open_proxy_is_panda_full_range':np.allclose(mapping.fingers(mapping.open),[.04,-.04]),
        'closed_feedback_does_not_command_further_close':mapping.next_target(mapping.closed,1)['motor_rad']==mapping.closed,
        'open_feedback_does_not_command_further_open':mapping.next_target(mapping.open,-1)['motor_rad']==mapping.open,
    }
    for label,call in [('nan_action',lambda:mapping.next_target(.21,float('nan'))),
                       ('stale_feedback',lambda:mapping.next_target(.21,1,observation_age_s=.21)),
                       ('future_timestamp',lambda:mapping.next_target(.21,1,observation_age_s=-.001)),
                       ('long_cycle',lambda:mapping.next_target(.21,1,dt_s=.101)),
                       ('below_measured_stroke',lambda:mapping.aperture(mapping.closed-.001)),
                       ('above_measured_stroke',lambda:mapping.aperture(mapping.open+.001)),
                       ('unmeasured_width',lambda:mapping.motor_for_aperture(.201))]:
        try:call()
        except ValueError:checks[label+'_rejected']=True
        else:checks[label+'_rejected']=False
    for q in np.linspace(mapping.closed,mapping.open,101):
        if abs(mapping.motor_for_aperture(mapping.aperture(float(q)))-q)>1e-8:raise ValueError('Interpolation inverse inconsistent')
        for action in [-1e6,-1,0,1,1e6]:
            t=mapping.next_target(float(q),action)['motor_rad']
            if not mapping.closed<=t<=mapping.open or abs(t-q)>.025*.05+1e-10:raise ValueError('Rate or range violation')
    checks['full_stroke_inverse_and_505_bounded_action_cases']=True
    checks={k:bool(v) for k,v in checks.items()}
    if not all(checks.values()):raise ValueError(checks)
    for name,obj in [('gripper_fullstroke.json',data),('task_tool_gripper_calibration.json',combined),
                     ('mapping_checks.json',dict(passed=True,checks=checks,hardware_commands_issued=False,execution_eligible=False))]:
        with (HERE/name).open('x') as f:json.dump(obj,f,indent=2,ensure_ascii=False)
    print(json.dumps({'passed':True,'closed_motor_rad':mapping.closed,'open_motor_rad':mapping.open,
                      'aperture_range_mm':[1000*points[0]['aperture_m'],1000*points[-1]['aperture_m']],
                      'physical_width_accuracy_verified':False,'checks':checks}))


if __name__=='__main__':main()
