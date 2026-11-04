"""Optional 120-second real MIT transmit check; never runs the full mission."""
import argparse,json,sys,time
from pathlib import Path
import numpy as np
from can_health import bus_status
from execution_core import actuator_profile
from mission_executor import Mission,atomic,verify_plan

SCOPE='stationary_can_check_120s'

def validate_stationary_plan(plan):
    if plan.get('diagnostic_scope')!=SCOPE or plan.get('maximum_policy_steps')!=0:
        raise ValueError('Expected stationary CAN diagnostic, no policy actions')
    if plan.get('actuator_profile')!='supervised_j4_3p5nm_v1':raise ValueError('Unreviewed actuator profile')
    budget,stop=actuator_profile(plan['actuator_profile'])
    if not np.array_equal(plan.get('command_budget_nm'),budget) or not np.array_equal(plan.get('feedback_stop_nm'),stop):
        raise ValueError('Actuator limits changed')
    home=np.asarray(plan['home_raw'],float)
    if home.shape!=(8,) or not np.isfinite(home).all():raise ValueError('Invalid stationary target')
    for q in [*plan['staged_targets'],*plan['initial_return_route'],plan['return_home_raw']]:
        if not np.array_equal(np.asarray(q),home):raise ValueError('Diagnostic would change the reference pose')
    if plan.get('diagnostic_duration_s')!=120:raise ValueError('Only reviewed 120-second check supported')

def validate_authorization(auth,plan,now):
    if not (auth.get('hardware_execution_authorized') is True and auth.get('diagnostic_scope')==SCOPE
        and auth.get('operator_present_and_path_clear') is True and auth.get('plan_sha256')==plan['plan_sha256']
        and now<auth.get('expires_at_unix',0)<=now+300):
        raise ValueError('Fresh authorization for the stationary check required')

def main():
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);p.add_argument('--plan',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True);p.add_argument('--authorization',type=Path,required=True);p.add_argument('--execute',action='store_true')
    a=p.parse_args()
    if not a.execute:raise ValueError('Explicit execute flag required; no CAN interface opened')
    sys.path[:0]=[str(a.root),str(a.root/'pi_left_offline_adapter_20261021_v2')]
    plan=json.loads(a.plan.read_text());verify_plan(plan,Path(__file__).parent);validate_stationary_plan(plan)
    a.authorization_data=json.loads(a.authorization.read_text());validate_authorization(a.authorization_data,plan,time.time())
    a.output.mkdir(exist_ok=False);a.endpoint='unused_no_policy';mission=Mission(a,plan)
    report=dict(passed=False,full_closed_loop_passed=False,scope=SCOPE,checkpoint_actions_executed=0,
        reference_pose_changed=False,requested_duration_s=120,error=None)
    try:
        mission.start();mission.phase='stationary_can_check'
        while time.monotonic()-mission.began<120:
            mission.tick(mission.home)
            if mission.stats['control_vectors']%200==0:
                atomic(a.output/'progress.json',dict(phase='stationary_can_check',elapsed_s=time.monotonic()-mission.began,
                    control_vectors=mission.stats['control_vectors'],bus_status=bus_status(mission.reader[0]),feedback=mission.state))
        report['elapsed_s']=time.monotonic()-mission.began;report['bus_status_before_disable']=bus_status(mission.reader[0])
    except Exception as exc:
        report['error']=repr(exc);mission.stats['error']=repr(exc)
    finally:
        try:mission.close()
        except Exception as exc:report['close_error']=repr(exc)
        report['owner_result']=mission.stats
        report['passed']=bool(report.get('elapsed_s',0)>=120 and not report['error'] and not report.get('close_error')
            and report.get('bus_status_before_disable',{}).get('healthy')
            and mission.stats.get('all_left_motors_disabled_after'))
        atomic(a.output/'diagnostic_summary.json',report)
    print(json.dumps(report),flush=True)
    return 0 if report['passed'] else 1

if __name__=='__main__':raise SystemExit(main())
