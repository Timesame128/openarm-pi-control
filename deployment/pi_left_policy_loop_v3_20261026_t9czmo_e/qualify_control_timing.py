"""Run the exact mission tick with live disabled queries and a fake CAN sink.

No enable or MIT control frame reaches CAN. The SDK encoder, geometry, gravity,
bridge, bounded telemetry writer and schedule run normally for 120 seconds.
"""
import argparse,fcntl,json,os,sys,time
from pathlib import Path
from types import SimpleNamespace
import numpy as np

class FakeControlSink:
    def __init__(self):self.frames=0
    def get_arm(self):return self
    def mit_control_one(self,*_):self.frames+=1
    def is_bus_healthy(self):return True

def main():
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);p.add_argument('--plan',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--duration',type=float,choices=[120.,180.],default=120.)
    p.add_argument('--gc-policy',choices=['enabled','disabled'],default='disabled');a=p.parse_args()
    sys.path.insert(0,str(a.root));sys.path.insert(0,str(a.root/'pi_left_offline_adapter_20261021_v2'))
    from read_feedback import open_reader,read_snapshot
    from mission_executor import Mission,verify_plan
    from telemetry_writer import TelemetryWriter
    plan=json.loads(a.plan.read_text());verify_plan(plan,Path(__file__).parent)
    a.output.mkdir(exist_ok=False);a.authorization_data={'expires_at_unix':time.time()+180}
    mission=Mission(a,plan);lock=(a.root/'left_arm_commissioning/can1-control.lock').open('a+')
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB);reader=open_reader('can1')
    sink=FakeControlSink()
    def disabled_feedback(*_):
        state=read_snapshot(reader,'can1')
        if state['motor_status_codes']!=[0]*8:raise ValueError('Physical left motors must remain disabled')
        # Simulated executor status only. Actual returned motor states are
        # checked above on every query, without any state-changing command.
        return state|{'motor_status_codes':[1]*8}
    read_fd,write_fd=os.pipe();mission.pipe=write_fd;mission.reader=(sink,None)
    mission.read_snapshot=disabled_feedback;mission.recorder=TelemetryWriter(a.output)
    mission.began=time.monotonic();mission.next_tick=mission.began;mission.phase='synthetic_disabled_timing_probe'
    mission.timing.begin_control(exclude_gc=a.gc_policy=='disabled')
    error=None
    try:
        while time.monotonic()-mission.began<a.duration:mission.tick(mission.home)
    except Exception as exc:error=repr(exc)
    finally:
        try:mission.recorder.close()
        except Exception as exc:error=error or repr(exc)
        reader[1].close();lock.close();os.close(read_fd);os.close(write_fd)
        mission.timing.end_control()
    rows=[json.loads(s) for s in (a.output/'feedback_and_commands.jsonl').read_text().splitlines()]
    ages=np.array([r['age_s'] for r in rows]);gaps=np.diff(ages)
    report=dict(passed=error is None and len(rows)>=a.duration/.05-100,hardware_control=False,physical_state_queries_only=True,
        can_enable_commands=0,can_control_commands=0,simulated_sdk_control_frames=sink.frames,
        samples=len(rows),duration_s=float(ages[-1]) if len(ages) else 0.,error=error,
        maximum_cycle_gap_ms=float(gaps.max()*1000) if len(gaps) else None,
        p99_cycle_gap_ms=float(np.percentile(gaps,99)*1000) if len(gaps) else None,
        feedback_status_in_files_is_simulated=True,physical_motors_verified_disabled=True,gc_policy=a.gc_policy,
        timing_at_stop=mission.stats.get('timing_at_stop'),
        maximum_gc_pause_ms=max([e['wall_s']*1000 for r in rows for e in r.get('timing',{}).get('recent_gc',[])] or [0.]),
        maximum_stage_ms={name:max(r['timing']['stages_ms'].get(name,0.) for r in rows) for name in ('feedback','feedback_checks_and_collision','gravity','bridge','encode_and_checks','send')})
    (a.output/'summary.json').write_text(json.dumps(report,indent=2));print(json.dumps(report),flush=True)
    return 0 if report['passed'] else 1
if __name__=='__main__':raise SystemExit(main())
