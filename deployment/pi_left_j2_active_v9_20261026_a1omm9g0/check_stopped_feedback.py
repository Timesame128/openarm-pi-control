"""Bounded stopped-state CAN timing check; transmits state queries only."""
import argparse,fcntl,json,time
from pathlib import Path
import numpy as np
from run_j2 import ROOT,RUNTIME
from read_feedback import open_reader,read_snapshot
from native_feedback import IncompleteFeedback
from j2_feedback import J2Feedback as NativeFeedback,query_group
from j2_common import FrameAudit,validate_state
from execution_core import VectorGuard
from deployment_geometry import geometry,reviewed_path
from can_health import bus_status,require_healthy
from control_memory import memory_window


def check(output,duration):
    output.mkdir(exist_ok=False);reader=None;audit=None;slot=None
    result=dict(passed=False,error=None,hardware_control=False,motor_enable_calls=0,mit_commands_transmitted=0,
        right_arm_read=False,duration_requested_s=duration,cycles=0,maximum_cycle_interval_ms=0.)
    plan=json.loads((RUNTIME/'integration_release/integrated_candidate_plan.json').read_text())
    g=geometry(ROOT,plan['source_plan_run'],official_finger_geometry=True)
    feedback=None
    with (ROOT/'left_arm_commissioning/can1-control.lock').open('a+') as lock,memory_window():
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        try:
            audit=FrameAudit(False);reader=open_reader('can1');initial=read_snapshot(reader,'can1');anchor=np.asarray(initial['qpos_rad'])
            validate_state(initial,anchor,False);audit.drain();result['initial']=initial
            while True:
                try:reader[1].recv(72)
                except BlockingIOError:break
            feedback=NativeFeedback(reader);slot=query_group((1,));feedback.request();prime=time.monotonic()+.2
            while True:
                feedback.request_if_due()
                try:state=feedback.latest();break
                except IncompleteFeedback:
                    if time.monotonic()>prime:raise
                    time.sleep(.001)
            guard=VectorGuard(anchor,anchor-.003,anchor+.003);limits=reviewed_path([anchor,anchor])[1]
            began=time.monotonic();deadline=began;previous=None;last_print=began
            while time.monotonic()-began<duration:
                now=time.monotonic();age=now-began
                if previous is not None:
                    interval=now-previous;result['maximum_cycle_interval_ms']=max(result['maximum_cycle_interval_ms'],interval*1000)
                    if interval>.1:raise ValueError('Original100ms cycle cap')
                previous=now;state=feedback.latest();validate_state(state,anchor,False)
                q=np.asarray(state['qpos_rad']);v=np.asarray(state['qvel_rad_s'])
                if not g.collision(g.calibration.arm_q(q),q[7],limits)['passed']:raise ValueError('Stopped collision fixture')
                guard.encode_vector(q,q,v,np.r_[0.,230.,np.zeros(6)],np.r_[0.,2.7,np.zeros(6)],np.zeros(8),age)
                feedback.before_control()
                # One real official read query fills the control packet's
                # transmit slot; its reply also exercises the receive path.
                slot.refresh_all();require_healthy(slot,'substitute_control_slot_query')
                result['substitute_read_query_frames']=result.get('substitute_read_query_frames',0)+1
                feedback.control_sent();result['cycles']+=1;deadline+=.05
                while time.monotonic()<deadline:
                    feedback.request_if_due(next_control_at=deadline)
                    state=feedback.latest();slot.recv_all(0);validate_state(state,anchor,False);audit.drain()
                    time.sleep(min(.005,max(0.,deadline-time.monotonic())))
                if time.monotonic()-last_print>=30:
                    print(json.dumps(dict(stopped_elapsed_s=time.monotonic()-began,cycles=result['cycles'],max_feedback_age_ms=feedback.metrics['max_feedback_age_ms'])),flush=True);last_print=time.monotonic()
            result['duration_actual_s']=time.monotonic()-began;result['passed']=True
        except Exception as e:result['error']=repr(e)
        finally:
            if feedback:result['feedback']=feedback.metrics;result['query_bus_status']=feedback.query_health()
            if slot:result['substitute_slot_bus_status']=bus_status(slot)
            if reader:
                try:
                    result['final']=read_snapshot(reader,'can1');validate_state(result['final'],anchor,False)
                    if audit:audit.drain()
                    result['all_eight_remained_disabled']=True;result['bus_status']=bus_status(reader[0])
                except Exception as e:result['final_error']=repr(e);result['passed']=False
                reader[1].close()
            if audit:
                result['frame_audit']=dict(counts=dict(audit.counts),unexpected=audit.unexpected);audit.close()
            result['passed']=bool(result['passed'] and not result['error'] and result.get('all_eight_remained_disabled')
                and result['bus_status']['healthy'] and result['substitute_slot_bus_status']['healthy']
                and all(b['healthy'] for b in result['query_bus_status']) and not result['frame_audit']['unexpected'])
            with (output/'summary.json').open('x') as f:json.dump(result,f,indent=2)
    print(json.dumps(dict(output=str(output),result=result)),flush=True);return result


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--duration',type=float,default=180.);a=p.parse_args()
    if not 1<=a.duration<=180:raise ValueError('Bounded stopped check only')
    raise SystemExit(0 if check(a.output,a.duration)['passed'] else 1)
