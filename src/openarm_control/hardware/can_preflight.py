"""真实can1只读预检：只有模式/状态查询；不预装载、不使能、不停用。"""
from openarm_control.paths import PACKAGE_ROOT
import datetime
import json
from pathlib import Path
import subprocess
import time
import uuid

import numpy as np

from openarm_control.recording.execution_records import sha
from openarm_control.hardware.native_can import NativeLeftDevice,NativePermit,native_modules
from openarm_control.runtime.runtime_services import BoundedRecorder,FeedbackMailbox,OwnerLease


def link_state():
    result=subprocess.run(['ip','-details','-statistics','-json','link','show','can1'],capture_output=True,text=True,timeout=3.)
    if result.returncode:raise RuntimeError('can1 not found: '+result.stderr)
    data=json.loads(result.stdout)
    if len(data)!=1:raise ValueError('Ambiguous can1 link')
    return data[0]


def preflight_can_readonly(*,manifest,output,duration_s=3.,device_factory=NativeLeftDevice,link_reader=link_state):
    if not .5<=duration_s<=10.:raise ValueError('Read-only preflight duration must be0.5-10seconds')
    output=Path(output).resolve();output.mkdir(parents=True,exist_ok=False)
    summary=dict(schema='pi05_native_readonly_preflight_v1',passed=False,
        recorded_at_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),output=str(output),
        can_opened=False,hardware_control=False,execution_eligible=False,control_frames_transmitted=0,
        enable_frames=0,disable_frames=0,mode_writes=0,new_inference_requests=0,autodl_used=False,
        right_arm_read=False,right_arm_commanded=False,cold_start_qualified=False,
        physical_motion_qualified=False,error=None)
    lease=None;device=None;recorder=None;states=[];close_error=None
    session='native_readonly_'+uuid.uuid4().hex;epoch=uuid.uuid4().hex
    try:
        summary['link_before']=link_reader()
        if 'UP' not in summary['link_before'].get('flags',[]):raise RuntimeError('CAN1_DOWN: configure the host CAN interface before hardware read-only inspection')
        modules=native_modules(manifest);plan=modules['plan']
        lease=OwnerLease(modules['root']/'left_arm_commissioning/can1-control.lock');lease.acquire()
        recorder=BoundedRecorder(output/'readonly_events.jsonl');mailbox=FeedbackMailbox()
        device=device_factory(modules,NativePermit(plan['plan_sha256']))
        device.attach(epoch,lease);summary['can_opened']=True;summary['modes']=device.modes
        if device.modes!=[1]*8:raise ValueError('Read-only mode inspection did not find MIT on all8axes; no mode written')
        summary['bus_before']=device.bus_status();start=time.monotonic();last_stamp=None
        while time.monotonic()-start<duration_s:
            state=device.snapshot(epoch);now=time.time_ns()
            if not 0<=now-state['timestamp_ns']<=100_000_000:raise ValueError('Native feedback expired before publishing')
            if state['motor_status_codes']!=[0]*8:raise ValueError('Left motors are enabled/faulted; no takeover or automatic disable performed')
            values=np.asarray(state['qpos_rad']+state['qvel_rad_s']+state['qtorque_nm'])
            if not np.isfinite(values).all():raise ValueError('Nonfinite native measurement')
            state.update(owner='openarm_left_runtime',session=session,generation=0,phase='disabled_readonly',
                         hardware_control=False,execution_eligible=False)
            if state['timestamp_ns']!=last_stamp:
                recorder.emit('native_readonly_feedback',now,dict(feedback=state,actual_reached=None,
                    source_timestamp_not_rewritten=True,query_only=True))
                mailbox.publish(state);states.append((now,state));last_stamp=state['timestamp_ns']
            time.sleep(.005)
        if len(states)<10:raise ValueError('Insufficient distinct fresh eight-axis state snapshots')
        summary['bus_after']=device.bus_status();summary['native_feedback_metrics']=dict(device.feedback.metrics)
        q=np.array([s['qpos_rad'] for _,s in states]);home=np.array(plan['home_raw'])
        summary.update(passed=True,session=session,distinct_snapshots=len(states),initial=states[0][1],final=states[-1][1],
            maximum_publish_feedback_age_ms=max((now-s['timestamp_ns'])/1e6 for now,s in states),
            joint_ranges_rad=np.ptp(q,axis=0).tolist(),J2_range_rad=float(np.ptp(q[:,1])),
            frozen_home_difference_rad=(q[-1]-home).tolist(),matches_frozen_home=bool(np.max(np.abs(q[-1]-home))<=.003),
            source_plan_sha256=plan['plan_sha256'],native_owner_single_reader=True,
            sdk_and_reader_share_one_normal_owner=True,timestamp_source='oldest_axis_kernel_socket_receive_ns',
            control_reply_send_cadence_live_tested=False,
            note='Communication preflight only; mode/status queries transmit frames, no actuation frames are allowed')
    except Exception as exc:summary['error']=repr(exc)
    finally:
        if device is not None:
            summary['can_opened']=device.can_opened
            try:device.close(epoch)
            except Exception as exc:close_error=repr(exc);summary['passed']=False
            if device.audit is not None:
                summary['frame_audit']=dict(counts=dict(device.audit.counts),unexpected=device.audit.unexpected)
                counts=device.audit.counts
                summary['query_frames_observed']=counts['state_query']+counts['mode_query']
                summary['enable_frames']=counts['enable'];summary['disable_frames']=counts['disable']
                summary['control_frames_transmitted']=counts['mit']+counts['enable']+counts['disable']
                if device.audit.unexpected or summary['control_frames_transmitted']:
                    summary['passed']=False
            summary['close_error']=close_error
        if recorder is not None:
            try:recorder.close()
            except Exception as exc:summary['record_error']=repr(exc);summary['passed']=False
        if lease is not None:lease.release()
        try:summary['link_after']=link_reader()
        except Exception as exc:summary['link_after_error']=repr(exc)
        summary['source_sha256']={n:sha(PACKAGE_ROOT/n) for n in ['hardware/can_preflight.py','hardware/native_can.py','hardware/native_watchdog.py','runtime/runtime_owner.py']}
        with (output/'summary.json').open('x',encoding='utf-8') as f:json.dump(summary,f,ensure_ascii=False,indent=2,allow_nan=False)
    return summary
