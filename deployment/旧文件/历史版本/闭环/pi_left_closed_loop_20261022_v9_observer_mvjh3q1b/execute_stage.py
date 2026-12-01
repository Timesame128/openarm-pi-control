"""Supervised native multi-joint executor. Defaults to packet-only dry run.

Hardware mode requires an exact plan/stage authorization, current scene, fresh
disabled feedback and exclusive CAN1 ownership. CAN0 is never opened.
"""
import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path
import select
import signal
import subprocess
import sys
import time

import mujoco
import numpy as np
import openarm_can as oa

from execution_core import BUDGET,DEG,KP,KD,PhysicalBridge,VectorGuard,smooth,evaluate_roundtrip
from scene import make_geometry


def save(path,obj):
    path.write_text(json.dumps(obj,indent=2,allow_nan=False),encoding='utf-8')


def watchdog(read_fd,ready_fd):
    """Separate process: EOF or 400ms lost heartbeat disables LEFT motors."""
    sys.path.insert(0,str(Path(__file__).parent.parent));from read_feedback import open_reader
    reader=open_reader('can1');last=time.monotonic();disarmed=False
    os.write(ready_fd,b'R');os.close(ready_fd)
    try:
        while True:
            ready,_,_=select.select([read_fd],[],[],.05)
            if ready:
                data=os.read(read_fd,4096)
                if not data:break
                if b'Q' in data:disarmed=True;break
                last=time.monotonic()
            if time.monotonic()-last>.4:break
    finally:
        if not disarmed:
            for _ in range(3):reader[0].disable_all();time.sleep(.005)
        reader[1].close()


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path);p.add_argument('--plan-run',type=Path);p.add_argument('--stage-index',type=int,default=0)
    p.add_argument('--output',type=Path);p.add_argument('--execute',action='store_true');p.add_argument('--authorization',type=Path)
    p.add_argument('--watchdog-fd',type=int)
    p.add_argument('--watchdog-ready-fd',type=int)
    a=p.parse_args()
    if a.watchdog_fd is not None:watchdog(a.watchdog_fd,a.watchdog_ready_fd);return 0
    if not a.root or not a.plan_run or not a.output:p.error('root, plan-run and output required')
    a.output.mkdir(parents=True,exist_ok=False)
    selected=json.loads((a.plan_run/'selected_initialization.json').read_text())
    knots=np.asarray(selected['staged_raw_motor_targets'],float)
    if not 0<=a.stage_index<len(knots)-1:raise ValueError('Stage outside reviewed plan')
    start,goal=knots[a.stage_index:a.stage_index+2]
    scene_hash=hashlib.sha256((a.plan_run/'combined_scene.xml').read_bytes()).hexdigest()
    plan_hash=hashlib.sha256((a.plan_run/'selected_initialization.json').read_bytes()).hexdigest()
    if a.execute:
        if a.authorization is None:raise ValueError('Explicit stage authorization is required for hardware')
        auth=json.loads(a.authorization.read_text())
        if (auth.get('hardware_execution_authorized') is not True or auth.get('scene_sha256')!=scene_hash
            or auth.get('plan_sha256')!=plan_hash or a.stage_index not in auth.get('stage_indices',[])
            or not time.time()<auth.get('expires_at_unix',0)<=time.time()+900
            or auth.get('operator_present_and_path_clear') is not True):raise ValueError('Missing or expired concrete authorization')
    g=make_geometry(a.root,a.plan_run/'geometry',a.plan_run/'assembly')
    if hashlib.sha256(g.mjcf.encode()).hexdigest()!=scene_hash:raise ValueError('Runtime scene does not match reviewed plan')
    from offline_adapter import Limits,quintic_path
    from dataclasses import replace
    limits=replace(Limits(),arm_speed_rad_s=.25*DEG,arm_acceleration_rad_s2=.25*DEG,
                   arm_envelope_rad=float(np.max(abs(goal-start)))+.02,max_duration_s=60.)
    path=quintic_path([start,goal],np.r_[np.repeat(.25*DEG,7),.002],np.r_[np.repeat(.25*DEG,7),.05],limits)
    lower=np.maximum(np.r_[g.model.lower,g.gripper.closed],np.minimum(start,goal)-np.r_[np.repeat(1.05*DEG,7),.01])
    upper=np.minimum(np.r_[g.model.upper,g.gripper.open],np.maximum(start,goal)+np.r_[np.repeat(1.05*DEG,7),.01])
    gravity=mujoco.MjModel.from_xml_path(str(a.root/'pi_left_peer_recovery_20261020/src/openarm_left_peer_recovery/model/peer_inertial.xml'))
    gd=mujoco.MjData(gravity)
    ids=[mujoco.mj_name2id(gravity,mujoco.mjtObj.mjOBJ_JOINT,n) for n in g.joint_names[:7]]
    qa=[gravity.jnt_qposadr[i] for i in ids];da=[gravity.jnt_dofadr[i] for i in ids]
    fa=[gravity.jnt_qposadr[mujoco.mj_name2id(gravity,mujoco.mjtObj.mjOBJ_JOINT,f'openarm_left_finger_joint{i}')] for i in (1,2)]
    def grav(q):
        gd.qpos[:]=0;gd.qpos[qa]=q[:7];gd.qpos[fa]=q[7];gd.qvel[:]=0;mujoco.mj_forward(gravity,gd)
        return np.r_[gd.qfrc_bias[da],0.]
    stats=dict(passed=False,hardware_control=a.execute,actions_executed=0,checkpoint_actions_executed=0,
        right_arm_read=False,right_arm_commanded=False,stage_index=a.stage_index,planned_stage_count=len(knots)-1,
        plan_sha256=plan_hash,scene_sha256=scene_hash,physical_validation_complete=False,error=None)
    guard=VectorGuard(start,lower,upper);reader=None;enabled=False;watch=None;pipe=None;lock=None;log=None
    try:
        if a.execute:
            if a.stage_index!=0 or np.max(abs(goal[:7]-start[:7]))>.5*DEG+1e-9:
                raise ValueError('First hardware qualification permits only the planned <=0.5 degree pilot')
            lock=(a.root/'left_arm_commissioning/can1-control.lock').open('a+')
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            sys.path.insert(0,str(a.root));from read_feedback import open_reader,read_snapshot
            reader=open_reader('can1');arm=reader[0]
            arm.set_callback_mode_all(oa.CallbackMode.PARAM);arm.query_param_all(10);time.sleep(.04);arm.recv_all(5000)
            if any(m.get_param(10)!=1 for m in arm.get_arm().get_motors()):raise ValueError('All modes must already be MIT')
            arm.set_callback_mode_all(oa.CallbackMode.STATE)
            initial=read_snapshot(reader,'can1')
            if initial['motor_status_codes']!=[0]*8 or np.max(abs(np.array(initial['qpos_rad'])-start))>.003:
                raise ValueError('Current disabled pose differs from reviewed stage start')
            if not g.collision(g.calibration.arm_q(initial['qpos_rad']),initial['qpos_rad'][7],limits)['passed']:
                raise ValueError('Current geometry blocked')
            stop_requested=False
            def signal_stop(*_):
                nonlocal stop_requested
                stop_requested=True
            signal.signal(signal.SIGINT,signal_stop);signal.signal(signal.SIGTERM,signal_stop)
            rfd,wfd=os.pipe();ready_read,ready_write=os.pipe();pipe=wfd
            watch=subprocess.Popen([sys.executable,str(Path(__file__).resolve()),'--watchdog-fd',str(rfd),
                                    '--watchdog-ready-fd',str(ready_write)],pass_fds=(rfd,ready_write))
            os.close(rfd);os.close(ready_write)
            ready,_,_=select.select([ready_read],[],[],3.)
            if not ready or os.read(ready_read,1)!=b'R':raise RuntimeError('Independent watchdog not ready')
            os.close(ready_read);os.write(pipe,b'H')
            if stop_requested:raise RuntimeError('Operator stopped before enable')
            # Preload zero-gain, zero-feedforward commands BEFORE enable, so
            # a drive cannot resume a stale position target from an earlier run.
            preload=guard.encode_vector(start,start,np.zeros(8),np.zeros(8),np.zeros(8),np.zeros(8),0.)
            for i,item in enumerate(preload):arm.get_arm().mit_control_one(i,item['param']);time.sleep(.00025)
            enabled=True;arm.enable_all();time.sleep(.003)
            print(json.dumps(dict(event='left_motors_enabled_at_current_pose',stage_index=a.stage_index,right_arm_touched=False)),flush=True)
            # Real wall clock applies only in hardware mode.
            began=time.monotonic();next_tick=began
        else:
            initial=dict(qpos_rad=start.tolist(),qvel_rad_s=[0.]*8,qtorque_nm=[0.]*8,motor_status_codes=[1]*8)
        g0=grav(start);bridge=None;last_encoded=start.copy();last_wire=start.copy();last_ff=np.zeros(8);last_limited=np.zeros(8,bool)
        log=(a.output/'feedback_and_commands.jsonl').open('x',buffering=1)
        # Pilot qualification returns to its starting pose before normal disable.
        # Larger initialization stages remain software-only until this pilot is
        # physically accepted; the guard refuses them in hardware mode above.
        hold_s=20.
        age=0.;end=8.+2*path['duration_s']+2*hold_s;cycle=0;outward=[];reported_out=False;reported_return=False
        while age<end:
            if a.execute:
                if stop_requested:raise RuntimeError('Operator stop requested')
                state=read_snapshot(reader,'can1');age=time.monotonic()-began
                if age>end+1 or age>65:raise ValueError('Session time cap')
                os.write(pipe,b'H')
            else:
                state=dict(initial);state['qpos_rad']=last_desired.tolist() if cycle else start.tolist()
                state['qvel_rad_s']=[0.]*8;state['timestamp_ns']=time.time_ns()
            q=np.asarray(state['qpos_rad']);v=np.asarray(state['qvel_rad_s'])
            if 8.+path['duration_s']+hold_s-2.<=age<=8.+path['duration_s']+hold_s:outward.append(q.copy())
            if not g.collision(g.calibration.arm_q(q),q[7],limits)['passed']:raise ValueError('Live geometry guard')
            elapsed=age-8.
            if a.execute and elapsed>=0 and not reported_out:
                print(json.dumps(dict(event='pilot_outbound',delta_deg=np.rad2deg(goal-start).tolist())),flush=True);reported_out=True
            if a.execute and elapsed>path['duration_s']+hold_s and not reported_return:
                print(json.dumps(dict(event='pilot_returning')),flush=True);reported_return=True
            if elapsed<=path['duration_s']+hold_s:
                cursor=np.clip(elapsed,0,path['duration_s'])
            else:cursor=np.clip(2*path['duration_s']+hold_s-elapsed,0,path['duration_s'])
            desired=np.array([np.interp(cursor,path['times_s'],path['positions'][:,i]) for i in range(8)])
            ramp=float(np.clip(age/2.,0,1));alpha=smooth((age-2)/2);bias=alpha*(1-smooth((age-4)/4))
            current_g=grav(q);ff=np.clip(.65*current_g,-np.minimum(BUDGET,2.95),np.minimum(BUDGET,2.95))*alpha;ff[7]=0
            wire=desired-bias*np.clip(.65*g0,-np.minimum(BUDGET,2.95),np.minimum(BUDGET,2.95))/KP
            if age>=8:
                if bridge is None:
                    bridge=PhysicalBridge(q,last_wire,current_g,last_ff,age,trim_axes=np.abs(goal-start)>25/65535/2)
                    # First dynamic cycle uses the captured physical/command pair.
                    wire=last_wire.copy();ff=last_ff.copy()
                else:
                    moving=bool(0<elapsed<path['duration_s'] or path['duration_s']+hold_s<elapsed<2*path['duration_s']+hold_s)
                    wire,ff=bridge.update(desired,current_g,age,feedback_actual=q,
                         moving_axes=(np.abs(goal-start)>25/65535/2)&moving,actuator_limited=last_limited)
            physical_low=np.minimum(start,goal)-np.r_[np.repeat(.15*DEG,7),.01]
            physical_high=np.maximum(start,goal)+np.r_[np.repeat(.15*DEG,7),.01]
            if np.any(q<physical_low) or np.any(q>physical_high):raise ValueError('Physical pilot corridor exceeded')
            guard.feedback_ok(state,desired,True)
            encoded=guard.encode_vector(wire,q,v,KP*ramp,KD*ramp,ff,age)
            if age>=8:guard.check_progress(encoded,q,desired,age,np.abs(goal-start)>25/65535/2)
            if a.execute:
                for i,item in enumerate(encoded):arm.get_arm().mit_control_one(i,item['param']);time.sleep(.00025)
                if not arm.is_bus_healthy():raise ValueError('CAN send failure')
                stats['actions_executed']+=1
            last_encoded=np.array([item['q'] for item in encoded]);last_wire=np.array([item['wire_q'] for item in encoded]);last_ff=ff.copy();last_desired=desired
            last_limited=np.array([item['limited'] for item in encoded])
            line=dict(timestamp_ns=time.time_ns(),age_s=age,feedback=state,desired=desired.tolist(),
                      nominal_nm=[e['nominal'] for e in encoded],encoded_q=last_encoded.tolist(),
                      trim_rad=bridge.trim.tolist() if bridge is not None else [0.]*8)
            log.write(json.dumps(line)+'\n')
            if a.execute:
                state.update(owner='openarm_left_runtime',interface='can1')
                tmp=a.output/'feedback_latest.tmp';tmp.write_text(json.dumps(state));tmp.replace(a.output/'feedback_latest.json')
                next_tick+=.05;time.sleep(max(0.,next_tick-time.monotonic()))
            else:age+=.05
            cycle+=1
        final=read_snapshot(reader,'can1') if a.execute else state
        error=np.abs(np.asarray(final['qpos_rad'])-start)
        qualification=evaluate_roundtrip(start,goal,outward,final['qpos_rad'])
        stats.update(max_nominal_request_nm=guard.peak_nominal.tolist(),limited_vectors=guard.limited,
                     maximum_endpoint_error_deg=float(np.rad2deg(error[:7]).max()),
                     passed=qualification['passed'],roundtrip_qualification=qualification)
        stats['physical_validation_complete']=bool(a.execute and stats['passed'])
    except Exception as exc:stats['error']=repr(exc)
    finally:
        if log:log.close()
        if enabled and reader is not None:
            try:
                for _ in range(3):reader[0].disable_all();time.sleep(.005)
                final=read_snapshot(reader,'can1');stats['all_left_motors_disabled_after']=final['motor_status_codes']==[0]*8
                if not stats['all_left_motors_disabled_after']:stats['passed']=False
            except Exception as exc:stats['passed']=False;stats['stop_error']=repr(exc)
        if pipe is not None:
            if stats.get('all_left_motors_disabled_after'):os.write(pipe,b'Q')
            os.close(pipe)
        if watch:watch.wait(timeout=3)
        if reader:reader[1].close()
        if lock:lock.close()
        stats['physical_validation_complete']=bool(a.execute and stats['passed'] and stats.get('all_left_motors_disabled_after'))
        save(a.output/'summary.json',stats)
    print(json.dumps(stats),flush=True)
    return 0 if stats['passed'] else 1


if __name__=='__main__':raise SystemExit(main())
