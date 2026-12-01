"""Continuous left-only observation + asynchronous policy shadow; no actuation.

The only CAN traffic produced here is official 0xCC state queries on can1.
Images and numeric predictions are kept in the Ubuntu run directory only.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import queue
import signal
import subprocess
import socket
import struct
import sys
import threading
import time

import numpy as np
from closed_loop_contract import observer_owner_mode

def observation_model_path(plan_run=None,source=None):
    """Deployment uses the reviewed scene directly; legacy pointers are optional."""
    if plan_run is not None:
        path=Path(plan_run)/'geometry'/'geometry.urdf'
    else:
        source=Path(source) if source is not None else Path(__file__).parent
        path=Path((source/'active_geometry_path.txt').read_text().strip())/'geometry.urdf'
    if not path.is_file():raise FileNotFoundError('Reviewed observation geometry missing: '+str(path))
    return path

def load_observation_model(root,plan_run=None):
    sys.path.insert(0,str(root))
    sys.path.insert(0,str(Path(root)/'pi_left_libero_contract_20261020'))
    from registered_calibration import RegisteredCalibration
    from adapter import LeftArmModel
    path=observation_model_path(plan_run)
    return LeftArmModel(path.read_text()),RegisteredCalibration(),path

def policy_response_check(stats,deployment=False):
    responses=stats['policy_responses']
    return bool(stats['observations']>=20 and len(responses)>=(1 if deployment else 3)
        and all(r.get('shape')==[10,7] and r.get('finite') for r in responses))


def main():
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);p.add_argument('--run',type=Path,required=True)
    p.add_argument('--duration',type=float,default=12.);p.add_argument('--endpoint',default='ws://127.0.0.1:18821')
    p.add_argument('--plan-run',type=Path,help='Reviewed scene for asynchronous CPU proposal rejection/validation')
    p.add_argument('--prompt',default='pick up the object')
    p.add_argument('--intent-only',action='store_true',help='Archive predictions only; never construct arm/endpoint proposals')
    p.add_argument('--max-requests',type=int,default=6);p.add_argument('--request-period',type=float,default=1.)
    p.add_argument('--dispatch-max-age-ms',type=float,default=20.);p.add_argument('--feedback-period',type=float,default=.02)
    p.add_argument('--deployment-context',type=Path)
    p.add_argument('--dispatch-directory',type=Path)
    p.add_argument('--feedback-file',type=Path,help='Executor-owned feedback; disables every native query in observer');a=p.parse_args()
    if a.deployment_context and not (a.feedback_file and a.plan_run and a.dispatch_directory):raise ValueError('Deployment proposals require an exclusive owner and reviewed scene')
    from gripper_execution import observer_duration_limit
    duration_limit=observer_duration_limit(json.loads(a.deployment_context.read_text()) if a.deployment_context else None)
    if not 2<=a.duration<=duration_limit:raise ValueError('Bounded observation duration required')
    if not 1<=a.max_requests<=100 or not .2<=a.request_period<=5 or not 1<=a.dispatch_max_age_ms<=35 or not .01<=a.feedback_period<=.05:
        raise ValueError('Keep bounded load and original-or-stricter dispatch age')
    a.run.mkdir(parents=True,exist_ok=False)
    sys.path.insert(0,str(a.root));from read_feedback import open_reader,read_snapshot
    # Expanded geometry comes from the same reviewed scene as the CAN owner.
    model,calibration,model_path=load_observation_model(a.root,a.plan_run)
    sys.path.insert(0,str(a.root/'ros2_multicam_20261019'));from camera_io import RGBStream,load_profiles,check_profile
    def discover_camera_profiles():
        profiles=load_profiles()
        for view,template in profiles.items():
            matches=[]
            for node in sorted(Path('/dev').glob('video[0-9]*')):
                candidate=dict(template,device=str(node))
                try:check_profile(candidate)
                except (OSError,ValueError,RuntimeError):continue
                stable=[s for s in Path('/dev/v4l/by-path').glob('*video-index0') if s.resolve()==node.resolve()]
                if len(stable)==1:matches.append(dict(template,device=str(stable[0])))
            if len(matches)!=1:raise ValueError('Expected one matching camera: '+view)
            profiles[view]=matches[0]
        return profiles
    streams={};reader=None;rpc=None;events=[];stop=threading.Event();work=queue.Queue(maxsize=1);responses=queue.Queue();error=None
    stats=dict(passed=False,hardware_control=False,actions_executed=0,execution_eligible=False,right_arm_read=False,
               source='continuous native CAN1 feedback and live dual RGB',observations=0,policy_requests=0,
               max_source_age_ms=0.,max_software_spread_ms=0.,policy_responses=[],motor_status_codes=[],error=None)
    worker=None;busy=threading.Event();rpc_ready=threading.Event();audit_socket=None;audit_thread=None
    if a.deployment_context:
        signal.signal(signal.SIGTERM,lambda *_:stop.set())
    rolling=bool(a.deployment_context and json.loads(a.deployment_context.read_text()).get('maximum_policy_steps',1)>1)
    state_thread=None;latest_state=[None];state_error=[None]
    audit=dict(local_state_queries=0,unexpected_local_frames=0,reply_frames=0,error=None)
    proposals=queue.Queue();proposal_results=[];proposal_thread=None
    stats['proposals']=proposal_results
    from execution_core import state_query_packets
    query_packets=state_query_packets()
    from shared_frame import SharedFrame
    shared=SharedFrame(a.run/'latest_frame.mmap',create=True);archiver=ThreadPoolExecutor(max_workers=1);archive_futures=[]
    def archive_request(path,main,wrist,model_state,raw):
        tmp=path.with_suffix('.tmp')
        with tmp.open('xb') as f:np.savez(f,main_rgb=main,wrist_rgb=wrist,model_state=model_state,raw_motor_rad=raw)
        tmp.replace(path)
    try:
        if a.plan_run and not a.intent_only:
            if a.deployment_context:
                from deployment_consumer import DeploymentConsumer
                consumer=DeploymentConsumer(a.root,a.plan_run,a.deployment_context,a.feedback_file,a.dispatch_directory)
                stats['mode']='fresh_bounded_policy_proposals_for_external_can_owner'
            else:
                from proposal_gate import ProposalConsumer
                consumer=ProposalConsumer(a.root,a.plan_run)
            def consume_proposals():
                while True:
                    item=proposals.get()
                    if item is None:return
                    try:proposal_results.append(consumer.consume(a.run,item))
                    except Exception as exc:proposal_results.append(dict(sequence=item['sequence'],error=repr(exc),execution_eligible=False))
            proposal_thread=threading.Thread(target=consume_proposals,daemon=True);proposal_thread.start()
        def record_response(response):
            if response.get('error'):raise RuntimeError(response['error'])
            stats['policy_responses'].append(response)
            if a.intent_only:
                path=a.run/('response_'+str(response['sequence'])+'.json')
                tmp=path.with_suffix('.tmp');tmp.write_text(json.dumps(response));tmp.replace(path)
            if proposal_thread:proposals.put_nowait(response)
        profiles=discover_camera_profiles();(a.run/'camera_profiles.json').write_text(json.dumps(profiles,indent=2))
        streams={view:RGBStream(view,config,a.run) for view,config in profiles.items()}
        audit_socket=socket.socket(socket.AF_CAN,socket.SOCK_RAW,socket.CAN_RAW)
        audit_socket.setsockopt(socket.SOL_CAN_RAW,socket.CAN_RAW_FD_FRAMES,1);audit_socket.bind(('can1',));audit_socket.settimeout(.1)
        def audit_frames():
            try:
                while not stop.is_set():
                    try:frame,_,flags,_=audit_socket.recvmsg(72)
                    except socket.timeout:continue
                    can_id,length=struct.unpack_from('=IB',frame);data=frame[8:8+length]
                    if flags&socket.MSG_DONTROUTE:
                        if (can_id,data) in query_packets:audit['local_state_queries']+=1
                        elif a.feedback_file is None:audit['unexpected_local_frames']+=1
                    elif 17<=can_id<=24:audit['reply_frames']+=1
            except Exception as exc:
                if not stop.is_set():audit['error']=repr(exc)
        audit_thread=threading.Thread(target=audit_frames,daemon=True);audit_thread.start()
        if a.feedback_file is None:
            reader=open_reader('can1')
            def feedback_loop():
                tick=time.monotonic()
                try:
                    while not stop.is_set():
                        latest_state[0]=read_snapshot(reader,'can1');tick+=a.feedback_period
                        time.sleep(max(0.,tick-time.monotonic()))
                except Exception as exc:state_error[0]=repr(exc)
            state_thread=threading.Thread(target=feedback_loop,daemon=True);state_thread.start()
        rpc=subprocess.Popen([str(a.root/'pi_checkpoint_bridge_20261019/.venv/bin/python'),'-u',
             str(Path(__file__).with_name('policy_worker.py')),'--endpoint',a.endpoint,'--run',str(a.run),
             '--shared-frame',str(a.run/'latest_frame.mmap'),'--compression','deflate'],
             stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=(a.run/'policy_worker.stderr.log').open('x'),text=True,bufsize=1)
        def call_policy():
            try:
                ready=json.loads(rpc.stdout.readline())
                if ready.get('event')!='ready':raise RuntimeError(ready)
                stats['model_metadata']=ready.get('metadata')
                rpc_ready.set()
                while not stop.is_set():
                    try:item=work.get(timeout=.1)
                    except queue.Empty:continue
                    rpc.stdin.write(json.dumps(item)+'\n');rpc.stdin.flush()
                    line=rpc.stdout.readline()
                    if not line:raise RuntimeError('Policy worker exited')
                    responses.put(json.loads(line))
                    busy.clear()
            except Exception as exc:responses.put(dict(error=repr(exc)))
        worker=threading.Thread(target=call_policy,daemon=True);worker.start()
        started=time.monotonic();next_tick=started;last_request=0.;last_identity=None;sequence=0
        while time.monotonic()-started<a.duration and not stop.is_set():
            if a.feedback_file is None:
                if state_error[0]:raise RuntimeError(state_error[0])
                state=latest_state[0]
                if state is None:time.sleep(.005);continue
                if state['motor_status_codes']!=[0]*8:raise ValueError('Query-only qualification requires left motors disabled')
            else:
                state=json.loads(a.feedback_file.read_text())
                if state.get('owner')!='openarm_left_runtime' or state.get('interface')!='can1':raise ValueError('Wrong feedback owner')
                mode=observer_owner_mode(state.get('phase'),rolling) if a.deployment_context else 'observe'
                if mode=='exit':
                    stats['exit_reason']='owner_left_policy_wait';break
                if not 0<=time.time_ns()-state['timestamp_ns']<=150_000_000:raise ValueError('Executor feedback expired')
            stats['motor_status_codes']=state['motor_status_codes']
            frames={v:s.read() for v,s in streams.items()};now=time.time_ns()
            if all(frame is not None for frame in frames.values()):
                stamps=[state['timestamp_ns']]+[f[0] for f in frames.values()]
                age=(now-min(stamps))/1e6;spread=(max(stamps)-min(stamps))/1e6
                identity=tuple(stamps)
                if age<=150 and spread<=150 and identity!=last_identity:
                    sequence+=1;stats['observations']+=1;stats['max_source_age_ms']=max(stats['max_source_age_ms'],age)
                    stats['max_software_spread_ms']=max(stats['max_software_spread_ms'],spread)
                    last_identity=identity
                    model_state,_=calibration.state(model,state['qpos_rad'])
                    events.append(dict(event='observation',sequence=sequence,oldest_source_ns=min(stamps),created_ns=now,
                                       source_age_ms=age,spread_ms=spread,state_timestamp_ns=state['timestamp_ns']))
                    if (age<=a.dispatch_max_age_ms and (not a.deployment_context or state.get('phase')=='waiting_policy')
                        and rpc_ready.is_set() and time.monotonic()-last_request>=a.request_period
                        and not busy.is_set() and work.empty() and stats['policy_requests']<a.max_requests):
                        request=a.run/f'request_{sequence}.npz'
                        busy.set()
                        shared.write(sequence,min(stamps),frames['main'][1],frames['left_wrist'][1],model_state,state['qpos_rad'])
                        archive_futures.append(archiver.submit(archive_request,request,frames['main'][1].copy(),frames['left_wrist'][1].copy(),
                                               model_state.astype(np.float32).copy(),np.asarray(state['qpos_rad']).copy()))
                        work.put_nowait(dict(sequence=sequence,input_path=str(request),observation_ns=min(stamps),
                                             session=state.get('session'),generation=state.get('generation'),
                                             prompt=a.prompt,queued_ns=time.time_ns()))
                        stats['policy_requests']+=1;last_request=time.monotonic()
            while not responses.empty():
                response=responses.get_nowait()
                record_response(response)
            next_tick+=.005
            time.sleep(max(0.,next_tick-time.monotonic()))
        deadline=time.monotonic()+5
        while len(stats['policy_responses'])<stats['policy_requests'] and time.monotonic()<deadline:
            try:record_response(responses.get(timeout=.1))
            except queue.Empty:pass
        stats['passed']=policy_response_check(stats,bool(a.deployment_context))
        ages=[r['observation_age_at_response_ms'] for r in stats['policy_responses']]
        stats['latency_qualification']=dict(samples=len(ages),fresh_responses=sum(0<=age<=200 for age in ages),
            scope='legacy_200ms_benchmark_only_not_current_600ms_deployment_admission',
            median_ms=float(np.median(ages)) if ages else None,p95_ms=float(np.percentile(ages,95)) if ages else None,
            maximum_ms=max(ages) if ages else None,passed=bool(len(ages)>=10 and np.percentile(ages,95)<=200))
    except Exception as exc:stats['error']=repr(exc)
    finally:
        stop.set()
        if rpc is not None:
            try:rpc.stdin.close();rpc.wait(timeout=2)
            except Exception:rpc.terminate();rpc.wait(timeout=3)
        if worker:worker.join(timeout=2)
        archiver.shutdown(wait=True)
        for future in archive_futures:
            try:future.result()
            except Exception as exc:stats['error']=repr(exc);stats['passed']=False
        shared.close()
        if proposal_thread:
            proposals.put_nowait(None);proposal_thread.join(timeout=5)
            if proposal_thread.is_alive() or any(r.get('error') for r in proposal_results):
                stats['passed']=False;stats['proposal_error']='Proposal processing incomplete or failed'
        for stream in streams.values():
            try:stream.close()
            except Exception as exc:stats['error']=repr(exc);stats['passed']=False
        if state_thread:state_thread.join(timeout=1)
        if reader is not None:reader[1].close()
        if audit_thread:audit_thread.join(timeout=1)
        if audit_socket:audit_socket.close()
        stats['can_frame_audit']=audit
        if audit['unexpected_local_frames'] or audit['error']:stats['passed']=False
        stats['cameras']={v:s.summary() for v,s in streams.items()}
        (a.run/'observation_events.jsonl').write_text(''.join(json.dumps(e)+'\n' for e in events))
        (a.run/'summary.json').write_text(json.dumps(stats,indent=2))
    print(json.dumps(stats),flush=True)
    return 0 if stats['passed'] else 1


if __name__=='__main__':raise SystemExit(main())
