"""有界、独立进程的can1查询发布者；只读能力不含电机控制或看门狗。"""
import datetime
import json
import multiprocessing as mp
from pathlib import Path
import time
import uuid


def run_query_owner(manifest,output,session,stop,ready,*,maximum_s=75.,
                    modules_factory=None,device_factory=None,link_reader=None):
    """所有普通CAN I/O只在此进程；主进程相机/网络忙时不阻塞查询节拍。"""
    from native_can import NativeLeftDevice,NativePermit,native_modules
    from can_preflight import link_state
    from runtime_services import BoundedRecorder,OwnerLease
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    summary=dict(schema='pi05_readonly_publisher_v1',passed=False,session=session,
        recorded_at_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
        hardware_control=False,execution_eligible=False,control_frames_transmitted=0,
        right_arm_read=False,right_arm_commanded=False,can_opened=False,
        source_timestamp_not_rewritten=True,distinct_snapshots=0,error=None,close_errors=[])
    device=None;lease=None;records=None;sent_ready=False;epoch=uuid.uuid4().hex
    try:
        if not 1<=maximum_s<=90:raise ValueError('Bounded query publisher requires1-90seconds')
        # SDK新对象的计数会清零；还必须检查内核驱动状态，不能接管既有ERROR-PASSIVE。
        summary['link_before']=(link_reader or link_state)()
        link=summary['link_before']
        if ('UP' not in link.get('flags',[]) or
                link.get('linkinfo',{}).get('info_data',{}).get('state')!='ERROR-ACTIVE'):
            raise RuntimeError('CAN1 must be UP and ERROR-ACTIVE before read-only publication')
        modules=(modules_factory or native_modules)(manifest)
        lease=OwnerLease(modules['root']/'left_arm_commissioning/can1-control.lock');lease.acquire()
        records=BoundedRecorder(output/'readonly_events.jsonl')
        device=(device_factory or NativeLeftDevice)(modules,NativePermit(modules['plan']['plan_sha256']))
        device.attach(epoch,lease);summary['modes']=device.modes
        if device.modes!=[1]*8:raise ValueError('Expected existing eight MIT modes; no mode written')
        summary['bus_before']=device.bus_status();started=time.monotonic();last=None;maximum_age=0.
        low=None;high=None
        while not stop.is_set():
            if time.monotonic()-started>=maximum_s:raise TimeoutError('Query publisher reached its fixed deadline')
            records.health();state=device.snapshot(epoch);now=time.time_ns()
            age=(now-state['timestamp_ns'])/1e6
            if not 0<=age<=100:raise ValueError('Query owner feedback expired')
            if state['motor_status_codes']!=[0]*8:raise ValueError('Enabled/faulted motor detected; no takeover or automatic disable')
            if state['timestamp_ns']!=min(state['axis_timestamp_ns']):raise ValueError('Invalid oldest-axis kernel source timestamp')
            import numpy as np
            q=np.asarray(state['qpos_rad']);values=np.asarray(state['qpos_rad']+state['qvel_rad_s']+state['qtorque_nm'])
            if q.shape!=(8,) or not np.isfinite(values).all():raise ValueError('Invalid eight-axis query feedback')
            if state['timestamp_ns']!=last:
                state.update(owner='openarm_left_runtime',session=session,generation=0,
                    phase='disabled_readonly',hardware_control=False,execution_eligible=False)
                records.emit('native_readonly_feedback',now,dict(feedback=state,actual_reached=None,query_only=True))
                summary['distinct_snapshots']+=1;summary.setdefault('initial',state);summary['final']=state
                maximum_age=max(maximum_age,age);low=q.copy() if low is None else np.minimum(low,q)
                high=q.copy() if high is None else np.maximum(high,q);last=state['timestamp_ns']
            latest=output/'feedback_latest.json'
            # ready只代表文件已由后台记录者原子发布，不能用内存采样替代读者可用状态。
            if not sent_ready and latest.exists():
                ready.send(dict(ready=True,session=session,feedback_file=str(latest.resolve())))
                sent_ready=True;ready.close()
            stop.wait(.005)
        summary.update(passed=summary['distinct_snapshots']>=10,bus_after=device.bus_status(),
            maximum_publish_feedback_age_ms=maximum_age,joint_ranges_rad=(high-low).tolist() if low is not None else None,
            native_feedback_metrics=dict(device.feedback.metrics))
    except Exception as exc:summary['error']=repr(exc)
    finally:
        try:
            summary['link_after']=(link_reader or link_state)()
            if summary['link_after'].get('linkinfo',{}).get('info_data',{}).get('state')!='ERROR-ACTIVE':
                summary['passed']=False
        except Exception as exc:summary['close_errors'].append('link inspection: '+repr(exc))
        if device is not None:
            summary['can_opened']=device.can_opened
            try:device.close(epoch)
            except Exception as exc:summary['close_errors'].append(repr(exc))
            if device.audit is not None:
                counts=dict(device.audit.counts);summary['frame_audit']=dict(counts=counts,unexpected=device.audit.unexpected,
                    can_errors=getattr(device.audit,'can_errors',[]))
                summary['control_frames_transmitted']=sum(counts.get(k,0) for k in ('mit','enable','disable'))
                if device.audit.unexpected or summary['control_frames_transmitted']:summary['passed']=False
        if records is not None:
            try:records.close()
            except Exception as exc:summary['close_errors'].append(repr(exc))
        if lease is not None:lease.release()
        if summary['close_errors']:summary['passed']=False
        with (output/'summary.json').open('x',encoding='utf-8') as f:json.dump(summary,f,ensure_ascii=False,indent=2,allow_nan=False)
        if not sent_ready:
            try:ready.send(dict(ready=False,error=summary['error'] or 'No fresh feedback published'))
            finally:ready.close()
    return summary


class ReadonlyOwnerProcess:
    def __init__(self,manifest,output,session):
        self.output=Path(output);self.session=session;ctx=mp.get_context('spawn')
        self.stop=ctx.Event();self.receive,send=ctx.Pipe(duplex=False)
        self.process=ctx.Process(target=run_query_owner,args=(str(manifest),str(output),session,self.stop,send),name='can1-query-owner')
        self.send=send;self.started=False
    def start(self):
        self.process.start();self.started=True;self.send.close()
        if not self.receive.poll(15.):raise TimeoutError('Read-only owner readiness timed out')
        result=self.receive.recv()
        if not result.get('ready'):raise RuntimeError('Read-only owner startup failed: '+str(result))
        self.receive.close();return result
    def fault(self):
        return None if self.process.is_alive() else 'Read-only owner process exited; see owner/summary.json'
    def close(self):
        self.stop.set()
        if self.started:
            self.process.join(timeout=3.)
            if self.process.is_alive():
                self.process.terminate();self.process.join(timeout=2.)
                raise RuntimeError('Read-only owner did not close cleanly; no automatic restart')
        else:self.send.close()
        self.receive.close()
        path=self.output/'summary.json'
        if not path.exists():raise RuntimeError('Missing read-only owner final summary')
        return json.loads(path.read_text())
