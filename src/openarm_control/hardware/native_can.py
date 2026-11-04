"""真实can1适配：同一SDK/NativeFeedback所有者；只读权限不能运动或停用电机。"""
from collections import Counter
import gc
import hashlib
import importlib
import multiprocessing as mp
import os
from pathlib import Path
import socket
import struct
import time

from openarm_control.simulation.runtime_fake import PartialFakeSend


class NativePermit:
    """只读入口固定使用read_only。live只能由具体有效的硬件方案显式构建。"""
    def __init__(self,plan_sha256,*,authorization=None,scene_sha256=None,now=time.time):
        self.plan_sha256=plan_sha256;self.authorization=authorization;self.scene_sha256=scene_sha256;self.now=now
        if authorization is not None:self.require('enable')
    @property
    def read_only(self):return self.authorization is None
    def require(self,action):
        if action=='query':return
        if self.read_only:raise PermissionError('Read-only CAN capability prohibits '+action)
        a=self.authorization
        if (a.get('hardware_execution_authorized') is not True or a.get('operator_present_and_path_clear') is not True
                or a.get('plan_sha256')!=self.plan_sha256 or a.get('scene_sha256')!=self.scene_sha256
                or not isinstance(self.scene_sha256,str) or len(self.scene_sha256)!=64
                or a.get('scope')!='continuous_left_runtime' or a.get('right_arm_commanded') is not False):
            raise PermissionError('Native runtime requires a concrete reviewed hardware scope')
        # 已启动的几何故障承载和停用允许越过期限；新使能／策略MIT仍受原期限约束。
        if action not in ('disable','geometry_hold') and not self.now()<a.get('expires_at_unix',0)<=self.now()+900:
            raise PermissionError('Native runtime authorization expired or unbounded')


class NativeFence:
    def __init__(self):
        ctx=mp.get_context('spawn');self.fenced=ctx.Value('i',0);self.trip_reason=ctx.Value('i',0)
        self.emergency_count=ctx.Value('i',0);self.worker_sdk_imported=ctx.Value('i',0)
        self.emergency_errors=ctx.Value('i',0);self.off_verified_ns=ctx.Value('q',0)


def packet_bytes(packet):return int(packet.send_can_id),bytes(packet.data)


def restore_mit_params(packet,motor,oa):
    """从审计字节回到SDK参数的量化格内点，并逐字节证明再次编码完全一致。"""
    b=bytes.fromhex(packet['payload_hex'])
    if len(b)!=8 or int(packet['can_id'])!=int(motor.get_send_can_id()):raise ValueError('Wrong audited MIT packet identity')
    codes=[(b[0]<<8)|b[1],(b[2]<<4)|(b[3]>>4),((b[3]&15)<<8)|b[4],(b[5]<<4)|(b[6]>>4),((b[6]&15)<<8)|b[7]]
    lim=oa.Motor.get_limit_param(motor.get_motor_type()) if hasattr(motor,'get_motor_type') else None
    if lim is None:raise ValueError('SDK motor type is required for exact packet restoration')
    def inside(code,lo,hi,bits):
        levels=(1<<bits)-1
        return hi if code==levels else lo+(code+.25)*(hi-lo)/levels
    q=inside(codes[0],-lim.pMax,lim.pMax,16);v=inside(codes[1],-lim.vMax,lim.vMax,12)
    kp=inside(codes[2],0.,500.,12);kd=inside(codes[3],0.,5.,12);tau=inside(codes[4],-lim.tMax,lim.tMax,12)
    param=oa.MITParam(kp,kd,q,v,tau)
    encoded=oa.CanPacketEncoder.create_mit_control_command(motor,param)
    if packet_bytes(encoded)!=(packet['can_id'],b):raise ValueError('Restored SDK MIT bytes differ from the audited vector')
    return param


class QueryFrameAudit:
    """被动监视同一所有者的本机帧；只读时只允许官方状态/模式查询。"""
    def __init__(self,*,read_only=True,sock=None):
        self.read_only=read_only;self.counts=Counter();self.unexpected=[];self.can_errors=[]
        self.sock=sock or socket.socket(socket.AF_CAN,socket.SOCK_RAW,socket.CAN_RAW)
        if sock is None:
            try:
                self.sock.setsockopt(socket.SOL_CAN_RAW,socket.CAN_RAW_FD_FRAMES,1)
                self.sock.setsockopt(socket.SOL_CAN_RAW,socket.CAN_RAW_RECV_OWN_MSGS,1)
                # Ubuntu Python未导出ERR_FILTER；本机linux/can/raw.h确认UAPI值为2。
                # 保留错误帧订阅，不能因Python缺常量而静默省略监视。
                self.sock.setsockopt(socket.SOL_CAN_RAW,getattr(socket,'CAN_RAW_ERR_FILTER',2),struct.pack('=I',socket.CAN_ERR_MASK))
                self.sock.bind(('can1',));self.sock.setblocking(False)
            except Exception:
                self.sock.close();raise
    @staticmethod
    def classify(ident,data):
        if ident==0x7ff and len(data)==8 and data[0] in range(1,9) and data[1:]==b'\x00\xcc\x00\x00\x00\x00\x00':return 'state_query'
        if ident==0x7ff and len(data)==8 and data[0] in range(1,9) and data[1:]==b'\x00\x33\x0a\x00\x00\x00\x00':return 'mode_query'
        if ident in range(1,9) and len(data)==8:
            if data==b'\xff'*7+b'\xfc':return 'enable'
            if data==b'\xff'*7+b'\xfd':return 'disable'
            if data[:7]==b'\xff'*7:return 'prohibited_special_command'
            return 'mit'
        return 'unexpected'
    def observe(self,frame,flags):
        if len(frame)<16:raise ValueError('Short CAN audit frame')
        ident,length=struct.unpack_from('=IB',frame);data=frame[8:8+length]
        if ident&socket.CAN_ERR_FLAG:
            # 保留驱动错误类/原始数据；不能把故障只压成一句文字，也不能静默忽略。
            detail=dict(can_id=ident,payload_hex=data.hex(),flags=flags)
            self.can_errors.append(detail);self.counts['can_error_frames']+=1
            raise ValueError('CAN error frame observed: '+repr(detail))
        if flags&(socket.MSG_TRUNC|socket.MSG_CTRUNC):raise ValueError('Truncated CAN audit frame')
        if not flags&socket.MSG_DONTROUTE:
            self.counts['remote_frames']+=1;return
        kind=self.classify(ident,data);self.counts[kind]+=1
        if kind in ('unexpected','prohibited_special_command') or self.read_only and kind not in ('state_query','mode_query'):
            self.unexpected.append(dict(can_id=ident,payload_hex=data.hex(),kind=kind))
            raise ValueError('Prohibited local CAN frame observed: '+kind)
    def drain(self,*,max_frames=64):
        if max_frames not in (64,256):raise ValueError('Unreviewed audit receive bound')
        for _ in range(max_frames):
            try:frame,_,flags,_=self.sock.recvmsg(72,128)
            except BlockingIOError:return
            self.observe(frame,flags)
        raise ValueError('Bounded CAN audit receive work exceeded')
    def close(self):self.sock.close()


def native_modules(manifest):
    from openarm_control.servo.encode_only import frozen_components
    modules=frozen_components(manifest)
    for name in ('native_feedback','can_health'):
        module=importlib.import_module(name)
        if Path(module.__file__).resolve()!=(modules['source']/(name+'.py')).resolve():raise ValueError('Foreign native component')
        modules[name]=module
    reader=importlib.import_module('read_feedback')
    if Path(reader.__file__).resolve()!=(modules['root']/'read_feedback.py').resolve():raise ValueError('Foreign reader implementation')
    modules['read_feedback']=reader
    return modules


def startup_feedback(module,reader,*,continuous=False):
    """Keep the frozen decoder/64-frame bound; filter only a disabled epoch.

    Filtering AFTER latest() is too late: it rejects an old queued frame's
    age before the caller can inspect the epoch stamp. Validate every frame
    with the original parser, then discard pre-epoch samples BEFORE latest()
    checks completeness/freshness. Never catch its general ValueError, alter
    kernel stamps, or use this path to recover an active control deadline.
    """
    class DisabledEpochFeedback(module.NativeFeedback):
        def __init__(self):
            super().__init__(reader,use_control_replies=False)
            self.disabled_epoch_ns=None
            self.metrics.update(disabled_epoch_starts=0,discarded_pre_epoch_samples=0)
        def begin_disabled_epoch(self,stamp):
            if type(stamp) is not int or stamp<=0:raise ValueError('Invalid disabled epoch timestamp')
            self.samples.clear();self.disabled_epoch_ns=stamp
            self.metrics['disabled_epoch_starts']+=1
        def end_disabled_epoch(self):self.disabled_epoch_ns=None
        def _frame(self,frame,ancillary):
            super()._frame(frame,ancillary)
            if self.disabled_epoch_ns is None:return
            # At most eight entries; the enclosing frozen receive loop still
            # accepts at most64 frames per call, including discarded frames.
            for axis,(stamp,value) in list(self.samples.items()):
                if stamp<self.disabled_epoch_ns:
                    del self.samples[axis];self.metrics['discarded_pre_epoch_samples']+=1
                elif value['status']!=0:
                    raise ValueError('Enabled/faulted reply during disabled startup handshake')
    if continuous:
        from openarm_control.hardware.feedback_receive import continuous_feedback
        return continuous_feedback(DisabledEpochFeedback)
    return DisabledEpochFeedback()


class NativeSDKBackend:
    """构造一次既有OpenArm+monitor；空control_modes确保不写控制模式。"""
    def __init__(self,modules):
        import openarm_can as oa
        self.oa=oa;self.modules=modules;self.reader=modules['read_feedback'].open_reader('can1')
        self.arm,self.monitor=self.reader;self.motors=self.arm.get_arm().get_motors()
        self.continuous_receiver=True
    def modes(self):
        self.arm.set_callback_mode_all(self.oa.CallbackMode.PARAM)
        self.arm.query_param_all(10);deadline=time.monotonic()+.25
        while True:
            # SDK的get_motors()返回值副本；接收后必须重新取得，构造时的副本不会更新。
            self.arm.recv_all(0);values=[int(m.get_param(10)) for m in self.arm.get_arm().get_motors()]
            if len(values)==8 and all(v>=0 for v in values):break
            if time.monotonic()>deadline:raise ValueError('Fresh mode replies incomplete: '+repr(values))
            time.sleep(.002)
        self.arm.set_callback_mode_all(self.oa.CallbackMode.STATE)
        while True:
            try:self.monitor.recv(72)
            except BlockingIOError:break
        return values
    def close(self):
        self.monitor.close();self.motors=[];self.reader=None;self.arm=None;gc.collect()


class NativeLeftDevice:
    mode='native_can1';interface='can1';right_arm_accesses=0
    def __init__(self,modules,permit,*,backend_factory=NativeSDKBackend,audit_factory=QueryFrameAudit):
        self.modules=modules;self.permit=permit;self.backend_factory=backend_factory;self.audit_factory=audit_factory
        self.backend=None;self.audit=None;self.feedback=None;self.epoch=None;self.closed=False;self.modes=[];self.can_opened=False
        self.bus=NativeFence();self.fake_frames=0;self.preload_frames=0;self.actual_frames=0
        self.read_calls=0;self.enable_calls=0;self.disable_calls=0;self.control_replies=False;self.state_barrier_ns=0
        self.last_control_reply_barrier_ns=0
        self.geometry_hold_epoch=None
    def require_live(self):self.permit.require('enable')
    def attach(self,epoch,lease):
        expected=(self.modules['root']/'left_arm_commissioning/can1-control.lock').resolve()
        if lease.file is None or lease.file.closed or lease.path.resolve()!=expected or self.epoch is not None:
            raise PermissionError('Native device requires the existing canonical exclusive can1 owner lease')
        self.epoch=epoch
        try:
            self.audit=self.audit_factory(read_only=self.permit.read_only)
            self.can_opened=True
            self.backend=self.backend_factory(self.modules)
            self.modes=self.backend.modes();self.audit.drain()
            if getattr(self.backend,'continuous_receiver',False):
                self.feedback=startup_feedback(self.modules['native_feedback'],self.backend.reader,continuous=True)
            else:self.feedback=startup_feedback(self.modules['native_feedback'],self.backend.reader)
            self.modules['can_health'].require_healthy(self.backend.arm,'native_attach')
        except Exception:self.close(epoch);raise
    def _check(self,epoch,action):
        if self.closed or epoch!=self.epoch or self.backend is None:raise RuntimeError('Wrong/closed native owner')
        if self.geometry_hold_epoch is not None and action=='enable':raise RuntimeError('Geometry hold cannot enable or restart')
        self.permit.require('geometry_hold' if action=='mit' and self.geometry_hold_epoch==epoch else action)
        if action in ('enable','mit') and self.bus.fenced.value:raise RuntimeError('Independent watchdog revoked native sender')
    def begin_geometry_hold(self,epoch):
        self._check(epoch,'query')
        if not self.enable_calls or not self.control_replies or self.bus.fenced.value:
            raise ValueError('Geometry hold requires this already enabled healthy native owner')
        self.geometry_hold_epoch=epoch
    def begin_disabled_handshake(self,epoch):
        """Discard ONLY the pre-enable cache after slow camera/process setup.

        Replies must have new kernel stamps. This cannot recover a live missed
        deadline: even a zero-gain preload or any enable makes it unavailable.
        """
        self._check(epoch,'query')
        if self.control_replies or self.enable_calls or self.actual_frames or not self.bus.off_verified_ns.value:
            raise ValueError('Fresh disabled handshake is only available before preload/enable')
        self.state_barrier_ns=time.time_ns()
        self.feedback.begin_disabled_epoch(self.state_barrier_ns)
    def _drain_audit(self):
        # Stop emits repeated disable bursts plus their mirrored replies.
        # Only AFTER disable, bound this larger finite cleanup batch at256.
        # Active control retains the original64-frame work limit.
        self.audit.drain(max_frames=256 if self.disable_calls else 64)

    def idle_feedback_lead_ns(self):
        if not self.control_replies or not hasattr(self.feedback,'request_active_state'):return 0
        return round((self.feedback.reply_window_s()+2*self.feedback.burst_guard_s)*1e9)

    def refresh_feedback_in_idle(self,epoch,control_deadline_ns):
        """Use existing idle time for measured state; do not delay a control tick."""
        self._check(epoch,'query')
        if not self.control_replies or not hasattr(self.feedback,'request_active_state'):return False
        f=self.feedback;window=f.reply_window_s();guard=f.burst_guard_s;now=time.monotonic()
        if control_deadline_ns/1e9-now<window+guard:return False
        if f.last_control_end is not None and now-f.last_control_end<guard:return False
        if f.last_request is not None and now-f.last_request<.020:return False
        barrier=f.request_active_state('idle_refresh')
        deadline=min(control_deadline_ns/1e9-guard,time.monotonic()+window)
        while True:
            try:
                state=f.latest()
                if min(state['axis_timestamp_ns'])>=barrier:
                    self.last_control_reply_barrier_ns=barrier
                    f.metrics['idle_refresh_complete']=f.metrics.get('idle_refresh_complete',0)+1
                    self._drain_audit();self.modules['can_health'].require_healthy(self.backend.arm,'idle_state_refresh')
                    return True
            except self.modules['native_feedback'].IncompleteFeedback:pass
            except ValueError as exc:
                if not str(exc).startswith('Local feedback expired:'):raise
            if time.monotonic()>=deadline:
                # Preserve actual stamps. The next normal snapshot still
                # applies all original completeness/age/recovery checks.
                f.metrics['idle_refresh_incomplete']=f.metrics.get('idle_refresh_incomplete',0)+1
                return False
            f.wait_update(min(.001,max(0.,deadline-time.monotonic())))

    def snapshot(self,epoch):
        self._check(epoch,'query');self.read_calls+=1;deadline=time.monotonic()+.25
        if self.control_replies:
            window=getattr(self.feedback,'reply_window_s',lambda:.010)()
            began=time.monotonic();deadline=began+window;recovery=False;last_error=None
            normal_deadline=min(deadline,(self.feedback.last_control_end or began)+window)
            barrier=self.last_control_reply_barrier_ns
            while True:
                try:
                    state=self.feedback.latest()
                    if min(state['axis_timestamp_ns'])>=barrier:
                        if recovery:self.feedback.metrics['recovered_vectors']+=1
                        break
                except self.modules['native_feedback'].IncompleteFeedback:pass
                except ValueError as exc:
                    if not str(exc).startswith('Local feedback expired:'):raise
                    last_error=str(exc)
                now=time.monotonic()
                if not recovery and now>=normal_deadline and hasattr(self.feedback,'request_recovery'):
                    barrier=self.feedback.request_recovery();recovery=True
                    self.last_control_reply_barrier_ns=barrier
                    deadline=min(began+2*window,time.monotonic()+window)
                elif now>=deadline:
                    self.feedback.metrics['reply_timeouts']=self.feedback.metrics.get('reply_timeouts',0)+1
                    missing=(self.feedback.missing_axes(barrier) if hasattr(self.feedback,'missing_axes') else
                        [i+1 for i,t in enumerate(state['axis_timestamp_ns']) if t<barrier] if 'state' in locals() else list(range(1,9)))
                    raise ValueError('Current MIT feedback vector incomplete after'+str(round(window*1000))+
                        'ms receive window; missing_axes='+repr(missing)+'; recovery_query='+str(recovery)+
                        ('; '+last_error if last_error else ''))
                wait=max(0.,min(.001,deadline-time.monotonic()))
                if hasattr(self.feedback,'wait_update'):self.feedback.wait_update(wait)
                else:time.sleep(wait)
            self._drain_audit()
            self.modules['can_health'].require_healthy(self.backend.arm,'native_control_reply')
            state['provenance']='native_kernel_timestamp_can1'
            return state
        while True:
            self.feedback.request_if_due()
            try:
                state=self.feedback.latest()
                if state['timestamp_ns']>=self.state_barrier_ns:break
            except self.modules['native_feedback'].IncompleteFeedback:pass
            if time.monotonic()>deadline:raise ValueError('Fresh native state handshake timed out')
            self._drain_audit();time.sleep(.002)
        self._drain_audit();self.modules['can_health'].require_healthy(self.backend.arm,'native_snapshot')
        self.feedback.end_disabled_epoch()
        state['provenance']='native_kernel_timestamp_can1'
        self.bus.off_verified_ns.value=state['timestamp_ns'] if state['motor_status_codes']==[0]*8 else 0
        return state
    def enable(self,epoch):
        self._check(epoch,'enable');self.enable_calls+=1
        self.feedback.end_disabled_epoch()
        self.backend.arm.enable_all();self.state_barrier_ns=time.time_ns()
        self.feedback.use_control_replies=False;self.feedback.last_control_end=time.monotonic()
        self.control_replies=False
        self.modules['can_health'].require_healthy(self.backend.arm,'native_enable')
    def disable(self,epoch):
        self._check(epoch,'disable');self.disable_calls+=1
        self.geometry_hold_epoch=None
        self.feedback.end_disabled_epoch()
        self.backend.arm.disable_all();self.state_barrier_ns=time.time_ns()
        self.feedback.use_control_replies=False;self.feedback.last_control_end=time.monotonic()
        self.control_replies=False
        self.modules['can_health'].require_healthy(self.backend.arm,'native_disable')
    def send(self,epoch,packets,gate,*,preload=False):
        self._check(epoch,'mit')
        if [p['motor_id'] for p in packets]!=list(range(1,9)):raise ValueError('Complete native left vector required')
        oa=self.backend.oa
        if any(QueryFrameAudit.classify(p['can_id'],bytes.fromhex(p['payload_hex']))!='mit' for p in packets):
            raise ValueError('Special commands cannot enter a native MIT vector')
        # 所有八包先恢复并证明一致，不能发了前几包才发现后面字节不匹配。
        params=[restore_mit_params(p,m,oa) for p,m in zip(packets,self.backend.motors)]
        if preload and any(p['decoded_kp']!=0 or p['decoded_kd']!=0 for p in packets):raise ValueError('Nonzero native preload')
        self.feedback.end_disabled_epoch()
        self.feedback.before_control();completed=0;burst_wall_ns=time.time_ns()
        if hasattr(self.feedback,'expect_reply'):self.feedback.expect_reply(burst_wall_ns)
        for i,param in enumerate(params):
            try:
                self._check(epoch,'mit');gate();self._check(epoch,'mit')
                before=self.modules['can_health'].bus_status(self.backend.arm)['writes_ok']
                self.backend.arm.get_arm().mit_control_one(i,param)
                status=self.modules['can_health'].bus_status(self.backend.arm)
                if status['writes_ok']!=before+1:raise RuntimeError('SDK native write not confirmed')
                completed+=1;self.actual_frames+=1
                if not status['healthy']:raise RuntimeError('SDK bus became unhealthy after confirmed submission')
            except Exception as exc:raise PartialFakeSend(str(exc),completed) from exc
        try:
            self.feedback.control_sent();self.feedback.use_control_replies=not preload;self.control_replies=not preload;self._drain_audit()
            if not preload:self.last_control_reply_barrier_ns=burst_wall_ns
        except Exception as exc:raise PartialFakeSend(str(exc),completed) from exc
        return dict(frames_submitted_to_socket=completed,actual_can_frames=completed,
                    hardware_acknowledged=False,transport='native_can1',feedback_is_execution_evidence=False)
    def create_watchdog(self):
        self.require_live()
        from openarm_control.hardware.native_watchdog import NativeProcessWatchdog
        return NativeProcessWatchdog(self.bus)
    def bus_status(self):return self.modules['can_health'].bus_status(self.backend.arm)
    def close(self,epoch):
        if self.closed:return
        if self.epoch!=epoch:raise RuntimeError('Wrong native close owner')
        if self.feedback is not None and hasattr(self.feedback,'close_receiver'):self.feedback.close_receiver()
        self.final_feedback_metrics=dict(getattr(self.feedback,'metrics',{}))
        if self.backend is not None:
            try:self.final_bus_status=self.bus_status()
            except Exception as exc:self.final_bus_status=dict(error=repr(exc))
        # 只读关闭绝不调用disable。先释放SDK，再审计析构阶段，最后关闭被动监视。
        self.feedback=None
        if self.backend is not None:self.backend.close();self.backend=None
        try:
            if self.audit is not None:time.sleep(.01);self._drain_audit()
        finally:
            if self.audit is not None:self.audit.close()
            self.closed=True
