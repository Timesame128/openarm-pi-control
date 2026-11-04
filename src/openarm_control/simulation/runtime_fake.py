"""只在内存模拟左侧8轴；本模块没有SDK、Socket或实机创建入口。"""
import multiprocessing as mp
import time


class PartialFakeSend(RuntimeError):
    def __init__(self,message,completed):super().__init__(message);self.completed=completed


class FakeBus:
    def __init__(self,home,context=None):
        ctx=context or mp.get_context('spawn')
        self.lock=ctx.RLock();self.q=ctx.Array('d',home,lock=False);self.enabled=ctx.Array('i',[0]*8,lock=False)
        self.fenced=ctx.Value('i',0);self.trip_reason=ctx.Value('i',0);self.emergency_count=ctx.Value('i',0)
        self.emergency_failure=ctx.Value('i',0)
        self.worker_sdk_imported=ctx.Value('i',0)
    def emergency_disable(self,reason):
        with self.lock:
            self.fenced.value=1;self.trip_reason.value=reason
            self.emergency_count.value+=1
            if not self.emergency_failure.value:
                for i in range(8):self.enabled[i]=0


class FakeLeftDevice:
    mode='fake_only';interface='can1';right_arm_accesses=0
    def __init__(self,bus,clock,*,response_model=None):
        self.bus=bus;self.clock=clock;self.epoch=None;self.modes=[1]*8;self.closed=False
        self.enable_calls=0;self.disable_calls=0;self.read_calls=0;self.fake_frames=0;self.preload_frames=0
        self.fail_send_at=None;self.fail_enable=False;self.fail_disable=False;self.stale=False;self.read_error=False
        self.before_packet=None
        self.response_model=response_model
    def attach(self,epoch,lease):
        if lease.file is None or self.epoch is not None:raise RuntimeError('Device requires one exclusive owner')
        self.epoch=epoch
    def _owner(self,epoch):
        if self.closed or epoch!=self.epoch:raise RuntimeError('Foreign or closed fake device owner')
    def snapshot(self,epoch):
        self._owner(epoch);self.read_calls+=1
        if self.read_error:raise RuntimeError('Injected feedback read error')
        with self.bus.lock:q=list(self.bus.q);status=list(self.bus.enabled)
        stamp=self.clock.wall_ns()-(101_000_000 if self.stale else 1_000_000)
        state=dict(timestamp_ns=stamp,axis_timestamp_ns=[stamp]*8,interface='can1',
            qpos_rad=q,qvel_rad_s=[0.]*8,qtorque_nm=[0.]*8,motor_status_codes=status,
            mos_temperature_c=[25]*8,rotor_temperature_c=[25]*8,
            provenance='synthetic_ideal_zero_load_not_physical')
        if self.response_model is not None:state.update(self.response_model.feedback())
        return state
    def enable(self,epoch):
        self._owner(epoch);self.enable_calls+=1
        with self.bus.lock:
            if self.bus.fenced.value:raise RuntimeError('Watchdog revoked the owner')
            for i in range(8):self.bus.enabled[i]=1
        if self.fail_enable:raise RuntimeError('Injected ambiguous enable failure')
    def disable(self,epoch):
        self._owner(epoch);self.disable_calls+=1
        if self.fail_disable:raise RuntimeError('Injected disable failure')
        with self.bus.lock:
            for i in range(8):self.bus.enabled[i]=0
    def send(self,epoch,packets,gate,*,preload=False):
        self._owner(epoch)
        if [p['motor_id'] for p in packets]!=list(range(1,9)):raise ValueError('Complete left vector required')
        completed=0
        for i,packet in enumerate(packets):
            try:
                if self.before_packet:self.before_packet(i)
                gate()
                with self.bus.lock:
                    if self.bus.fenced.value:raise RuntimeError('Watchdog fenced late/resumed sender')
                    if preload and any(self.bus.enabled):raise RuntimeError('Preload requires all disabled')
                    if not preload and list(self.bus.enabled)!=[1]*8:raise RuntimeError('Enabled handshake lost')
                    if self.fail_send_at==i:raise RuntimeError('Injected partial fake burst failure')
                    if len(bytes.fromhex(packet['payload_hex']))!=8:raise ValueError('Invalid audited SDK payload')
                    if preload and (packet['decoded_kp']!=0 or packet['decoded_kd']!=0):
                        raise ValueError('Nonzero gain preload refused')
                    if not preload:self.bus.q[i]=packet['decoded_position_rad']
                    completed+=1
                    if preload:self.preload_frames+=1
                    else:self.fake_frames+=1
            except Exception as exc:raise PartialFakeSend(str(exc),completed) from exc
        if self.response_model is not None and not preload:
            try:
                q=self.response_model.accept(packets,self.clock.wall_ns())
                with self.bus.lock:
                    for i in range(8):self.bus.q[i]=q[i]
            except Exception as exc:raise PartialFakeSend('Synthetic response failed: '+str(exc),completed) from exc
        return dict(fake_frames_accepted=completed,actual_can_frames=0,transport='fake_only')
    def close(self,epoch):self._owner(epoch);self.closed=True


def watchdog_worker(receive,ready,bus):
    """独立进程；只具有假总线紧急停用能力，不读反馈、不发送正常控制。"""
    import sys
    bus.worker_sdk_imported.value=int('openarm_can' in sys.modules)
    last=time.monotonic();reason=0;disarmed=False;ready.set()
    try:
        while True:
            if receive.poll(.02):
                try:message=receive.recv_bytes()
                except EOFError:reason=1;break
                if message==b'Q':disarmed=True;return
                if message!=b'H':reason=3;break
                last=time.monotonic()
            if time.monotonic()-last>.4:reason=2;break
    except (EOFError,BrokenPipeError,OSError):reason=1
    finally:
        # Windows的poll本身可抛BrokenPipeError；任何非明确Q的退出都必须
        # 尝试后备停用，不能让异常路径带着reason=0跳过finally中的保护。
        if not disarmed:
            reason=reason or 3
            for _ in range(3):bus.emergency_disable(reason);time.sleep(.02)
        receive.close()


class ProcessWatchdog:
    def __init__(self,bus):self.bus=bus;self.process=None;self.pipe=None
    def start(self):
        if self.process is not None:raise RuntimeError('Watchdog cannot restart')
        ctx=mp.get_context('spawn');receive,send=ctx.Pipe(duplex=False);ready=ctx.Event()
        self.process=ctx.Process(target=watchdog_worker,args=(receive,ready,self.bus),name='left-fake-watchdog')
        self.process.start();receive.close();self.pipe=send
        if not ready.wait(5.) or not self.process.is_alive():raise RuntimeError('Independent watchdog not ready')
        self.beat()
    def health(self):
        if self.process is None or not self.process.is_alive() or self.bus.fenced.value:
            raise RuntimeError('Independent watchdog unhealthy or owner fenced')
    def beat(self):self.health();self.pipe.send_bytes(b'H')
    def finish(self,disabled_confirmed):
        if self.pipe is not None:
            with self.bus.lock:
                disabled_confirmed=bool(disabled_confirmed and list(self.bus.enabled)==[0]*8)
            # Q只在唯一所有者已确认新鲜八轴停用时发送；否则EOF触发后备停用。
            if disabled_confirmed and self.process.is_alive() and not self.bus.fenced.value:
                self.pipe.send_bytes(b'Q')
            self.pipe.close();self.pipe=None
        if self.process is not None:
            self.process.join(2.)
            if self.process.is_alive():raise RuntimeError('Watchdog did not finish')
