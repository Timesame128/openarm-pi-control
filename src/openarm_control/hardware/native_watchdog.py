"""真实运行的独立紧急停用通道。只读预检不构造此类、不启动此进程。"""
import multiprocessing as mp
import socket
import struct
import time


def emergency_disable_frames():
    # 官方FF..FD停用命令；仅左侧ID1..8，不能携带正常MIT或使能命令。
    return [struct.pack('=IBB2x64s',i,8,0,b'\xff'*7+b'\xfd') for i in range(1,9)]


def native_emergency_disable(fence,socket_factory=socket.socket,sleep=time.sleep):
    """先撤销主发送者，再建立仅停用的独立socket；从不读取反馈/改模式。"""
    fence.fenced.value=1;sock=None
    try:
        sock=socket_factory(socket.AF_CAN,socket.SOCK_RAW,socket.CAN_RAW)
        sock.setsockopt(socket.SOL_CAN_RAW,socket.CAN_RAW_FD_FRAMES,1);sock.bind(('can1',));sock.settimeout(.05)
        frames=emergency_disable_frames()
        for _ in range(3):
            fence.emergency_count.value+=1
            for frame in frames:
                try:
                    if sock.send(frame)!=72:raise OSError('Incomplete emergency CAN write')
                except OSError:fence.emergency_errors.value+=1
            sleep(.02)
    except Exception:fence.emergency_errors.value+=1
    finally:
        if sock is not None:sock.close()


def native_watchdog_worker(receive,ready,fence):
    import sys
    fence.worker_sdk_imported.value=int('openarm_can' in sys.modules)
    disarmed=False;reason=0;last=time.monotonic();ready.set()
    try:
        while True:
            if receive.poll(.02):
                message=receive.recv_bytes()
                if message==b'Q':disarmed=True;return
                if message!=b'H':reason=3;break
                last=time.monotonic()
            if time.monotonic()-last>.4:reason=2;break
    except (EOFError,BrokenPipeError,OSError):reason=1
    finally:
        if not disarmed:
            fence.trip_reason.value=reason or 3
            native_emergency_disable(fence)
        receive.close()


class NativeProcessWatchdog:
    def __init__(self,fence):self.fence=fence;self.process=None;self.pipe=None
    def start(self):
        if self.process is not None:raise RuntimeError('Native watchdog cannot restart')
        ctx=mp.get_context('spawn');receive,send=ctx.Pipe(duplex=False);ready=ctx.Event()
        self.process=ctx.Process(target=native_watchdog_worker,args=(receive,ready,self.fence),name='left-native-emergency-only')
        self.process.start();receive.close();self.pipe=send
        if not ready.wait(5.) or not self.process.is_alive():raise RuntimeError('Native emergency process not ready')
        self.beat()
    def health(self):
        if self.process is None or not self.process.is_alive() or self.fence.fenced.value:
            raise RuntimeError('Native watchdog unhealthy or sender revoked')
    def beat(self):self.health();self.pipe.send_bytes(b'H')
    def finish(self,disabled_confirmed):
        if self.pipe is not None:
            stamp=self.fence.off_verified_ns.value
            fresh=type(stamp) is int and 0<=time.time_ns()-stamp<=100_000_000
            if disabled_confirmed and fresh and self.process.is_alive() and not self.fence.fenced.value:
                self.pipe.send_bytes(b'Q')
            self.pipe.close();self.pipe=None
        if self.process is not None:
            self.process.join(2.)
            if self.process.is_alive():raise RuntimeError('Native emergency process did not exit')
