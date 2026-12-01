"""运行层公共服务：独占租约、单调时钟和有界异步证据队列。无CAN。"""
import copy
from contextlib import contextmanager
import os
from pathlib import Path
import queue
import threading
import time

from execution_journal import ExecutionJournal


def record_value(value):
    if isinstance(value,dict):return {k:record_value(v) for k,v in value.items()}
    if isinstance(value,(list,tuple)):return [record_value(v) for v in value]
    if hasattr(value,'tolist'):return value.tolist()
    return value


class OwnerLease:
    def __init__(self,path):self.path=Path(path);self.file=None
    def acquire(self):
        if self.file is not None:raise RuntimeError('Lease already held')
        self.path.parent.mkdir(parents=True,exist_ok=True)
        f=self.path.open('a+b')
        try:
            if os.name=='nt':
                import msvcrt
                f.seek(0);msvcrt.locking(f.fileno(),msvcrt.LK_NBLCK,1)
            else:
                import fcntl
                fcntl.flock(f.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
        except Exception:f.close();raise RuntimeError('Another left owner holds the lease')
        self.file=f
    def release(self):
        if self.file is None:return
        if os.name=='nt':
            import msvcrt
            self.file.seek(0);msvcrt.locking(self.file.fileno(),msvcrt.LK_UNLCK,1)
        else:
            import fcntl
            fcntl.flock(self.file.fileno(),fcntl.LOCK_UN)
        self.file.close();self.file=None


class FakeClock:
    """测试时钟；墙钟只用于数据年龄，单调时钟用于周期与期限。"""
    def __init__(self,wall_ns=1_800_000_000_000_000_000):self.wall=wall_ns;self.mono=0
    def wall_ns(self):return self.wall
    def monotonic_ns(self):return self.mono
    def advance(self,ns):self.wall+=ns;self.mono+=ns


class RealClock:
    def wall_ns(self):return time.time_ns()
    def monotonic_ns(self):return time.monotonic_ns()


def runtime_memory_phase(function):
    """Collect setup garbage before startup; restore GC after runtime cleanup.

    Refcounted arrays still release normally. Cyclic collection is kept out
    of the shared control thread's active interval and its dispatch deadline.
    """
    import functools
    @functools.wraps(function)
    def run(*args,**kwargs):
        import gc
        was_enabled=gc.isenabled()
        gc.collect();gc.disable()
        try:return function(*args,**kwargs)
        finally:
            if was_enabled:gc.enable()
    return run


@contextmanager
def runtime_signal_handlers(owner):
    """信号处理器只设置停机请求，不在信号上下文里发送设备命令。"""
    import signal
    previous={}
    def request(number,_frame):owner.request_stop('signal:'+signal.Signals(number).name)
    try:
        for number in (signal.SIGINT,signal.SIGTERM):
            previous[number]=signal.getsignal(number);signal.signal(number,request)
        yield
    finally:
        for number,handler in previous.items():signal.signal(number,handler)


class Reservation:
    def __init__(self,recorder,count):self.recorder=recorder;self.remaining=count
    def put(self,kind,stamp,data,key=None,parent_key=None):
        if not self.remaining:raise RuntimeError('Record reservation exhausted')
        self.recorder.health()
        self.recorder.queue.put_nowait((kind,stamp,record_value(copy.deepcopy(data)),key,parent_key))
        self.remaining-=1
    def cancel(self):
        while self.remaining:self.recorder.slots.release();self.remaining-=1


class BoundedRecorder:
    """写盘只在后台线程。发送前预留意图+结果两个位置，不能静默丢回执。"""
    def __init__(self,path,capacity=64,sink=None):
        if type(capacity) is not int or capacity<2:raise ValueError('At least two bounded record slots required')
        self.queue=queue.Queue(maxsize=capacity);self.slots=threading.BoundedSemaphore(capacity)
        self.closed=False;self.error=None;self.written=0;self.ready=threading.Event();self.sink=sink
        self.path=Path(path);self.thread=threading.Thread(target=self._run,name='runtime-records',daemon=True)
        self.thread.start()
        if not self.ready.wait(2.):raise RuntimeError('Recorder startup timeout')
        self.health()
    def health(self):
        if self.error is not None:raise RuntimeError('Recorder failed: '+self.error)
        if self.closed:raise RuntimeError('Recorder is closed')
    def reserve(self,count=1):
        self.health();held=0
        for _ in range(count):
            if not self.slots.acquire(blocking=False):
                for _ in range(held):self.slots.release()
                raise RuntimeError('Bounded record queue full')
            held+=1
        return Reservation(self,count)
    def emit(self,kind,stamp,data):
        token=self.reserve()
        try:token.put(kind,stamp,data)
        finally:token.cancel()
    def _run(self):
        journal=None;links={}
        try:
            if self.sink is None:journal=ExecutionJournal(self.path)
            self.ready.set()
            while True:
                try:kind,stamp,data,key,parent_key=self.queue.get(timeout=.02)
                except queue.Empty:
                    if self.closed:return
                    continue
                parents=[links[parent_key]] if parent_key is not None else []
                if journal is not None:
                    identity=journal.append(kind,stamp,data,parents)
                    if isinstance(data.get('feedback'),dict):
                        from execution_journal import canonical
                        temporary=self.path.parent/'feedback_latest.pending'
                        temporary.write_text(canonical(data['feedback']),encoding='utf-8')
                        temporary.replace(self.path.parent/'feedback_latest.json')
                else:
                    self.sink(dict(kind=kind,event_time_ns=stamp,data=data));identity=str(self.written)
                if key is not None:links[key]=identity
                if parent_key is not None:links.pop(parent_key)
                self.written+=1;self.slots.release();self.queue.task_done()
        except Exception as exc:self.error=repr(exc);self.ready.set()
        finally:
            if journal is not None:journal.close()
    def close(self,timeout=2.):
        self.closed=True;self.thread.join(timeout)
        if self.thread.is_alive():raise RuntimeError('Recorder drain timed out')
        if self.error is not None:raise RuntimeError('Recorder drain failed: '+self.error)
        if not self.queue.empty():raise RuntimeError('Recorder has unwritten records')


class FeedbackMailbox:
    """订阅者只拿不可共享修改的副本，没有read设备或send的能力。"""
    def __init__(self):self._state=None
    def publish(self,state):self._state=copy.deepcopy(state)
    def snapshot(self,*,session,now_ns):
        if self._state is None:raise ValueError('No owner feedback published')
        result=copy.deepcopy(self._state)
        if result['session']!=session or not 0<=now_ns-result['timestamp_ns']<=100_000_000:
            raise ValueError('Wrong session or expired owner feedback')
        return result
