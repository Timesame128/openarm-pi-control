"""Continuous reception on the owner's existing socket; kernel stamps stay intact."""
from collections import deque
import math
import os
import select
import socket
import struct
import threading
import time


class ReplyTiming:
    def __init__(self):self.complete_ms=deque(maxlen=256)
    def observe(self,elapsed_ms):
        if elapsed_ms>=0:self.complete_ms.append(elapsed_ms)
    def window_s(self):
        # Learn complete-vector arrival, not the intentionally spaced query period.
        if len(self.complete_ms)<16:return .010
        values=sorted(self.complete_ms);p99=values[math.ceil(.99*len(values))-1]
        return min(.020,max(.003,(p99+2.)/1000))


def configure_receiver():
    result=dict(requested_policy='SCHED_FIFO',requested_priority=99)
    cpus=os.sched_getaffinity(0);cpu=max(cpus)
    os.sched_setaffinity(0,{cpu});result['cpu']=cpu
    try:os.sched_setscheduler(0,os.SCHED_FIFO,os.sched_param(99))
    except PermissionError as exc:result['permission_error']=str(exc)
    result.update(actual_policy=os.sched_getscheduler(0),
                  actual_priority=os.sched_getparam(0).sched_priority)
    return result


class AlreadyReceived:
    def recvmsg(self,*args):raise BlockingIOError


def continuous_feedback(base,*,scheduler=configure_receiver,select_ready=select.select):
    """Reuse the frozen parser/latest checks, with exactly one raw-socket reader."""
    class ContinuousFeedback(base):
        def __init__(self):
            super().__init__()
            self.receive_socket=self.monitor;self.monitor=AlreadyReceived()
            self.condition=threading.Condition();self.stop_receiver=threading.Event()
            self.receiver_ready=threading.Event();self.receiver_error=None
            self.reply_timing=ReplyTiming();self.pending_reply=None
            self.metrics.update(continuous_receiver=True,receiver_frames=0,
                recovery_queries=0,idle_refresh_queries=0,recovered_vectors=0,reply_timeouts=0,
                max_kernel_to_receiver_ms=0.,complete_reply_vectors=0)
            self.receive_socket.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,262144)
            # Linux SO_RXQ_OVFL: report actual socket drops separately from late reads.
            self.receive_socket.setsockopt(socket.SOL_SOCKET,getattr(socket,'SO_RXQ_OVFL',40),1)
            self.thread=threading.Thread(target=self._receive,name='can1-feedback',daemon=True)
            self.thread.start()
            if not self.receiver_ready.wait(2.):raise RuntimeError('CAN receiver startup timed out')
            if self.receiver_error:raise RuntimeError(self.receiver_error)

        def _receive(self):
            try:
                self.metrics['receiver_thread_id']=threading.get_native_id()
                self.metrics['receiver_scheduling']=scheduler()
                self.receiver_ready.set()
                while not self.stop_receiver.is_set():
                    if not select_ready([self.receive_socket],[],[],.010)[0]:continue
                    for _ in range(64):
                        try:frame,ancillary,flags,_=self.receive_socket.recvmsg(72,128)
                        except BlockingIOError:break
                        if flags&(socket.MSG_TRUNC|socket.MSG_CTRUNC):
                            raise ValueError('Truncated native feedback/timestamp')
                        for level,kind,data in ancillary:
                            if level==socket.SOL_SOCKET and kind==getattr(socket,'SO_RXQ_OVFL',40):
                                dropped=struct.unpack_from('=I',data)[0]
                                self.metrics['socket_dropped_frames']=dropped
                                if dropped:raise ValueError('Native feedback socket dropped frames: '+str(dropped))
                        with self.condition:
                            super()._frame(frame,ancillary)
                            self.metrics['receiver_frames']+=1
                            axis=struct.unpack_from('=I',frame)[0]-0x11
                            entry=self.samples.get(axis)
                            if entry is not None:
                                stamp=entry[0]
                                self.metrics['max_kernel_to_receiver_ms']=max(
                                    self.metrics['max_kernel_to_receiver_ms'],(time.time_ns()-stamp)/1e6)
                                pending=self.pending_reply
                                if pending and stamp>=pending['barrier_ns']:
                                    pending['axes'].add(axis)
                                    if len(pending['axes'])==8:
                                        elapsed=(time.monotonic_ns()-pending['monotonic_ns'])/1e6
                                        self.reply_timing.observe(elapsed)
                                        self.metrics['complete_reply_vectors']+=1
                                        self.metrics['max_complete_reply_ms']=max(
                                            self.metrics.get('max_complete_reply_ms',0.),elapsed)
                                        self.pending_reply=None
                            self.condition.notify_all()
                    else:raise ValueError('Native feedback burst exceeded bounded receive work')
            except Exception as exc:
                with self.condition:
                    self.receiver_error=repr(exc);self.metrics['receiver_error']=self.receiver_error
                    self.condition.notify_all()
            finally:self.receiver_ready.set()

        def expect_reply(self,barrier_ns):
            with self.condition:
                self.pending_reply=dict(barrier_ns=barrier_ns,monotonic_ns=time.monotonic_ns(),axes=set())

        def request(self):
            self.expect_reply(time.time_ns())
            return super().request()

        def request_active_state(self,reason):
            # Both paths use the same official query and original bus spacing.
            if reason not in ('recovery','idle_refresh'):raise ValueError('Unknown active state query reason')
            now=self.monotonic()
            if self.last_control_end is not None and now-self.last_control_end<self.burst_guard_s:
                raise ValueError('Recovery query would overlap control burst')
            if self.last_request is not None and now-self.last_request<.020:
                raise ValueError('Recovery query would exceed original query cadence')
            barrier=time.time_ns();previous=self.use_control_replies
            try:
                self.use_control_replies=False
                self.request()
            finally:self.use_control_replies=previous
            self.metrics[reason+'_queries']+=1
            self.metrics['state_requests_after_first_control']+=1
            return barrier

        def request_recovery(self):return self.request_active_state('recovery')

        def latest(self):
            with self.condition:
                if self.receiver_error:raise ValueError('CAN feedback receiver failed: '+self.receiver_error)
                return super().latest()

        def begin_disabled_epoch(self,stamp):
            with self.condition:return super().begin_disabled_epoch(stamp)

        def end_disabled_epoch(self):
            with self.condition:return super().end_disabled_epoch()

        def reply_window_s(self):
            with self.condition:
                value=self.reply_timing.window_s()
                self.metrics['reply_window_ms']=value*1000
                return value

        def wait_update(self,timeout):
            with self.condition:self.condition.wait(timeout)

        def missing_axes(self,barrier):
            with self.condition:
                return [i+1 for i in range(8) if i not in self.samples or self.samples[i][0]<barrier]

        def close_receiver(self):
            self.stop_receiver.set();self.thread.join(.2)
            if self.thread.is_alive():raise RuntimeError('CAN receive thread did not stop')

    return ContinuousFeedback()
