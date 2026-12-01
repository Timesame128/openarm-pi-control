"""Pipelined official state requests and bounded, kernel-timestamped reception.

Reuses the owner's existing sockets. This module never enables a motor, writes
its control mode or transmits a MIT command. No background CAN owner is added.
"""
import socket,struct,time
import numpy as np
import openarm_can as oa
from execution_core import TYPES

class IncompleteFeedback(ValueError):pass

class NativeFeedback:
    def __init__(self,reader,clock_ns=time.time_ns,monotonic=time.monotonic):
        self.arm,self.monitor=reader;self.clock_ns=clock_ns;self.monotonic=monotonic;self.last_request=None
        # Linux SO_TIMESTAMPNS_NEW uses a pair of signed 64-bit timespec fields.
        self.timestamp_option=getattr(socket,'SO_TIMESTAMPNS_NEW',64)
        self.monitor.setsockopt(socket.SOL_SOCKET,self.timestamp_option,1)
        self.limits=[oa.Motor.get_limit_param(t) for t in TYPES]
        self.samples={};self.metrics=dict(received_frames=0,state_requests=0,max_sdk_receive_ms=0.,max_feedback_age_ms=0.,
            timestamp_source='oldest_axis_kernel_socket_receive_ns',native_receive_timeout_us=0,minimum_request_period_s=.02,max_request_gap_ms=0.)

    def seed(self,state,query_started_ns):
        # Only the first synchronous, enabled handshake uses this conservative
        # timestamp. Subsequent frames always retain their actual kernel stamp.
        for i in range(8):
            self.samples[i]=(query_started_ns,dict(q=state['qpos_rad'][i],v=state['qvel_rad_s'][i],tau=state['qtorque_nm'][i],
                mos=state['mos_temperature_c'][i],rotor=state['rotor_temperature_c'][i],status=state['motor_status_codes'][i]))

    def request(self):
        self.arm.refresh_all();now=self.monotonic()
        if self.last_request is not None:self.metrics['max_request_gap_ms']=max(self.metrics['max_request_gap_ms'],(now-self.last_request)*1000)
        self.last_request=now;self.metrics['state_requests']+=1

    def request_if_due(self):
        if self.last_request is None or self.monotonic()-self.last_request>=.02:self.request()

    def _frame(self,frame,ancillary):
        if len(frame)<16:raise ValueError('Short native feedback frame')
        can_id,length=struct.unpack_from('=IB',frame)
        if can_id&socket.CAN_ERR_FLAG:raise ValueError('Native CAN error frame')
        if not 0x11<=can_id<=0x18 or length!=8:raise ValueError('Unexpected native feedback identity/length')
        b=frame[8:16];i=can_id-0x11
        if b[0]&15!=i+1:raise ValueError('Native motor identity disagrees with reply CAN ID')
        stamps=[]
        for level,kind,data in ancillary:
            if level==socket.SOL_SOCKET and kind in (self.timestamp_option,35) and len(data)>=16:
                seconds,nanos=struct.unpack_from('=qq',data)
                if not 0<=nanos<1_000_000_000:raise ValueError('Invalid kernel timespec')
                stamps.append(seconds*1_000_000_000+nanos)
        if len(stamps)!=1:raise ValueError('Native feedback has no unique kernel timestamp')
        stamp=stamps[0]
        if stamp>self.clock_ns():raise ValueError('Native feedback timestamp is in the future')
        lim=self.limits[i]
        value=dict(q=((b[1]<<8)|b[2])*(2*lim.pMax)/65535-lim.pMax,
            v=((b[3]<<4)|(b[4]>>4))*(2*lim.vMax)/4095-lim.vMax,
            tau=(((b[4]&15)<<8)|b[5])*(2*lim.tMax)/4095-lim.tMax,
            mos=b[6],rotor=b[7],status=b[0]>>4)
        if i not in self.samples or stamp>=self.samples[i][0]:self.samples[i]=(stamp,value)
        self.metrics['received_frames']+=1

    def latest(self):
        # Drain the SDK mirror with zero first-frame timeout; never wait for a
        # new motor reply on the control path.
        began=time.monotonic();self.arm.recv_all(0)
        self.metrics['max_sdk_receive_ms']=max(self.metrics['max_sdk_receive_ms'],(time.monotonic()-began)*1000)
        for _ in range(64):
            try:frame,ancillary,flags,_=self.monitor.recvmsg(72,128)
            except BlockingIOError:break
            if flags&(socket.MSG_TRUNC|socket.MSG_CTRUNC):raise ValueError('Truncated native feedback/timestamp')
            self._frame(frame,ancillary)
        else:raise ValueError('Native feedback burst exceeded bounded receive work')
        if len(self.samples)!=8:raise IncompleteFeedback('Need fresh replies from all eight left motors')
        stamp=min(self.samples[i][0] for i in range(8));age=self.clock_ns()-stamp
        self.metrics['max_feedback_age_ms']=max(self.metrics['max_feedback_age_ms'],age/1e6)
        self.metrics['axis_age_at_latest_ms']=[(self.clock_ns()-self.samples[i][0])/1e6 for i in range(8)]
        if not 0<=age<=100_000_000:raise ValueError('Local feedback expired: axis ages ms='+str(self.metrics['axis_age_at_latest_ms']))
        values=[self.samples[i][1] for i in range(8)]
        return dict(timestamp_ns=stamp,axis_timestamp_ns=[self.samples[i][0] for i in range(8)],interface='can1',
            joint_order=[f'motor_{i}' for i in range(1,9)],qpos_rad=[v['q'] for v in values],qvel_rad_s=[v['v'] for v in values],
            qtorque_nm=[v['tau'] for v in values],mos_temperature_c=[v['mos'] for v in values],
            rotor_temperature_c=[v['rotor'] for v in values],motor_status_codes=[v['status'] for v in values])

def wait_for_tick(deadline,feedback,publish,last_stamp,monotonic=time.monotonic,sleep=time.sleep):
    """Publish newly received state during the existing idle time, no commands."""
    while True:
        remaining=deadline-monotonic()
        if remaining<=0:return
        feedback.request_if_due()
        state=feedback.latest()
        if state['timestamp_ns']>last_stamp:
            publish(state);last_stamp=state['timestamp_ns']
        remaining=deadline-monotonic()
        if remaining>0:sleep(min(.005,remaining))
