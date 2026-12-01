"""Single-J2 frame audit and read-only inactive-axis checks."""
import socket,struct
from collections import Counter
import numpy as np
from j2_contract import PARAMETERS as P
INACTIVE=np.array([0,2,3,4,5,6,7])


def validate_state(state,anchor,enabled):
    expected=[0]*8;expected[1]=1 if enabled else 0
    if state['motor_status_codes']!=expected:raise ValueError('Unexpected enabled or faulted axis')
    q,v,tau=map(lambda k:np.asarray(state[k],float),('qpos_rad','qvel_rad_s','qtorque_nm'))
    if q.shape!=(8,) or v.shape!=(8,) or tau.shape!=(8,) or not np.isfinite(np.r_[q,v,tau]).all():raise ValueError('Nonfinite J2 sensor')
    if np.max(np.abs(q[INACTIVE]-np.asarray(anchor)[INACTIVE]))>P['inactive_drift_rad']:raise ValueError('Inactive axis drifted >0.003rad')
    if abs(q[1]-anchor[1])>P['actual_envelope_rad'] or abs(v[1])>P['feedback_velocity_stop_rad_s'] or abs(tau[1])>P['feedback_stop_nm']:
        raise ValueError('J2 position, speed or torque guard')


def classify(ident,data):
    if ident==0x7ff and data in [bytes([i,0,0xcc,0,0,0,0,0]) for i in range(1,9)]:return 'state_query'
    if ident==0x7ff and data==bytes([2,0,0x33,10,0,0,0,0]):return 'j2_mode_read'
    if ident==2 and len(data)==8:
        if data==bytes([255]*7+[0xfc]):return 'j2_enable'
        if data==bytes([255]*7+[0xfd]):return 'j2_disable'
        if data[:7]==bytes([255]*7):raise ValueError('Prohibited J2 special command')
        return 'j2_mit'
    raise ValueError('Unexpected local CAN frame: '+str(ident)+' '+data.hex())


class FrameAudit:
    def __init__(self,execute):
        self.execute=execute;self.counts=Counter();self.unexpected=[]
        self.sock=socket.socket(socket.AF_CAN,socket.SOCK_RAW,socket.CAN_RAW)
        self.sock.setsockopt(socket.SOL_CAN_RAW,socket.CAN_RAW_FD_FRAMES,1)
        self.sock.setsockopt(socket.SOL_CAN_RAW,socket.CAN_RAW_RECV_OWN_MSGS,1)
        self.sock.bind(('can1',));self.sock.setblocking(False)
    def drain(self):
        for _ in range(64):
            try:frame,_,flags,_=self.sock.recvmsg(72)
            except BlockingIOError:return
            ident,length=struct.unpack_from('=IB',frame);data=frame[8:8+length]
            if ident&socket.CAN_ERR_FLAG:raise ValueError('CAN error frame')
            if flags&socket.MSG_DONTROUTE:
                try:
                    kind=classify(ident,data)
                    if not self.execute and kind not in ('state_query','j2_mode_read'):raise ValueError('Actuation during stopped check')
                    self.counts[kind]+=1
                except Exception:
                    self.unexpected.append(dict(id=ident,data=data.hex()));raise
        raise ValueError('CAN audit exceeded bounded receive work')
    def close(self):self.sock.close()
