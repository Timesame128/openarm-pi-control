"""Reproduce transmit pressure using official queries only, with all axes off."""
import fcntl,json,select,socket,struct,sys,threading,time
from pathlib import Path
root=Path('/home/timesame/openarm_reproduce_20261017')
sys.path[:0]=[str(root),str(root/'pi_left_offline_adapter_20261021_v2')]
from read_feedback import open_reader,read_snapshot
from execution_core import state_query_packets

FIELDS='ack_error bus_off error_frames error_passive error_warning last_write_errno rec restarted rx_overflow tec tx_overflow tx_timeout write_net_down write_no_buffer write_other writes_ok'.split()
def bus_status(arm):
    s=arm.get_bus_status()
    def value(k):
        v=getattr(s,k)
        return dict(count=int(v.count)) if hasattr(v,'count') else v
    return dict(healthy=bool(arm.is_bus_healthy()),**{k:value(k) for k in FIELDS})

def main():
    output=Path(__file__).parent/('tx_bursts_'+str(time.time_ns()));output.mkdir()
    result=dict(passed=False,hardware_control=False,motor_enable_calls=0,mit_commands_transmitted=0,mode_writes=0,right_arm_read=False,cases=[],error=None)
    stop=threading.Event();audit=dict(official_state_queries=0,unexpected_local_frames=0,error=None);reader=None;sock=None
    allowed=state_query_packets()
    def audit_loop():
        try:
            while not stop.is_set():
                if not select.select([sock],[],[],.02)[0]:continue
                frame,_,flags,_=sock.recvmsg(72)
                if flags&socket.MSG_DONTROUTE:
                    ident,length=struct.unpack_from('=IB',frame);data=frame[8:8+length]
                    if (ident,data) in allowed:audit['official_state_queries']+=1
                    else:audit['unexpected_local_frames']+=1
        except Exception as exc:audit['error']=repr(exc)
    with (root/'left_arm_commissioning/can1-control.lock').open('a+') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        try:
            reader=open_reader('can1');arm=reader[0];initial=read_snapshot(reader,'can1')
            assert initial['motor_status_codes']==[0]*8
            result['initial_snapshot']=initial;result['initial_bus_status']=bus_status(arm)
            result['tx_queue_len']=int(Path('/sys/class/net/can1/tx_queue_len').read_text())
            sock=socket.socket(socket.AF_CAN,socket.SOCK_RAW,socket.CAN_RAW)
            sock.setsockopt(socket.SOL_CAN_RAW,socket.CAN_RAW_FD_FRAMES,1)
            sock.setsockopt(socket.SOL_CAN_RAW,socket.CAN_RAW_RECV_OWN_MSGS,1)
            sock.bind(('can1',));sock.setblocking(False)
            worker=threading.Thread(target=audit_loop,daemon=True);worker.start()
            for name,bursts,cycles in [('single_eight_queries',1,40),('adjacent_eight_plus_eight_queries',2,200)]:
                time.sleep(.05);case=dict(name=name,cycles=0,before=bus_status(arm));result['cases'].append(case)
                next_tick=time.monotonic()
                for i in range(cycles):
                    for _ in range(bursts):arm.refresh_all()
                    case['cycles']=i+1
                    if not arm.is_bus_healthy():break
                    arm.recv_all(0);next_tick+=.05
                    time.sleep(max(0,next_tick-time.monotonic()))
                    if audit['unexpected_local_frames'] or audit['error']:raise ValueError('Unexpected CAN traffic')
                case['after']=bus_status(arm)
                print(json.dumps(dict(output=str(output),case=case)),flush=True)
                if not case['after']['healthy']:break
            result['passed']=True
        except Exception as exc:result['error']=repr(exc)
        finally:
            if reader:
                result['final_bus_status']=bus_status(reader[0]);time.sleep(.05)
                try:
                    final=read_snapshot(reader,'can1');result['final_snapshot']=final
                    result['all_motors_remained_disabled']=final['motor_status_codes']==[0]*8
                except Exception as exc:result['final_read_error']=repr(exc)
                reader[1].close()
            time.sleep(.05);stop.set()
            if sock:worker.join(timeout=1);sock.close()
            result['audit']=audit
            result['passed']=bool(result['passed'] and result.get('all_motors_remained_disabled') and not audit['unexpected_local_frames'] and not audit['error'])
            (output/'summary.json').write_text(json.dumps(result,indent=2))
            print(json.dumps(dict(output=str(output),result=result)),flush=True)

if __name__=='__main__':main()
