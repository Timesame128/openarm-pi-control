"""Timestamp honesty, partial replies, bounded receive and telemetry separation."""
import json,socket,struct,tempfile,unittest
from pathlib import Path
from native_feedback import NativeFeedback,IncompleteFeedback,wait_for_tick
from telemetry_writer import TelemetryWriter

class Arm:
    def __init__(self):self.timeouts=[];self.requests=0
    def recv_all(self,timeout):self.timeouts.append(timeout)
    def refresh_all(self):self.requests+=1

class Monitor:
    def __init__(self):self.frames=[];self.options=[]
    def setsockopt(self,*args):self.options.append(args)
    def recvmsg(self,*_):
        if not self.frames:raise BlockingIOError()
        return self.frames.pop(0)

def packet(motor,stamp,status=1):
    b=bytes([(status<<4)|motor,128,0,128,0,0,32,30])
    frame=struct.pack('=IB3x8s',0x10+motor,8,b)
    aux=[(socket.SOL_SOCKET,64,struct.pack('=qq',stamp//10**9,stamp%10**9))]
    return frame,aux,0,None

class NativeFeedbackTests(unittest.TestCase):
    def fixture(self):
        now=[2_000_000_000];arm=Arm();monitor=Monitor()
        f=NativeFeedback((arm,monitor),clock_ns=lambda:now[0])
        return f,arm,monitor,now

    def test_repeated_reads_never_refresh_an_old_timestamp_and_sdk_never_waits(self):
        f,a,m,now=self.fixture();m.frames=[packet(i,now[0]) for i in range(1,9)]
        first=f.latest();now[0]+=50_000_000;second=f.latest()
        self.assertEqual(second['timestamp_ns'],first['timestamp_ns']);self.assertEqual(a.timeouts,[0,0])
        now[0]+=50_000_001
        with self.assertRaisesRegex(ValueError,'expired'):f.latest()

    def test_seven_new_axes_cannot_hide_one_expired_axis(self):
        f,a,m,now=self.fixture();m.frames=[packet(i,now[0]) for i in range(1,9)];f.latest()
        now[0]+=100_000_001;m.frames=[packet(i,now[0]) for i in range(1,8)]
        with self.assertRaisesRegex(ValueError,'expired'):f.latest()

    def test_missing_axis_is_incomplete_and_request_does_not_invent_samples(self):
        f,a,m,now=self.fixture();m.frames=[packet(i,now[0]) for i in range(1,8)]
        with self.assertRaises(IncompleteFeedback):f.latest()
        f.request();self.assertEqual(a.requests,1);self.assertEqual(len(f.samples),7)

    def test_missing_or_future_kernel_timestamp_fails_closed(self):
        f,a,m,now=self.fixture();frame,aux,flags,addr=packet(1,now[0]);m.frames=[(frame,[],flags,addr)]
        with self.assertRaisesRegex(ValueError,'timestamp'):f.latest()
        m.frames=[packet(1,now[0]+1)]
        with self.assertRaisesRegex(ValueError,'future'):f.latest()

    def test_wrong_identity_and_truncated_timestamp_fail_closed(self):
        f,a,m,now=self.fixture();frame,aux,flags,addr=packet(1,now[0])
        m.frames=[(frame,aux,socket.MSG_CTRUNC,addr)]
        with self.assertRaisesRegex(ValueError,'Truncated'):f.latest()
        frame=struct.pack('=IB3x8s',0x12,8,frame[8:]);m.frames=[(frame,aux,0,addr)]
        with self.assertRaisesRegex(ValueError,'identity'):f.latest()

    def test_receive_burst_is_bounded(self):
        f,a,m,now=self.fixture();m.frames=[packet(1,now[0]) for _ in range(65)]
        with self.assertRaisesRegex(ValueError,'bounded'):f.latest()
        self.assertEqual(len(m.frames),1)

    def test_idle_publication_retains_source_time_and_only_requests_official_state(self):
        f,a,m,now=self.fixture();m.frames=[packet(i,now[0]) for i in range(1,9)]
        mono=[0.];published=[]
        def sleep(dt):mono[0]+=dt;now[0]+=round(dt*1e9)
        wait_for_tick(.02,f,published.append,0,monotonic=lambda:mono[0],sleep=sleep)
        self.assertEqual(len(published),1);self.assertEqual(published[0]['timestamp_ns'],2_000_000_000)
        self.assertEqual(a.requests,1)

    def test_periodic_refresh_cannot_exceed_fifty_hz(self):
        now=[0.];a=Arm();m=Monitor();f=NativeFeedback((a,m),monotonic=lambda:now[0])
        f.request_if_due();now[0]=.019;f.request_if_due();self.assertEqual(a.requests,1)
        now[0]=.02;f.request_if_due();self.assertEqual(a.requests,2)

    def test_feedback_only_updates_never_appear_as_control_commands(self):
        with tempfile.TemporaryDirectory() as d:
            writer=TelemetryWriter(d);writer.submit(dict(feedback={'timestamp_ns':1},desired=[0]*8))
            writer.publish_feedback({'timestamp_ns':2});writer.close()
            rows=(Path(d)/'feedback_and_commands.jsonl').read_text().splitlines()
            self.assertEqual(len(rows),1);self.assertEqual(json.loads(rows[0])['feedback']['timestamp_ns'],1)
            self.assertEqual(json.loads((Path(d)/'feedback_latest.json').read_text())['timestamp_ns'],2)

if __name__=='__main__':unittest.main()
