from openarm_control.paths import CONFIG_ROOT
"""Recorded startup-age regression with real frozen decoder and fake I/O only."""
import ast,copy,json,socket,struct,tempfile,time,unittest
from contextlib import ExitStack
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from openarm_control.servo.encode_only import forbid_hardware_io
from openarm_control.hardware.native_can import NativeLeftDevice,NativePermit,native_modules
from openarm_control.runtime.runtime_services import OwnerLease
from test_native_can import Backend,Audit


class EpochCases(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.barrier=forbid_hardware_io();cls.attempts=cls.barrier.__enter__()
        cls.modules=native_modules(CONFIG_ROOT/'baseline_manifest.json')
        cls.original=cls.modules['native_feedback'].NativeFeedback
        p=Path(__file__).parent/'runs/continuous_fix_hardware_20261029_v1/summary.json'
        cls.record=json.loads(p.read_text())
        cls.ages_ms=ast.literal_eval(cls.record['error'].split('axis ages ms=')[1].rstrip("')"))
    @classmethod
    def tearDownClass(cls):
        cls.barrier.__exit__(None,None,None)
        assert not cls.attempts,cls.attempts
    def setUp(self):
        self.stack=ExitStack();self.addCleanup(self.stack.close)
        self.temp=self.stack.enter_context(tempfile.TemporaryDirectory())
        self.now=1_793_258_144_744_798_167;self.mono=10.;self.replies=True
        self.stack.enter_context(patch('time.time_ns',side_effect=lambda:self.now))
        self.stack.enter_context(patch('time.monotonic',side_effect=lambda:self.mono))
        self.stack.enter_context(patch('time.sleep',side_effect=self.advance))
        m=dict(self.modules,root=Path(self.temp));lease=OwnerLease(m['root']/'left_arm_commissioning/can1-control.lock');lease.acquire()
        self.stack.callback(lease.release)
        permit=NativePermit('a'*64,scene_sha256='b'*64,authorization=dict(hardware_execution_authorized=True,
            operator_present_and_path_clear=True,plan_sha256='a'*64,scene_sha256='b'*64,
            scope='continuous_left_runtime',right_arm_commanded=False,expires_at_unix=time.time()+60))
        self.d=NativeLeftDevice(m,permit,backend_factory=Backend,audit_factory=Audit);self.d.attach('e',lease)
        self.stack.callback(self.d.close,'e')
        self.d.feedback.clock_ns=lambda:self.now;self.d.feedback.monotonic=lambda:self.mono
        def query():
            self.d.backend.queries+=1;self.d.backend.writes_ok+=8
            if self.replies:self.frames([self.now]*8)
        self.d.backend.refresh_all=query
        self.d.snapshot('e')
    def advance(self,seconds):self.now+=round(seconds*1e9);self.mono+=seconds
    def frames(self,stamps,status=0,axes=range(8)):
        for i in axes:
            data=bytes([(status<<4)|(i+1),0x80,0,0x7f,0xf7,0xff,25,25]);sec,ns=divmod(stamps[i],1_000_000_000)
            packet=struct.pack('=IB3x8s',i+17,8,data)
            self.d.backend.monitor.frames.append((packet,[(socket.SOL_SOCKET,64,struct.pack('=qq',sec,ns))],0,None))
    def begin_with_recorded_old_frames(self):
        old=[self.now-round(x*1e6) for x in self.ages_ms]
        self.frames(old);self.d.begin_disabled_handshake('e');return old
    def test_recorded_age_old_decoder_reproduces_original_failure(self):
        self.begin_with_recorded_old_frames()
        old=self.original(self.d.backend.reader,clock_ns=lambda:self.now,monotonic=lambda:self.mono)
        with self.assertRaisesRegex(ValueError,'Local feedback expired'):old.latest()
    def test_recorded_ages_are_filtered_before_old_freshness_error(self):
        self.begin_with_recorded_old_frames();epoch=self.d.state_barrier_ns
        state=self.d.snapshot('e')
        self.assertGreaterEqual(state['timestamp_ns'],epoch)
        self.assertEqual(state['axis_timestamp_ns'],[state['timestamp_ns']]*8)
        self.assertEqual(self.d.feedback.metrics['discarded_pre_epoch_samples'],8)
        self.assertEqual(self.d.actual_frames,self.d.enable_calls,self.d.disable_calls)
        self.assertEqual(self.d.actual_frames,0);self.assertIsNone(self.d.feedback.disabled_epoch_ns)
    def test_old_frames_cannot_qualify_without_new_replies(self):
        self.begin_with_recorded_old_frames();self.replies=False
        with self.assertRaisesRegex(ValueError,'handshake timed out'):self.d.snapshot('e')
        self.assertLessEqual(self.mono,10.254);self.assertEqual(self.d.actual_frames,0)
    def test_one_missing_new_axis_cannot_reuse_old_axis(self):
        self.begin_with_recorded_old_frames();self.frames([self.now]*8,axes=range(7));self.replies=False
        with self.assertRaisesRegex(ValueError,'handshake timed out'):self.d.snapshot('e')
    def test_exact_epoch_boundary_is_accepted_without_retimestamp(self):
        self.d.begin_disabled_handshake('e');stamp=self.d.state_barrier_ns
        self.frames([stamp]*8);self.replies=False;self.advance(.001)
        self.assertEqual(self.d.snapshot('e')['axis_timestamp_ns'],[stamp]*8)
    def test_post_epoch_but_expired_state_still_hits_original100ms(self):
        self.d.begin_disabled_handshake('e');stamp=self.now;self.advance(.101)
        self.frames([stamp]*8);self.replies=False
        with self.assertRaisesRegex(ValueError,'Local feedback expired'):self.d.snapshot('e')
    def test_fresh_enabled_or_faulted_reply_is_not_hidden(self):
        self.d.begin_disabled_handshake('e');self.frames([self.now]*8,status=1,axes=[0])
        with self.assertRaisesRegex(ValueError,'Enabled/faulted'):self.d.snapshot('e')
    def test_missing_kernel_timestamp_is_not_swallowed(self):
        self.begin_with_recorded_old_frames();frame,_,flags,peer=self.d.backend.monitor.frames[0]
        self.d.backend.monitor.frames[0]=(frame,[],flags,peer)
        with self.assertRaisesRegex(ValueError,'unique kernel timestamp'):self.d.snapshot('e')
    def test_future_kernel_timestamp_is_not_swallowed(self):
        self.d.begin_disabled_handshake('e');self.frames([self.now+1]*8)
        with self.assertRaisesRegex(ValueError,'in the future'):self.d.snapshot('e')
    def test_old_frame_flood_still_hits_original64_frame_bound(self):
        self.d.begin_disabled_handshake('e')
        for _ in range(8):self.frames([self.now-200_000_000]*8)
        with self.assertRaisesRegex(ValueError,'bounded receive work'):self.d.snapshot('e')
        self.d.backend.monitor.frames.clear()
    def test_filter_is_not_active_on_regular_or_control_reply_path(self):
        self.assertIsNone(self.d.feedback.disabled_epoch_ns)
        self.d.control_replies=True;self.d.feedback.samples.clear();self.frames([self.now-101_000_000]*8)
        before=self.d.backend.queries
        with self.assertRaisesRegex(ValueError,'Local feedback expired'):self.d.snapshot('e')
        self.assertEqual(before,self.d.backend.queries)
    def test_refresh_cannot_be_used_after_preload_or_enable(self):
        for name,value in [('actual_frames',8),('enable_calls',1),('control_replies',True)]:
            setattr(self.d,name,value)
            with self.assertRaisesRegex(ValueError,'before preload/enable'):self.d.begin_disabled_handshake('e')
            setattr(self.d,name,False if name=='control_replies' else 0)
    def test_old_program_binding_rejected_before_hardware_open(self):
        from openarm_control.runtime.active_runtime import load_preparation
        p=Path(__file__).parent/'runs/continuous_fix_hardware_preparation_20261029_v1/preparation.json'
        with self.assertRaisesRegex(ValueError,'Prepared program changed: '):load_preparation(p)
    def test_epoch_reset_needs_verified_disabled_state_and_correct_owner(self):
        before=copy.deepcopy(self.d.feedback.samples)
        with self.assertRaises(RuntimeError):self.d.begin_disabled_handshake('foreign')
        self.assertEqual(before,self.d.feedback.samples)
        self.d.bus.off_verified_ns.value=0
        with self.assertRaisesRegex(ValueError,'before preload/enable'):self.d.begin_disabled_handshake('e')
        self.assertEqual(before,self.d.feedback.samples)
    def test_delayed_watchdog_owner_start_and_stop_with_fake_transport(self):
        from openarm_control.hardware.native_can import startup_feedback
        from openarm_control.runtime.runtime_owner import RuntimeOwner
        import openarm_can as oa
        modules=dict(self.modules,root=Path(self.temp)/'integration')
        class ClockedBackend(Backend):
            # Distinct enable/disable events must follow the preceding reply,
            # just as they do on CAN; the fixture clock otherwise stands still.
            def enable_all(backend):self.advance(.000001);super().enable_all()
            def disable_all(backend):self.advance(.000001);super().disable_all()
        device=NativeLeftDevice(modules,self.d.permit,backend_factory=ClockedBackend,audit_factory=Audit)
        def feedback(module,reader):
            value=startup_feedback(module,reader)
            value.clock_ns=lambda:self.now;value.monotonic=lambda:self.mono
            # The frozen method binds its default sleep at import time; pair
            # it explicitly with this test's virtual monotonic clock.
            value.before_control=lambda:module.NativeFeedback.before_control(value,sleep=self.advance)
            return value
        class Watchdog:
            def start(watch):
                self.advance(.255)
                for i,age in enumerate(self.ages_ms):
                    stamp=self.now-round(age*1e6);sec,ns=divmod(stamp,1_000_000_000)
                    data=bytes([i+1,0x80,0,0x7f,0xf7,0xff,25,25])
                    device.backend.monitor.frames.append((struct.pack('=IB3x8s',i+17,8,data),
                        [(socket.SOL_SOCKET,64,struct.pack('=qq',sec,ns))],0,None))
            def beat(watch):pass
            def health(watch):pass
            def finish(watch,disabled):self.assertTrue(disabled)
        notes=[]
        recorder=SimpleNamespace(emit=lambda *a,**k:notes.append(a),health=lambda:None,close=lambda:None,
            reserve=lambda *a:SimpleNamespace(put=lambda *a,**k:notes.append(a),cancel=lambda:None))
        def core(row):
            packets=[]
            for i,motor in enumerate(device.backend.motors):
                packet=oa.CanPacketEncoder.create_mit_control_command(motor,oa.MITParam(0.,0.,0.,0.,0.))
                packets.append(dict(motor_id=i+1,can_id=i+1,payload_hex=bytes(packet.data).hex(),decoded_kp=0.,decoded_kd=0.))
            return SimpleNamespace(plan=dict(home_raw=row['feedback']['qpos_rad']),preload=lambda state:packets)
        with patch.object(device,'create_watchdog',return_value=Watchdog()),patch('openarm_control.hardware.native_can.startup_feedback',side_effect=feedback):
            owner=RuntimeOwner(device=device,clock=SimpleNamespace(wall_ns=lambda:self.now,monotonic_ns=lambda:round(self.mono*1e9)),
                lease_path=modules['root']/'left_arm_commissioning/can1-control.lock',recorder=recorder,core_factory=core,
                preflight_review=lambda state:dict(passed=True,scope='reviewed_native_start',plan_sha256='a'*64,scene_sha256='b'*64))
            try:
                state=owner.start();self.assertEqual(owner.phase,'RAMPING');self.assertEqual(state['motor_status_codes'],[1]*8)
                # Also discard any reply queued by the earlier owner query;
                # its epoch predates the injected watchdog-start backlog.
                self.assertGreaterEqual(device.feedback.metrics['discarded_pre_epoch_samples'],8)
                self.assertIsNone(device.feedback.disabled_epoch_ns)
            finally:
                if not owner.closed:owner.stop()
            self.assertTrue(owner.disabled_confirmed);self.assertIsNone(owner.fault)


if __name__=='__main__':unittest.main(verbosity=2)
