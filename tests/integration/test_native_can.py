from openarm_control.paths import CONFIG_ROOT
"""真实适配的软件回归：真实SDK/NativeFeedback配合替身I/O，测试不打开CAN。"""
from collections import Counter
import copy
import json
from pathlib import Path
import socket
import struct
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from openarm_control.servo.encode_only import forbid_hardware_io
from openarm_control.hardware.native_can import (NativeLeftDevice,NativePermit,NativeFence,QueryFrameAudit,NativeSDKBackend,
                        native_modules,restore_mit_params,packet_bytes)
from openarm_control.hardware.native_watchdog import emergency_disable_frames,native_emergency_disable
from openarm_control.simulation.runtime_fake import PartialFakeSend
from openarm_control.runtime.runtime_owner import RuntimeOwner
from openarm_control.runtime.runtime_services import OwnerLease
from openarm_control.hardware.feedback_receive import continuous_feedback,ReplyTiming,configure_receiver


class Monitor:
    def __init__(self):self.frames=[];self.closed=False
    def setsockopt(self,*args):pass
    def recvmsg(self,*args):
        if not self.frames:raise BlockingIOError
        return self.frames.pop(0)
    def recv(self,*args):raise BlockingIOError
    def close(self):self.closed=True


class Audit:
    def __init__(self,read_only=True):self.counts=Counter();self.unexpected=[];self.failure=False;self.receive_limits=[]
    def drain(self,*,max_frames=64):
        self.receive_limits.append(max_frames)
        if self.failure:raise ValueError('injected audit failure')
    def close(self):pass


class Backend:
    def __init__(self,modules):
        import openarm_can as oa
        self.oa=oa;self.monitor=Monitor();self.motors=[oa.Motor(t,i+1,i+17) for i,t in enumerate(modules['execution_core'].TYPES)]
        self.arm=self;self.reader=(self,self.monitor);self.writes_ok=0;self.healthy=True
        self.enabled=False;self.control=[];self.queries=0;self.callbacks=[];self.fail_index=None;self.post=None
    def modes(self):return [1]*8
    def is_bus_healthy(self):return self.healthy
    def get_bus_status(self):
        names='ack_error bus_off error_frames error_passive error_warning last_write_errno rec restarted rx_overflow tec tx_overflow tx_timeout write_net_down write_no_buffer write_other'.split()
        return SimpleNamespace(**{k:0 for k in names},writes_ok=self.writes_ok)
    def refresh_all(self):
        self.queries+=1;self.writes_ok+=8
        stamp=time.time_ns()-getattr(self,'query_reply_lag_ns',1_000_000);seconds,nanos=divmod(stamp,1_000_000_000)
        for i in range(8):
            data=bytes([(16 if self.enabled else 0)|(i+1),0x80,0,0x7f,0xf7,0xff,25,25])
            frame=struct.pack('=IB3x8s',i+17,8,data)
            self.monitor.frames.append((frame,[(socket.SOL_SOCKET,64,struct.pack('=qq',seconds,nanos))],0,None))
    def recv_all(self,timeout):self.callbacks.append(timeout)
    def get_arm(self):return self
    def mit_control_one(self,index,param):
        if self.fail_index==index:raise RuntimeError('injected native write fault')
        self.control.append(packet_bytes(self.oa.CanPacketEncoder.create_mit_control_command(self.motors[index],param)))
        self.writes_ok+=1
        if self.post:self.post(index)
        # Model the motor's real reply to each MIT command, with its own
        # receive timestamp rather than reusing a preceding query's cache.
        seconds,nanos=divmod(time.time_ns(),1_000_000_000)
        data=bytes([(16 if self.enabled else 0)|(index+1),0x80,0,0x7f,0xf7,0xff,25,25])
        self.monitor.frames.append((struct.pack('=IB3x8s',index+17,8,data),
            [(socket.SOL_SOCKET,64,struct.pack('=qq',seconds,nanos))],0,None))
    def enable_all(self):self.enabled=True;self.writes_ok+=8
    def disable_all(self):self.enabled=False;self.writes_ok+=8
    def close(self):self.monitor.close()


class NativeCases(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.barrier=forbid_hardware_io();cls.attempts=cls.barrier.__enter__()
        cls.modules=native_modules(CONFIG_ROOT/'baseline_manifest.json')
        import openarm_can as oa
        cls.oa=oa
    @classmethod
    def tearDownClass(cls):cls.barrier.__exit__(None,None,None)
    def setUp(self):self.temp=tempfile.TemporaryDirectory();self.leases=[];self.devices=[]
    def tearDown(self):
        for device in self.devices:
            if not device.closed:
                device.audit.failure=False;device.close('epoch')
        for lease in self.leases:lease.release()
        self.temp.cleanup()
    def permit(self):
        return NativePermit('a'*64,scene_sha256='b'*64,authorization=dict(hardware_execution_authorized=True,
            operator_present_and_path_clear=True,plan_sha256='a'*64,scene_sha256='b'*64,
            scope='continuous_left_runtime',right_arm_commanded=False,expires_at_unix=time.time()+60))
    def device(self,live=False):
        modules=dict(self.modules,root=Path(self.temp.name))
        lease=OwnerLease(modules['root']/'left_arm_commissioning/can1-control.lock');lease.acquire();self.leases.append(lease)
        d=NativeLeftDevice(modules,self.permit() if live else NativePermit('a'*64),backend_factory=Backend,audit_factory=Audit)
        d.attach('epoch',lease);self.devices.append(d);return d
    def packets(self,device):
        out=[]
        for i,m in enumerate(device.backend.motors):
            p=self.oa.CanPacketEncoder.create_mit_control_command(m,self.oa.MITParam(1.,.1,.1,0.,0.))
            out.append(dict(motor_id=i+1,can_id=i+1,payload_hex=bytes(p.data).hex(),decoded_kp=1.,decoded_kd=.1))
        return out

    def continuous(self,device):
        device.backend.query_reply_lag_ns=0
        def ready(readers,writers,errors,timeout):
            if device.backend.monitor.frames:return readers,[],[]
            time.sleep(min(timeout,.0005));return [],[],[]
        device.feedback=continuous_feedback(type(device.feedback),scheduler=lambda:dict(actual_priority=0),select_ready=ready)
        return device.feedback

    def test_continuous_receiver_reads_while_owner_is_idle_and_keeps_kernel_stamp(self):
        d=self.device();f=self.continuous(d);f.request()
        deadline=time.monotonic()+.1
        while len(f.samples)<8 and time.monotonic()<deadline:time.sleep(.001)
        self.assertEqual(len(f.samples),8)
        original=[f.samples[i][0] for i in range(8)];state=f.latest()
        self.assertEqual(state['axis_timestamp_ns'],original)
        self.assertEqual(d.backend.queries,1);self.assertEqual(d.backend.control,[])
        self.assertEqual(f.metrics['receiver_frames'],8)

    def test_idle_refresh_collects_new_measured_state_without_motion(self):
        d=self.device();f=self.continuous(d)
        d.control_replies=True;f.use_control_replies=True;f.last_control_end=time.monotonic()-.03
        self.assertEqual(d.idle_feedback_lead_ns(),20_000_000)
        before=time.time_ns()
        self.assertTrue(d.refresh_feedback_in_idle('epoch',time.monotonic_ns()+30_000_000))
        state=d.snapshot('epoch')
        self.assertGreaterEqual(min(state['axis_timestamp_ns']),before)
        self.assertEqual(state['motor_status_codes'],[0]*8)
        self.assertEqual(f.metrics['idle_refresh_queries'],1);self.assertEqual(f.metrics['recovery_queries'],0)
        self.assertEqual(d.actual_frames,0);self.assertEqual(d.backend.control,[])

    def test_idle_refresh_skips_insufficient_time_and_original_bus_spacing(self):
        d=self.device();f=self.continuous(d)
        d.control_replies=True;f.use_control_replies=True;f.last_control_end=time.monotonic()-.03
        self.assertFalse(d.refresh_feedback_in_idle('epoch',time.monotonic_ns()+2_000_000))
        f.last_request=time.monotonic()
        self.assertFalse(d.refresh_feedback_in_idle('epoch',time.monotonic_ns()+30_000_000))
        f.last_request=None;f.last_control_end=time.monotonic()
        self.assertFalse(d.refresh_feedback_in_idle('epoch',time.monotonic_ns()+30_000_000))
        self.assertEqual(d.backend.queries,0);self.assertEqual(d.actual_frames,0)

    def test_incomplete_idle_query_preserves_the_missing_axis_original_stamp(self):
        d=self.device();f=self.continuous(d);old=d.snapshot('epoch')
        original=d.backend.refresh_all
        def missing():
            with f.condition:
                original();d.backend.monitor.frames.pop()
        d.backend.refresh_all=missing
        d.control_replies=True;f.use_control_replies=True;f.last_control_end=time.monotonic()-.03
        f.last_request=time.monotonic()-.03
        self.assertFalse(d.refresh_feedback_in_idle('epoch',time.monotonic_ns()+30_000_000))
        self.assertEqual(f.samples[7][0],old['axis_timestamp_ns'][7])
        self.assertEqual(f.metrics['idle_refresh_incomplete'],1)
        self.assertEqual(d.last_control_reply_barrier_ns,0)
        self.assertEqual(d.actual_frames,0)

    def test_missing_mit_reply_recovers_once_with_new_measured_query(self):
        d=self.device();f=self.continuous(d);d.backend.enabled=True
        d.control_replies=True;f.use_control_replies=True;f.last_control_end=time.monotonic()-.05
        d.last_control_reply_barrier_ns=time.time_ns()-2_000_000;old=d.last_control_reply_barrier_ns
        with f.condition:
            d.backend.refresh_all();d.backend.monitor.frames.pop()
        state=d.snapshot('epoch')
        self.assertEqual(f.metrics['recovery_queries'],1)
        self.assertEqual(f.metrics['recovered_vectors'],1)
        self.assertEqual(d.backend.queries,2);self.assertEqual(d.backend.control,[])
        self.assertGreater(d.last_control_reply_barrier_ns,old)
        self.assertGreaterEqual(min(state['axis_timestamp_ns']),d.last_control_reply_barrier_ns)
        self.assertEqual(state['motor_status_codes'],[1]*8)
        self.assertTrue(f.use_control_replies)

    def test_persistent_missing_axis_stops_after_one_query_without_old_cache(self):
        d=self.device();f=self.continuous(d);d.backend.enabled=True
        original=d.backend.refresh_all
        def missing():
            with f.condition:
                original();d.backend.monitor.frames.pop()
        d.backend.refresh_all=missing
        d.control_replies=True;f.use_control_replies=True;f.last_control_end=time.monotonic()-.05
        d.last_control_reply_barrier_ns=time.time_ns()-2_000_000;missing()
        with self.assertRaisesRegex(ValueError,r'missing_axes=\[8\].*recovery_query=True'):d.snapshot('epoch')
        self.assertEqual(f.metrics['recovery_queries'],1);self.assertEqual(f.metrics['reply_timeouts'],1)
        self.assertEqual(d.backend.queries,2);self.assertEqual(d.backend.control,[])

    def test_continuous_parser_fault_is_latched_and_not_recovered_as_timeout(self):
        d=self.device();f=self.continuous(d)
        d.backend.monitor.frames.append((struct.pack('=IB3x8s',0x19,8,b'\0'*8),[],0,None))
        deadline=time.monotonic()+.1
        while not f.receiver_error and time.monotonic()<deadline:time.sleep(.001)
        with self.assertRaisesRegex(ValueError,'Unexpected native feedback identity'):f.latest()
        self.assertEqual(f.metrics['recovery_queries'],0)

    def test_reply_window_uses_complete_vector_p99_with_bounded_margin(self):
        timing=ReplyTiming();self.assertEqual(timing.window_s(),.010)
        for value in [1.]*99+[4.]:timing.observe(value)
        self.assertEqual(timing.window_s(),.003)
        for _ in range(256):timing.observe(6.)
        self.assertEqual(timing.window_s(),.008)
        for _ in range(256):timing.observe(40.)
        self.assertEqual(timing.window_s(),.020)

    def test_fifo99_permission_failure_is_reported_with_actual_priority(self):
        with patch('openarm_control.hardware.feedback_receive.os.sched_getaffinity',return_value={0,2}),\
             patch('openarm_control.hardware.feedback_receive.os.sched_setaffinity') as affinity,\
             patch('openarm_control.hardware.feedback_receive.os.sched_setscheduler',side_effect=PermissionError('denied')) as fifo,\
             patch('openarm_control.hardware.feedback_receive.os.sched_getscheduler',return_value=0),\
             patch('openarm_control.hardware.feedback_receive.os.sched_getparam',return_value=SimpleNamespace(sched_priority=0)):
            result=configure_receiver()
        affinity.assert_called_once_with(0,{2});self.assertEqual(fifo.call_args.args[2].sched_priority,99)
        self.assertEqual(result['actual_priority'],0);self.assertIn('permission_error',result)

    def test_readonly_denies_all_actuation_before_sdk_call(self):
        d=self.device()
        for action in [lambda:d.enable('epoch'),lambda:d.disable('epoch'),lambda:d.send('epoch',self.packets(d),lambda:None),d.create_watchdog]:
            with self.assertRaises(PermissionError):action()
        self.assertEqual(d.backend.writes_ok,0);self.assertEqual(d.backend.control,[])
        self.assertFalse(d.backend.enabled)

    def test_readonly_adapter_cannot_start_runtime_owner(self):
        d=self.device()
        with self.assertRaises(PermissionError):RuntimeOwner(device=d,clock=None,lease_path='',recorder=None,core_factory=None,preflight_review=None)
        self.assertFalse(d.backend.enabled)

    def test_native_feedback_uses_kernel_axis_stamps_and_one_reader(self):
        d=self.device();s=d.snapshot('epoch')
        self.assertEqual(len(s['axis_timestamp_ns']),8);self.assertEqual(s['timestamp_ns'],min(s['axis_timestamp_ns']))
        self.assertEqual(s['motor_status_codes'],[0]*8);self.assertEqual(d.backend.queries,1)
        self.assertTrue(all(t==0 for t in d.backend.callbacks));self.assertEqual(d.backend.control,[])
    def test_active_snapshot_waits_for_current_vector_without_queries_or_retimestamping(self):
        d=self.device();old=d.snapshot('epoch');queries=d.backend.queries
        barrier=time.time_ns();new=copy.deepcopy(old);stamp=barrier+1
        new['timestamp_ns']=stamp;new['axis_timestamp_ns']=[stamp]*8
        old['timestamp_ns']=barrier-98_000_000;old['axis_timestamp_ns']=[old['timestamp_ns']]*8
        d.control_replies=True;d.last_control_reply_barrier_ns=barrier
        with patch.object(d.feedback,'latest',side_effect=[old,new]) as latest:
            value=d.snapshot('epoch')
        self.assertEqual(latest.call_count,2);self.assertEqual(value['timestamp_ns'],stamp)
        self.assertEqual(d.backend.queries,queries);self.assertEqual(d.actual_frames,0)
    def test_active_snapshot_missing_reply_stops_instead_of_returning_old_cache(self):
        d=self.device();old=d.snapshot('epoch');queries=d.backend.queries
        d.control_replies=True;d.last_control_reply_barrier_ns=time.time_ns()
        with patch.object(d.feedback,'latest',return_value=old):
            with self.assertRaisesRegex(ValueError,'incomplete after10ms'):d.snapshot('epoch')
        self.assertEqual(d.backend.queries,queries);self.assertEqual(d.actual_frames,0)

    def test_wrong_interface_lease_refused_before_backend_open(self):
        modules=dict(self.modules,root=Path(self.temp.name));lease=OwnerLease(Path(self.temp.name)/'wrong.lock');lease.acquire();self.leases.append(lease)
        called=[]
        d=NativeLeftDevice(modules,NativePermit('a'*64),backend_factory=lambda m:called.append(m),audit_factory=Audit)
        with self.assertRaises(PermissionError):d.attach('epoch',lease)
        self.assertEqual(called,[])

    def test_mode_query_reads_new_sdk_value_copies_after_receive(self):
        backend=NativeSDKBackend.__new__(NativeSDKBackend)
        class Arm:
            def __init__(self):self.received=False;self.query_count=0
            def set_callback_mode_all(self,mode):pass
            def query_param_all(self,param):self.query_count+=1
            def recv_all(self,timeout):self.received=True
            def get_arm(self):return self
            def get_motors(self):
                value=1 if self.received else -1
                return [SimpleNamespace(get_param=lambda param,v=value:v) for _ in range(8)]
        backend.oa=self.oa;backend.arm=Arm();backend.monitor=Monitor()
        backend.motors=backend.arm.get_motors()
        self.assertEqual(backend.modes(),[1]*8)
        self.assertEqual([m.get_param(10) for m in backend.motors],[-1]*8)
        self.assertEqual(backend.arm.query_count,1)

    def test_geometry_hold_retains_only_existing_owner_after_authorization_expiry(self):
        d=self.device(live=True)
        with self.assertRaisesRegex(ValueError,'already enabled'):d.begin_geometry_hold('epoch')
        d.enable('epoch');d.snapshot('epoch');d.send('epoch',self.packets(d),lambda:None)
        d.snapshot('epoch');d.begin_geometry_hold('epoch')
        d.permit.now=lambda:d.permit.authorization['expires_at_unix']+1
        result=d.send('epoch',self.packets(d),lambda:None)
        self.assertEqual(result['actual_can_frames'],8)
        with self.assertRaisesRegex(RuntimeError,'cannot enable'):d.enable('epoch')
        with self.assertRaisesRegex(RuntimeError,'owner'):d.send('foreign',self.packets(d),lambda:None)
        d.bus.fenced.value=1
        with self.assertRaisesRegex(RuntimeError,'revoked'):d.send('epoch',self.packets(d),lambda:None)
        d.bus.fenced.value=0;d.disable('epoch')
        self.assertIsNone(d.geometry_hold_epoch)
        with self.assertRaises(PermissionError):d.send('epoch',self.packets(d),lambda:None)

    def test_normal_mit_authorization_still_expires_without_geometry_hold(self):
        d=self.device(live=True);d.enable('epoch');d.snapshot('epoch')
        d.permit.now=lambda:d.permit.authorization['expires_at_unix']+1
        with self.assertRaises(PermissionError):d.send('epoch',self.packets(d),lambda:None)
        self.assertEqual(len(d.backend.control),0)
        d.disable('epoch')

    def test_expired_scope_cannot_enable_but_can_finish_disable(self):
        permit=self.permit();permit.authorization['expires_at_unix']=time.time()-1
        with self.assertRaises(PermissionError):permit.require('enable')
        permit.require('disable')
        bad=dict(permit.authorization,plan_sha256='c'*64,expires_at_unix=time.time()+60)
        with self.assertRaises(PermissionError):NativePermit('a'*64,authorization=bad,scene_sha256='b'*64)

    def test_exact_sdk_bytes_survive_parameter_restoration(self):
        d=self.device(live=True);packets=self.packets(d)
        d.send('epoch',packets,lambda:None)
        self.assertEqual(d.backend.control,[(p['can_id'],bytes.fromhex(p['payload_hex'])) for p in packets])
        self.assertTrue(d.control_replies);self.assertEqual(d.actual_frames,8)

    def test_restore_random_and_boundary_codes_for_all_motor_types(self):
        rng=np.random.default_rng(42)
        for i,t in enumerate(self.modules['execution_core'].TYPES):
            motor=self.oa.Motor(t,i+1,i+17)
            cases=[[0]*5,[65535,4095,4095,4095,4095]]+[list(map(int,[rng.integers(0,65536),*rng.integers(0,4096,4)])) for _ in range(40)]
            for p,v,kp,kd,tau in cases:
                data=bytes([p>>8,p&255,v>>4,((v&15)<<4)|(kp>>8),kp&255,kd>>4,((kd&15)<<4)|(tau>>8),tau&255])
                packet=dict(can_id=i+1,payload_hex=data.hex());param=restore_mit_params(packet,motor,self.oa)
                self.assertEqual(bytes(self.oa.CanPacketEncoder.create_mit_control_command(motor,param).data),data)

    def test_wrong_last_packet_is_rejected_before_first_write(self):
        d=self.device(live=True);packets=self.packets(d);packets[-1]['can_id']=99
        with self.assertRaises(ValueError):d.send('epoch',packets,lambda:None)
        self.assertEqual(d.backend.control,[])

    def test_special_command_cannot_be_smuggled_in_mit_vector(self):
        d=self.device(live=True);packets=self.packets(d);packets[-1]['payload_hex']='fffffffffffffffc'
        with self.assertRaisesRegex(ValueError,'Special'):d.send('epoch',packets,lambda:None)
        self.assertEqual(d.backend.control,[])

    def test_partial_native_write_is_not_retried(self):
        d=self.device(live=True);d.backend.fail_index=3
        with self.assertRaises(PartialFakeSend) as e:d.send('epoch',self.packets(d),lambda:None)
        self.assertEqual(e.exception.completed,3);self.assertEqual(len(d.backend.control),3)

    def test_bus_fault_after_successful_write_preserves_known_count(self):
        d=self.device(live=True)
        def unhealthy(i):
            if i==2:d.backend.healthy=False
        d.backend.post=unhealthy
        with self.assertRaises(PartialFakeSend) as e:d.send('epoch',self.packets(d),lambda:None)
        self.assertEqual(e.exception.completed,3);self.assertEqual(d.actual_frames,3)

    def test_post_send_audit_failure_does_not_erase_eight_known_writes(self):
        d=self.device(live=True);d.backend.post=lambda i:setattr(d.audit,'failure',True) if i==7 else None
        with self.assertRaises(PartialFakeSend) as e:d.send('epoch',self.packets(d),lambda:None)
        self.assertEqual(e.exception.completed,8)

    def test_revoked_owner_cannot_send_after_gate_returns(self):
        d=self.device(live=True)
        def revoke():d.bus.fenced.value=1
        with self.assertRaises(PartialFakeSend) as e:d.send('epoch',self.packets(d),revoke)
        self.assertEqual(e.exception.completed,0);self.assertEqual(d.backend.control,[])

    def test_control_reply_mode_never_queries_and_bounds_missing_state_wait(self):
        d=self.device(live=True);d.snapshot('epoch');before=d.backend.queries
        d.send('epoch',self.packets(d),lambda:None);d.snapshot('epoch')
        self.assertEqual(d.backend.queries,before)
        d.feedback.samples={}
        with self.assertRaisesRegex(ValueError,'incomplete after10ms'):d.snapshot('epoch')
        self.assertEqual(d.backend.queries,before)

    def test_preload_keeps_queries_available_for_enable_handshake(self):
        d=self.device(live=True);packets=[]
        for i,m in enumerate(d.backend.motors):
            p=self.oa.CanPacketEncoder.create_mit_control_command(m,self.oa.MITParam(0.,0.,0.,0.,0.))
            packets.append(dict(motor_id=i+1,can_id=i+1,payload_hex=bytes(p.data).hex(),decoded_kp=0.,decoded_kd=0.))
        d.send('epoch',packets,lambda:None,preload=True);self.assertFalse(d.control_replies)
        d.enable('epoch');state=d.snapshot('epoch');self.assertEqual(state['motor_status_codes'],[1]*8)

    def test_slow_disabled_setup_requires_new_kernel_feedback_not_new_timestamps(self):
        d=self.device(live=True);old=d.snapshot('epoch');stamp=old['timestamp_ns']
        d.feedback.samples={i:(v[0]-200_000_000,v[1]) for i,v in d.feedback.samples.items()}
        d.begin_disabled_handshake('epoch');new=d.snapshot('epoch')
        self.assertGreater(new['timestamp_ns'],stamp);self.assertGreaterEqual(new['timestamp_ns'],d.state_barrier_ns)
        self.assertEqual(new['motor_status_codes'],[0]*8);self.assertEqual(d.actual_frames,0);self.assertEqual(d.enable_calls,0)

    def test_disabled_cache_refresh_cannot_mask_any_active_or_preloaded_feedback_gap(self):
        for enabled in (False,True):
            d=self.device(live=True);d.snapshot('epoch')
            if enabled:d.enable('epoch')
            else:d.actual_frames=8
            with self.assertRaisesRegex(ValueError,'before preload/enable'):d.begin_disabled_handshake('epoch')
            d.close('epoch');self.leases[-1].release()

    def test_active_receive_bound_is_unchanged_and_larger_batch_requires_disable(self):
        d=self.device(live=True);d.snapshot('epoch');self.assertEqual(d.audit.receive_limits[-1],64)
        d.enable('epoch');d.snapshot('epoch');self.assertEqual(d.audit.receive_limits[-1],64)
        d.disable('epoch');s=d.snapshot('epoch');self.assertEqual(s['motor_status_codes'],[0]*8)
        self.assertEqual(d.audit.receive_limits[-1],256)

    def test_close_does_not_disable_an_enabled_readonly_device(self):
        d=self.device();backend=d.backend;backend.enabled=True;d.close('epoch')
        self.assertTrue(backend.enabled);self.assertEqual(d.disable_calls,0)

    def test_readonly_preflight_full_pipeline_with_stub_io(self):
        from openarm_control.hardware.can_preflight import preflight_can_readonly
        modules=dict(self.modules,root=Path(self.temp.name));created=[]
        def factory(m,permit):
            d=NativeLeftDevice(m,permit,backend_factory=Backend,audit_factory=Audit);created.append(d);return d
        with patch('openarm_control.hardware.can_preflight.native_modules',return_value=modules):
            result=preflight_can_readonly(manifest='unused',output=Path(self.temp.name)/'preflight',duration_s=.5,
                device_factory=factory,link_reader=lambda:{'flags':['UP']})
        self.assertTrue(result['passed'],result['error']);self.assertGreaterEqual(result['distinct_snapshots'],10)
        self.assertEqual(result['control_frames_transmitted'],0);self.assertTrue(created[0].closed)
        self.assertEqual(created[0].enable_calls,0);self.assertEqual(created[0].disable_calls,0)

    def test_down_link_does_not_construct_backend(self):
        from openarm_control.hardware.can_preflight import preflight_can_readonly
        called=[]
        result=preflight_can_readonly(manifest='unused',output=Path(self.temp.name)/'down',
            device_factory=lambda *a:called.append(a),link_reader=lambda:{'flags':[]})
        self.assertFalse(result['passed']);self.assertIn('CAN1_DOWN',result['error']);self.assertEqual(called,[])

    def test_readonly_preflight_refuses_enabled_state_without_disabling(self):
        from openarm_control.hardware.can_preflight import preflight_can_readonly
        modules=dict(self.modules,root=Path(self.temp.name));created=[]
        def factory(m,permit):
            def backend(m):
                b=Backend(m);b.enabled=True;return b
            d=NativeLeftDevice(m,permit,backend_factory=backend,audit_factory=Audit);created.append(d);return d
        with patch('openarm_control.hardware.can_preflight.native_modules',return_value=modules):
            result=preflight_can_readonly(manifest='unused',output=Path(self.temp.name)/'enabled',duration_s=.5,
                device_factory=factory,link_reader=lambda:{'flags':['UP']})
        self.assertFalse(result['passed']);self.assertIn('no takeover',result['error']);self.assertEqual(created[0].disable_calls,0)


class FramePolicyCases(unittest.TestCase):
    def frame(self,ident,data):return struct.pack('=IB3x8s',ident,8,data)
    def test_repeated_disable_and_mirror_burst_exceeds_active_bound_but_fits_stop_bound(self):
        def burst():
            monitor=Monitor()
            for _ in range(6):
                for i in range(1,9):
                    frame=self.frame(i,b'\xff'*7+b'\xfd')
                    monitor.frames.extend([(frame,[],socket.MSG_DONTROUTE,None),(frame,[],0,None)])
            return monitor
        active=QueryFrameAudit(read_only=False,sock=burst())
        with self.assertRaisesRegex(ValueError,'receive work exceeded'):active.drain()
        stopped=QueryFrameAudit(read_only=False,sock=burst());stopped.drain(max_frames=256)
        self.assertEqual(stopped.counts['disable'],48);self.assertEqual(stopped.counts['remote_frames'],48)
        self.assertFalse(stopped.unexpected)
    def test_kernel_error_frame_is_preserved_before_aborting(self):
        audit=QueryFrameAudit(sock=Monitor());data=bytes([0,0x20,0,0,0,0,0,0])
        with self.assertRaisesRegex(ValueError,'CAN error frame'):
            audit.observe(self.frame(socket.CAN_ERR_FLAG|4,data),0)
        self.assertEqual(audit.can_errors[0]['payload_hex'],data.hex())
        self.assertEqual(audit.counts['can_error_frames'],1)
    def test_real_socket_setup_uses_linux_error_filter_when_python_symbol_missing(self):
        calls=[]
        class Sock(Monitor):
            def setsockopt(self,*a):calls.append(a)
            def bind(self,a):self.interface=a
            def setblocking(self,a):self.blocking=a
        sock=Sock()
        with patch('openarm_control.hardware.native_can.socket.socket',return_value=sock):
            audit=QueryFrameAudit()
        self.assertIn((socket.SOL_CAN_RAW,getattr(socket,'CAN_RAW_ERR_FILTER',2),struct.pack('=I',socket.CAN_ERR_MASK)),calls)
        self.assertEqual(sock.interface,('can1',));self.assertFalse(sock.blocking)
        audit.close();self.assertTrue(sock.closed)

    def test_audit_setup_failure_closes_socket_before_backend_can_open(self):
        class Sock(Monitor):
            def bind(self,a):raise OSError('injected bind failure')
        sock=Sock()
        with patch('openarm_control.hardware.native_can.socket.socket',return_value=sock):
            with self.assertRaisesRegex(OSError,'bind failure'):QueryFrameAudit()
        self.assertTrue(sock.closed)

    def test_readonly_whitelist_covers_only_eight_status_and_mode_reads(self):
        audit=QueryFrameAudit(sock=Monitor())
        for i in range(1,9):
            audit.observe(self.frame(0x7ff,bytes([i,0,0xcc,0,0,0,0,0])),socket.MSG_DONTROUTE)
            audit.observe(self.frame(0x7ff,bytes([i,0,0x33,10,0,0,0,0])),socket.MSG_DONTROUTE)
        self.assertEqual(audit.counts['state_query'],8);self.assertEqual(audit.counts['mode_query'],8)

    def test_enable_mode_write_zero_and_mit_all_refused(self):
        for ident,data in [(1,b'\xff'*7+b'\xfc'),(1,b'\xff'*7+b'\xfd'),
                           (1,b'\xff'*7+b'\xfe'),(1,b'\0'*8),(0x7ff,bytes([1,0,0x55,10,1,0,0,0]))]:
            audit=QueryFrameAudit(sock=Monitor())
            with self.assertRaises(ValueError):audit.observe(self.frame(ident,data),socket.MSG_DONTROUTE)
            self.assertEqual(len(audit.unexpected),1)

    def test_emergency_channel_contains_only_24_left_disable_frames(self):
        sent=[]
        class Sock:
            def setsockopt(self,*a):pass
            def bind(self,a):self.interface=a
            def settimeout(self,a):pass
            def send(self,data):sent.append(data);return len(data)
            def close(self):pass
        fence=NativeFence();native_emergency_disable(fence,socket_factory=lambda *a:Sock(),sleep=lambda _:None)
        self.assertTrue(fence.fenced.value);self.assertEqual(len(sent),24)
        for data in sent:
            ident,length=struct.unpack_from('=IB',data)
            self.assertIn(ident,range(1,9));self.assertEqual(length,8);self.assertEqual(data[8:16],b'\xff'*7+b'\xfd')


if __name__=='__main__':unittest.main()
