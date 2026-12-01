"""Offline regression tests. Fake native SDK only; no socket/driver opens."""
import dataclasses
import importlib
from itertools import count
from pathlib import Path
import socket
import struct
import sys
import time
import types
import unittest
from unittest.mock import patch

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "nodes/dora-openarm/src"),
                str(ROOT / "lib/openarm_driver/src")]
# Config import needs the module but tests inject a Config object, never parse YAML.
try:
    import yaml  # use installed parser when available
except ModuleNotFoundError:
    sys.modules.setdefault("yaml", types.ModuleType("yaml"))
sdk = types.ModuleType("openarm_can")
sdk.MotorType = types.SimpleNamespace(DM8009="DM8009", DM4340="DM4340", DM4310="DM4310")
sdk.CallbackMode = types.SimpleNamespace(STATE="STATE", PARAM="PARAM")
sdk.ControlMode = types.SimpleNamespace(POS_FORCE="POS_FORCE")
sdk.MITParam = lambda kp, kd, q, dq, tau: types.SimpleNamespace(
    kp=kp, kd=kd, q=q, dq=dq, tau=tau)
class Motor:
    def __init__(self, *args):
        pass
    @staticmethod
    def get_limit_param(kind):
        return types.SimpleNamespace(tMax=20)
sdk.Motor = Motor
sdk.OpenArm = lambda *a: (_ for _ in ()).throw(AssertionError("Real SDK factory forbidden"))
sdk.CanPacketDecoder = types.SimpleNamespace(
    parse_motor_param_data=lambda data: types.SimpleNamespace(
        valid=True, rid=data[3], value=int.from_bytes(bytes(data[4:8]), "little")),
    # Real native Python StateResult has NO error_code property.
    parse_motor_state_data=lambda motor, data: types.SimpleNamespace(
        valid=True, position=.25, velocity=0., torque=0., t_mos=20, t_rotor=21))
sys.modules["openarm_can"] = sdk

from dora_openarm.left_reply_audit import NativeReplyAudit, AxisState, Sample, SafetyFault
from dora_openarm.left_safe_driver import (
    NativeLeftDriver, SupportPlan, NATIVE_LIMITS, MOTOR_TYPES, CAN1_LOCK)
from dora_openarm.left_safe_node import NativeLeftSession
from openarm_driver.driver import SingleArmDriver


class Config:
    gripper = False
    moves = False
    offsets = np.zeros(8)
    def get_can_interface(self, side): return "can1"
    def get_gripper_posforce(self): return self.gripper
    def get_gripper_posforce_limits(self): return np.array([50., 1.])
    def get_motor_types(self): return MOTOR_TYPES.copy()
    def get_send_ids(self): return list(range(1, 9))
    def get_recv_ids(self): return list(range(17, 25))
    def get_joint_limits(self, side): return NATIVE_LIMITS.copy()
    def get_joint_offsets(self, side): return self.offsets.copy()
    def get_joint_delta_position_limits(self): return [.001] * 8
    def get_joint_velocity_limits(self): return [.05] * 8
    def get_default_kps(self): return np.array([70,70,70,60,10,10,10,10])
    def get_default_kds(self): return np.array([2.75,2.5,2,2,.7,.6,.5,.2])
    def get_start_config(self): return {"moves": [1] if self.moves else []}
    def get_stop_config(self): return {"moves": [1] if self.moves else []}


class Lease:
    def __init__(self): self.held = False; self.busy = False
    def acquire(self):
        if self.held or self.busy: raise SafetyFault("duplicate owner")
        self.held = True
    def release(self): self.held = False


class Can:
    def __init__(self):
        self.events = []
        self.q = np.array([.1,-.1,.2,.8,.1,0.,-.1,.2])
        self.enabled = False
        self.link = True
        self.fail_enable = False
        self.follow = True
        self.bus = types.SimpleNamespace(**{
            n: types.SimpleNamespace(count=0) for n in
            ("bus_off","error_passive","error_warning","ack_error","tx_overflow",
             "rx_overflow","tx_timeout","restarted","write_net_down",
             "write_no_buffer","write_other")})
    def init_arm_motors(self, *args):
        assert len(args) == 3  # no fourth modes argument: NO mode writes
        self.events.append(("init8", args))
    def init_gripper_motor(self, *args): raise AssertionError("POS_FORCE forbidden")
    def set_callback_mode_all(self, value): self.events.append(("callback", value))
    def get_arm(self): return self
    def get_bus_status(self): return self.bus
    def is_link_running(self): return self.link
    def recv_all(self, timeout): pass
    def refresh_all(self): self.events.append(("query_state",))
    def query_param_all(self, rid): self.events.append(("query_mode", rid))
    def enable_all(self):
        self.events.append(("enable",))
        if self.fail_enable: raise OSError("uncertain enable write")
        self.enabled = True
    def disable_all(self): raise AssertionError("Unconditional disable forbidden")
    def mit_control_all(self, params):
        self.events.append(("mit", tuple(params)))
        if self.enabled and self.follow:
            self.q = np.array([p.q for p in params])


class Audit:
    def __init__(self, can):
        self.can = can
        self.fail = None
        self.stale = False
        self.mode = 1
        self.status_override = None
        self.closed = False
        self.observed = None
    def close(self): self.closed = True
    def collect(self, kind, request):
        request()
        if self.fail == kind: raise SafetyFault("missing axis 8")
        now = time.time_ns() - (200_000_000 if self.stale else 0)
        if kind == "mode":
            values = (self.mode,) * 8
        else:
            code = int(self.can.enabled) if self.status_override is None else self.status_override
            values = tuple(AxisState(float(q),0.,0.,20,20,code) for q in self.can.q)
        sample = Sample(values, (now,) * 8)
        self.check_age(sample)
        self.observed = sample
        return sample
    def check_age(self, sample):
        if len(sample.values) != 8 or any(
                not 0 <= time.time_ns() - t <= 100_000_000 for t in sample.receipt_ns):
            raise SafetyFault("stale axis")


PLAN = SupportPlan(
    seed_kps=(1,)*8, seed_kds=(.1,)*8, seed_torques=(.1,)*8,
    hold_kps=(2,)*8, hold_kds=(.15,)*8, hold_torques=(.2,)*8,
    torque_limits=(1,)*8, ramp_steps=2,
    calibration_reference="OFFLINE FIXTURE ONLY",
    loaded_support_reference="OFFLINE FIXTURE ONLY",
    fault_handoff_reference="OFFLINE FIXTURE ONLY")


def fresh_metadata():
    now = time.time_ns()
    return {"command_time_ns": now, "sample_time_ns": now}


class DriverTests(unittest.TestCase):
    def make(self, config=None, lease=None, setup=None):
        can = Can(); audit = Audit(can); lease = lease or Lease()
        if setup: setup(can, audit)
        driver = NativeLeftDriver(
            config or Config(), support_plan=PLAN, offline_test=True, lease=lease,
            openarm_factory=lambda interface, fd: can,
            audit_factory=lambda sdk, types: audit, sleep=lambda seconds: None)
        return driver, can, audit, lease

    def active(self):
        d, c, a, l = self.make()
        d.start()
        return d, c, a, l

    def test_default_gate_opens_nothing(self):
        with self.assertRaises(SafetyFault):
            NativeLeftDriver(Config(), support_plan=PLAN)
    def test_support_plan_rejects_each_axis_above_its_motor_rating(self):
        rated = (20., 20., 9., 9., 3., 3., 3., 3.)
        # Isolate the rated ceiling from the wider MIT protocol encoding range.
        with patch.object(sdk.Motor, "get_limit_param", return_value=types.SimpleNamespace(tMax=54.)):
            dataclasses.replace(PLAN, torque_limits=rated).validate(Config())
            for axis in range(8):
                over = list(rated)
                over[axis] += .01
                with self.subTest(axis=axis + 1), self.assertRaisesRegex(SafetyFault, f"J{axis + 1} .*rating"):
                    dataclasses.replace(PLAN, torque_limits=over).validate(Config())

    def test_missing_support_plan_opens_nothing(self):
        with self.assertRaises(SafetyFault):
            NativeLeftDriver(Config(), hardware_authorized=True)
    def test_constructor_reuses_native_but_does_not_query_or_enable(self):
        d,c,a,l = self.make()
        self.assertTrue(isinstance(d, SingleArmDriver))
        self.assertEqual([e[0] for e in c.events], ["init8","callback"])
        self.assertTrue(l.held)
    def test_pos_force_profile_rejected(self):
        c = Config(); c.gripper = True
        with self.assertRaises(SafetyFault): self.make(config=c)
    def test_fixed_home_config_rejected(self):
        c = Config(); c.moves = True
        with self.assertRaises(SafetyFault): self.make(config=c)
    def test_duplicate_owner_prevents_sdk_factory(self):
        lease = Lease(); lease.busy = True
        with self.assertRaises(SafetyFault): self.make(lease=lease)
    def test_missing_axis_prevents_preload_and_enable(self):
        d,c,a,l = self.make(); a.fail = "state"
        with self.assertRaises(SafetyFault): d.start()
        self.assertFalse(any(e[0] in ("mit","enable") for e in c.events))
        self.assertEqual(d.phase, "aborted"); self.assertFalse(l.held)
    def test_stale_axis_prevents_enable(self):
        d,c,a,l = self.make(); a.stale = True
        with self.assertRaises(SafetyFault): d.start()
        self.assertFalse(c.enabled)
    def test_mode_mismatch_prevents_enable(self):
        d,c,a,l = self.make(); a.mode = 4
        with self.assertRaises(SafetyFault): d.start()
        self.assertFalse(c.enabled)
    def test_unknown_or_already_enabled_not_disabled_proof(self):
        for code in (1,8,15):
            with self.subTest(code=code):
                d,c,a,l = self.make(); a.status_override = code
                with self.assertRaises(SafetyFault): d.start()
                self.assertFalse(any(e[0] == "enable" for e in c.events))
    def test_current_pose_preloaded_before_enable_and_no_home(self):
        d,c,a,l = self.make(); expected = c.q.copy(); d.start()
        packet_events = [e for e in c.events if e[0] in ("mit","enable")]
        self.assertEqual(packet_events[0][0], "mit")
        self.assertEqual(packet_events[1][0], "enable")
        for _, params in (e for e in packet_events if e[0] == "mit"):
            np.testing.assert_allclose([p.q for p in params], expected)
        self.assertAlmostEqual(packet_events[0][1][0].tau, .1)
        self.assertAlmostEqual(packet_events[-1][1][0].tau, .2)
    def test_sdk_enable_exception_latches_unknown_keeps_owner(self):
        d,c,a,l = self.make(); c.fail_enable = True
        with self.assertRaises(OSError): d.start()
        self.assertEqual(d.phase,"stop_unconfirmed")
        self.assertTrue(l.held); self.assertFalse(d.close()); self.assertTrue(l.held)

    def test_post_enable_query_preserves_gap_and_latches_mixed_status(self):
        driver, can, audit, lease = self.make()
        driver._sleep = lambda seconds: can.events.append(("wait", seconds))
        collect = audit.collect

        def with_disabled_axis(kind, request):
            sample = collect(kind, request)
            if can.enabled and kind == "state":
                values = list(sample.values)
                values[5] = dataclasses.replace(values[5], error_code=0)
                return dataclasses.replace(sample, values=tuple(values))
            return sample

        with patch.object(audit, "collect", with_disabled_axis):
            with self.assertRaises(SafetyFault) as failure:
                driver.start()
        self.assertIn("enabling: expected 1, received [1, 1, 1, 1, 1, 0, 1, 1]", str(failure.exception))
        index = next(i for i, e in enumerate(can.events) if e[0] == "enable")
        self.assertEqual(can.events[index + 1:], [("wait", .005), ("query_state",)])
        self.assertEqual(driver.phase, "stop_unconfirmed")
        self.assertTrue(lease.held)
    def test_no_restart_after_any_start_attempt(self):
        d,c,a,l = self.make(); a.fail = "state"
        with self.assertRaises(SafetyFault): d.start()
        a.fail = None
        with self.assertRaises(SafetyFault): d.start()
    def test_no_restart_after_success(self):
        d,c,a,l = self.active()
        with self.assertRaises(SafetyFault): d.start()
    def test_gripper_target_locked(self):
        d,c,a,l = self.active()
        q = d.start_qpos.copy(); q[7] += .001
        count = sum(e[0]=="mit" for e in c.events)
        with self.assertRaises(SafetyFault):
            d.send_position(q,start_epoch=d.epoch,command_seq=1,**fresh_metadata())
        self.assertEqual(count,sum(e[0]=="mit" for e in c.events))
    def test_stale_feedback_blocks_new_commands_and_return(self):
        d,c,a,l = self.active(); a.stale = True
        count = sum(e[0]=="mit" for e in c.events)
        with self.assertRaises(SafetyFault):
            d.send_position(d.start_qpos,start_epoch=d.epoch,command_seq=1,**fresh_metadata())
        d.tick()
        self.assertEqual(count,sum(e[0]=="mit" for e in c.events))
        self.assertEqual(d.phase,"stop_unconfirmed")
    def test_bad_epoch_or_sequence_latches(self):
        for epoch, seq in ((None,1),("old",1),("current",True),("current",0)):
            d,c,a,l = self.active()
            with self.assertRaises(SafetyFault):
                d.send_position(d.start_qpos,start_epoch=d.epoch if epoch=="current" else epoch,
                                command_seq=seq,**fresh_metadata())
    def test_replayed_sequence_never_sent(self):
        d,c,a,l = self.active()
        d.send_position(d.start_qpos,start_epoch=d.epoch,command_seq=1,**fresh_metadata())
        with self.assertRaises(SafetyFault):
            d.send_position(d.start_qpos,start_epoch=d.epoch,command_seq=1,**fresh_metadata())
    def test_step_total_and_nonfinite_bounds(self):
        for delta in (.002, .051, float("nan")):
            d,c,a,l = self.active(); q=d.start_qpos.copy(); q[0]+=delta
            d.last_command_time_s -= .02
            with self.assertRaises(SafetyFault):
                d.send_position(q,start_epoch=d.epoch,command_seq=1,**fresh_metadata())
    def test_bounded_return_to_capture_holds_and_retains_lease(self):
        d,c,a,l = self.active()
        q=d.start_qpos.copy(); q[0]+=.0005; d.last_command_time_s-=.02
        d.send_position(q,start_epoch=d.epoch,command_seq=1,**fresh_metadata())
        d.finish_return(d.epoch); d.last_command_time_s-=.02; d.tick()
        self.assertEqual(d.phase,"finished")
        np.testing.assert_allclose(c.q, d.start_qpos)
        self.assertTrue(c.enabled); self.assertTrue(l.held)
    def test_return_timeout_latches_without_fixed_stop(self):
        d,c,a,l = self.active(); d.finish_return(d.epoch); d.return_deadline-=4
        count=sum(e[0]=="mit" for e in c.events)
        with self.assertRaises(SafetyFault): d.tick()
        self.assertEqual(count,sum(e[0]=="mit" for e in c.events))
        self.assertEqual(d.phase,"stop_unconfirmed")
    def test_ten_second_deadline_finishes_without_new_command(self):
        d,c,a,l = self.active(); d.active_deadline-=11
        self.assertFalse(d.send_position(d.start_qpos,start_epoch=d.epoch,command_seq=1,**fresh_metadata()))
        self.assertEqual(d.phase,"returning")
        d.last_command_time_s-=.02; d.tick(); self.assertEqual(d.phase,"finished")
    def test_abort_never_disables_or_returns(self):
        d,c,a,l=self.active(); count=len(c.events); d.stop(); d.tick()
        self.assertEqual(len(c.events),count)
        self.assertFalse(d.close()); self.assertTrue(l.held)
    def test_bus_error_blocks(self):
        d,c,a,l=self.active(); c.bus.bus_off.count=1
        with self.assertRaises(SafetyFault): d.tick()
        self.assertEqual(d.phase,"stop_unconfirmed")
    def test_external_disabled_proof_required_to_release(self):
        d,c,a,l=self.active(); d.stop()
        with self.assertRaises(SafetyFault): d.confirm_external_disabled_handoff()
        self.assertTrue(l.held)
        c.enabled=False; d.confirm_external_disabled_handoff()
        self.assertFalse(l.held); self.assertEqual(d.phase,"closed")
    def test_snapshot_not_restamped(self):
        d,c,a,l=self.active(); stamp=d.sample.sample_time_ns
        time.sleep(.001)
        self.assertEqual(d.sample.sample_time_ns,stamp)
    def test_canonical_can1_lock_path(self):
        self.assertEqual(str(CAN1_LOCK).replace("\\","/"),
            "/home/timesame/openarm_reproduce_20261017/left_arm_commissioning/can1-control.lock")


    def test_stale_command_generation_blocks_even_with_fresh_can(self):
        d,c,a,l=self.active()
        with self.assertRaisesRegex(SafetyFault, r"command_age_ns=\d+, observation_age_ns=\d+"):
            d.send_position(d.start_qpos,start_epoch=d.epoch,command_seq=1,
                command_time_ns=time.time_ns()-101_000_000,
                sample_time_ns=time.time_ns()-110_000_000)
    def test_missing_command_timestamps_block(self):
        d,c,a,l=self.active()
        with self.assertRaisesRegex(SafetyFault, "got NoneType and NoneType"):
            d.send_position(d.start_qpos,start_epoch=d.epoch,command_seq=1)
    def test_active_tick_does_not_compete_with_smoother_dispatch(self):
        for order in ("tick_first", "command_first"):
            d,c,a,l=self.active(); previous=d.last_command_time_s
            count=sum(e[0]=="mit" for e in c.events)
            q=d.start_qpos.copy(); q[0]+=.0005
            d.last_command_time_s-=.02
            if order=="tick_first":
                expected_time=d.last_command_time_s; d.tick()
                self.assertEqual(expected_time,d.last_command_time_s)
            d.send_position(q,start_epoch=d.epoch,command_seq=1,**fresh_metadata())
            if order=="command_first": d.tick()
            self.assertEqual(sum(e[0]=="mit" for e in c.events),count+1)
            self.assertEqual(d.phase,"active")
    def test_missing_smoother_heartbeat_latches(self):
        d,c,a,l=self.active(); d.command_watchdog_at-=.201
        count=sum(e[0]=="mit" for e in c.events)
        with self.assertRaises(SafetyFault): d.tick()
        self.assertEqual(count,sum(e[0]=="mit" for e in c.events))
        self.assertEqual(d.phase,"stop_unconfirmed")


    def test_timeout_then_escape_is_idempotent(self):
        d,c,a,l=self.active(); d.active_deadline-=11
        d.last_command[0]+=.0005; c.q[0]+=.0005
        d.last_command_time_s=time.monotonic()
        d.tick(); phase=d.phase
        deadline=d.return_deadline; count=sum(e[0]=="mit" for e in c.events)
        self.assertFalse(d.finish_return(d.epoch))
        self.assertEqual(d.phase,phase); self.assertEqual(d.return_deadline,deadline)
        self.assertEqual(count,sum(e[0]=="mit" for e in c.events))
    def test_finish_then_queued_current_command_is_dropped(self):
        d,c,a,l=self.active(); d.finish_return(d.epoch)
        before=d.last_command.copy(); count=sum(e[0]=="mit" for e in c.events)
        self.assertFalse(d.send_position(before,start_epoch=d.epoch,command_seq=2,**fresh_metadata()))
        self.assertEqual(d.phase,"returning")
        np.testing.assert_array_equal(d.last_command,before)
        self.assertEqual(count,sum(e[0]=="mit" for e in c.events))
        with self.assertRaises(SafetyFault):
            d.send_position(before,start_epoch="old",command_seq=3,**fresh_metadata())
    def test_command_and_observation_expiry_during_query_are_identified(self):
        for command_ms, observation_ms in ((95, 105), (5, 195), (95, 195)):
            with self.subTest(command_ms=command_ms, observation_ms=observation_ms):
                driver, can, _, _ = self.active()
                mit_count = sum(event[0] == "mit" for event in can.events)
                start_ns = time.time_ns()
                end_ns = start_ns + 10_000_000
                with patch.object(driver, "set_latest_state"), patch.object(
                        time, "time_ns", side_effect=[start_ns, end_ns]):
                    with self.assertRaises(SafetyFault) as failure:
                        driver.send_position(driver.start_qpos, start_epoch=driver.epoch,
                                             command_seq=1, command_time_ns=start_ns - command_ms * 1_000_000,
                                             sample_time_ns=start_ns - observation_ms * 1_000_000)
                self.assertIn(f"command_invalid={command_ms + 10 > 100}, "
                              f"observation_invalid={observation_ms + 10 > 200}", str(failure.exception))
                self.assertIn("validation_and_feedback_ns=10000000", str(failure.exception))
                self.assertEqual(mit_count, sum(event[0] == "mit" for event in can.events))


class RawAuditTests(unittest.TestCase):
    def audit(self):
        a=NativeReplyAudit.__new__(NativeReplyAudit)
        a.sdk=sdk; a.motors=tuple(Motor() for _ in range(8))
        a.clock_ns=time.time_ns; a.monotonic=time.monotonic
        return a
    def test_native_state_decoder_with_wire_status(self):
        a=self.audit(); result=a._decode(0,bytes([0x11,0,0,0,0,0,20,21]),"state")
        self.assertEqual(result.error_code,1); self.assertEqual(result.position,.25)
    def test_sdk_cache_retains_per_axis_receipt_and_falls_back_when_stale(self):
        audit = self.audit()
        frame = bytes([0x11,0,0,0,0,0,20,21])
        v = audit._decode(0,frame,"state")
        motor = types.SimpleNamespace(get_position=lambda:v.position, get_velocity=lambda:v.velocity,
            get_torque=lambda:v.torque, get_state_tmos=lambda:v.t_mos, get_state_trotor=lambda:v.t_rotor,
            get_error_code=lambda:1)
        prev = Sample((v,)*8,(1000,)*8)
        audit.clock_ns = lambda:2000
        frames = iter([(0,frame,1900)])
        audit._receive = lambda:next(frames,None)
        sample = audit.sdk_state([motor]*8,prev)
        self.assertEqual(sample.receipt_ns,(1900,)+(1000,)*7)
        audit.clock_ns = lambda:1001+audit.MAX_AGE_NS
        self.assertIsNone(audit.sdk_state([motor]*8,sample))
    def test_param_in_state_window_rejected_not_counted(self):
        a=self.audit()
        for marker in (0x33, 0x55):
            with self.assertRaises(SafetyFault):
                a._decode(0,bytes([1,0,marker,10,1,0,0,0]),"state")
    def test_position_low_byte_can_match_param_opcode(self):
        a=self.audit()
        for status in (0, 1):
            for marker in (0x33, 0x55):
                payload = bytes([(status << 4) | 1, 0x80, marker, 0x7f, 0xf8, 0, 20, 21])
                self.assertEqual(a._decode(0, payload, "state").error_code, status)
    def test_mode_read_rid10_and_mit_only(self):
        a=self.audit()
        self.assertEqual(a._decode(0,bytes([1,0,0x33,10,1,0,0,0]),"mode"),1)
        for payload in ([1,0,0x55,10,1,0,0,0], [1,0,0x33,9,1,0,0,0],
                        [1,0,0x33,10,4,0,0,0], [2,0,0x33,10,1,0,0,0]):
            with self.assertRaises(SafetyFault): a._decode(0,bytes(payload),"mode")
    def test_state_id_and_fault_rejected(self):
        a=self.audit()
        for d0 in (0x12,0x81,0xF1):
            with self.assertRaises(SafetyFault):
                a._decode(0,bytes([d0,0,0,0,0,0,20,21]),"state")
    def frame(self, stamp=None, canid=0x11, length=8, ancillary=True):
        raw=struct.pack("=IBBBB64s",canid,length,0,0,0,bytes([1,0,0,0,0,0,20,21]))
        stamp=stamp or time.time_ns()
        anc=[(socket.SOL_SOCKET,NativeReplyAudit.SO_TIMESTAMPNS,
              struct.pack("@ll",stamp//10**9,stamp%10**9))] if ancillary else []
        return raw,anc,0,None
    def test_kernel_timestamp_kept_exactly(self):
        a=self.audit(); stamp=time.time_ns()-50_000_000
        a.sock=types.SimpleNamespace(recvmsg=lambda *args:self.frame(stamp))
        self.assertEqual(a._receive()[2],stamp)
    def test_missing_kernel_timestamp_rejected(self):
        a=self.audit(); a.sock=types.SimpleNamespace(recvmsg=lambda *args:self.frame(ancillary=False))
        with self.assertRaises(SafetyFault): a._receive()
    def test_error_flags_and_wrong_length_rejected(self):
        for canid,length in ((0x20000011,8),(0x11,7),(0x19,8)):
            a=self.audit()
            a.sock=types.SimpleNamespace(recvmsg=lambda *args:self.frame(canid=canid,length=length))
            with self.assertRaises(SafetyFault): a._receive()
    def test_missing_and_stale_receipts_rejected(self):
        a=self.audit()
        for stamps in ((time.time_ns(),)*7, (time.time_ns()-101_000_000,)*8):
            with self.assertRaises(SafetyFault): a.check_age(Sample((1,)*len(stamps),stamps))


    def test_filter_contract_excludes_other_socket_tx_and_keeps_replies(self):
        options=[]
        sock=types.SimpleNamespace(
            setsockopt=lambda *args:options.append(args),
            setblocking=lambda flag:None, bind=lambda address:None, close=lambda:None)
        # Windows has no AF_CAN constants; tests inject Linux constants only.
        with patch.multiple(socket, AF_CAN=29, SOL_CAN_RAW=101,
                            CAN_RAW=1, CAN_RAW_FILTER=1, CAN_RAW_FD_FRAMES=5, create=True):
            NativeReplyAudit(sdk,["DM8009"]*8,socket_factory=lambda *args:sock)
        payload=[o[2] for o in options if o[:2]==(101,1)][0]
        filters=list(struct.iter_unpack("=II",payload))
        def accepted(canid):
            return any(canid & mask == ident & mask for ident,mask in filters)
        self.assertTrue(all(accepted(i) for i in range(17,25)))
        self.assertTrue(all(not accepted(i) for i in list(range(1,9))+[0x7FF,0x80000011,0x40000011]))


    def test_missing_response_window_is_bounded_and_queries_once(self):
        a=self.audit(); a.sock=object()
        a._receive=lambda:None
        counter=[0.]
        def clock():
            counter[0]+=.01
            return counter[0]
        a.monotonic=clock; requests=[]
        with patch("dora_openarm.left_reply_audit.select.select",return_value=([a.sock],[],[])):
            with self.assertRaises(SafetyFault):
                a.collect("state",lambda:requests.append(1))
        self.assertEqual(requests,[1]); self.assertLess(counter[0],.2)
    def collect_replies(self, replies, now_ns=1000, tick_s=.001):
        """Frame receipt offsets are relative to the query boundary."""
        barrier = 1_000_000_000
        audit = self.audit()
        audit.sock = object()
        wall_ns = barrier
        ticks = count()
        audit.clock_ns = lambda: wall_ns
        audit.monotonic = lambda: next(ticks) * tick_s
        pending = iter(())
        audit._receive = lambda: next(pending, None)
        requests = []

        def send_query():
            nonlocal wall_ns, pending
            requests.append("state")
            wall_ns = barrier + now_ns
            pending = iter(
                (axis, bytes([(status << 4) | (axis + 1), 0, 0, 0, 0, 0, 20, 21]), barrier + offset)
                for axis, status, offset in replies
            )

        try:
            with patch("dora_openarm.left_reply_audit.select.select", return_value=([audit.sock], [], [])):
                return audit.collect("state", send_query)
        finally:
            self.assertEqual(requests, ["state"])

    def test_pre_request_replies_do_not_replace_current_axis_or_complete_the_batch(self):
        fresh = [(axis, 1, axis + 1) for axis in range(8)]
        replies = [(7, 0, -10), *fresh[:7], (5, 0, 0), fresh[7]]
        sample = self.collect_replies(replies)
        self.assertEqual([v.error_code for v in sample.values], [1] * 8)
        self.assertEqual(sample.receipt_ns, tuple(1_000_000_000 + i for i in range(1, 9)))

    def test_axis_with_only_pre_request_reply_is_missing(self):
        replies = [(7, 1, -1), *((axis, 1, axis + 1) for axis in range(7))]
        with self.assertRaisesRegex(SafetyFault, "Missing fresh") as caught:
            self.collect_replies(replies)
        self.assertIn("pre-request", str(caught.exception))
        self.assertIn("[8]", str(caught.exception))

    def test_future_and_expired_kernel_receipts_still_fault(self):
        for offset, now_ns, message in [
            (1001, 1000, "future"),
            (1, NativeReplyAudit.MAX_AGE_NS + 2, "stale"),
        ]:
            with self.subTest(offset=offset, now_ns=now_ns):
                with self.assertRaisesRegex(SafetyFault, message):
                    self.collect_replies([(0, 1, offset)], now_ns=now_ns)

    def test_backlog_over_256_old_receipts_does_not_require_an_empty_read(self):
        old = [(0, 0, -200_000_000)] * 300
        fresh = [(axis, 1, axis + 1) for axis in range(8)]
        sample = self.collect_replies(old + fresh, tick_s=.0001)
        self.assertEqual([v.error_code for v in sample.values], [1] * 8)

    def test_realtime_before_query_clock_latches_even_if_receipt_age_is_positive(self):
        with self.assertRaisesRegex(SafetyFault, "clock moved backwards"):
            self.collect_replies([(0, 1, -50)], now_ns=-10)

    def test_pre_request_motor_fault_is_not_discarded_as_a_residual(self):
        replies = [(3, 8, -10), *((axis, 1, axis + 1) for axis in range(8))]
        with self.assertRaises(SafetyFault) as caught:
            self.collect_replies(replies)
        self.assertIn("fault", str(caught.exception).lower())


class RouterTests(unittest.TestCase):
    def test_active_before_position_and_matching_sample_time(self):
        helper=DriverTests(); d,c,a,l=helper.make(); out=[]
        s=NativeLeftSession(lambda:d,lambda *args:out.append(args))
        s.handle("command","start")
        self.assertEqual([x[0] for x in out],["session","session","position"])
        self.assertEqual(out[1][1]["phase"],"active")
        self.assertEqual(out[2][2]["sample_time_ns"],d.sample.sample_time_ns)
        self.assertEqual(out[2][2]["start_epoch"],d.epoch)
    def test_repeat_start_no_reconstruction(self):
        helper=DriverTests(); d,c,a,l=helper.make(); calls=[]
        s=NativeLeftSession(lambda:(calls.append(1) or d),lambda *args:None)
        s.handle("command","start"); s.handle("command","start")
        self.assertEqual(len(calls),1); self.assertEqual(d.phase,"stop_unconfirmed")
    def test_upstream_closed_not_disable(self):
        helper=DriverTests(); d,c,a,l=helper.make()
        s=NativeLeftSession(lambda:d,lambda *args:None); s.handle("command","start")
        s.handle("INPUT_CLOSED"); self.assertEqual(d.phase,"active"); self.assertTrue(c.enabled)
    def test_finish_metadata_required(self):
        helper=DriverTests(); d,c,a,l=helper.make()
        s=NativeLeftSession(lambda:d,lambda *args:None); s.handle("command","start")
        s.handle("finish_return",True,{})
        self.assertEqual(d.phase,"stop_unconfirmed")


class PipelineHeartbeatIntegrationTests(unittest.TestCase):
    def test_real_smoother_holds_before_key_then_native_driver_accepts_target(self):
        # Real smoother numeric/event logic connected to the actual native
        # subclass/router. Only Dora, Arrow, SDK, CAN audit and lease are fake.
        import test_native_pipeline as pipeline
        helper=DriverTests(); d,c,a,l=helper.make(); reports=[]
        owner=NativeLeftSession(lambda:d,lambda *args:reports.append(args))
        owner.handle("command","start")
        captured=d.start_qpos.copy()
        captured_session=next(row for name,row,meta in reports
                              if name=="session" and row["phase"]=="active")
        self.assertEqual(captured_session["captured_qpos"],captured.tolist())
        self.assertEqual(captured_session["captured_sample_time_ns"],d.captured_sample_time_ns)
        # Small permissible post-ramp measurement differences must NOT change
        # the captured command/gripper anchor used by downstream nodes.
        c.q[0]+=.0004
        c.q[7]+=.001
        class Bridge(pipeline.Node):
            def send_output(self,name,value,metadata=None):
                super().send_output(name,value,metadata)
                if name=="move_position_right":
                    owner.handle("move_position",value.to_pylist()[0]["qpos"],metadata)
        node=Bridge([])
        def feedback():
            state=d.fetch_state()
            return pipeline.event("current_position","qpos",state["qpos"],
                {"start_epoch":d.epoch,"sample_time_ns":d.sample.sample_time_ns})
        def key_target():
            target=captured.copy();target[0]+=.0005
            return pipeline.event("target_position","qpos",target,
                {"start_epoch":d.epoch,"command_seq":1,
                 "sample_time_ns":d.sample.sample_time_ns})
        checkpoints=[]
        node.script=[pipeline.event("session",values=[captured_session]),feedback]
        began=time.monotonic()
        for i in range(15):
            # Alternating timer order models independent native Dora sources.
            node.script += [lambda:time.sleep(.02),feedback]
            if i%2==0:node.script += [lambda:owner.handle("tick")]
            node.script += [pipeline.event("tick")]
            if i%2:node.script += [lambda:owner.handle("tick")]
        node.script += [lambda:checkpoints.append(
            (d.phase,time.monotonic()-began,len(node.sent("move_position_right"))))]
        node.script += [key_target]
        for _ in range(4):
            node.script += [lambda:time.sleep(.02),feedback,pipeline.event("tick"),
                            lambda:owner.handle("tick")]
        with pipeline.loaded(pipeline.SM,node) as smoother:
            smoother.main()
        self.assertEqual(checkpoints[0][0],"active")
        self.assertGreater(checkpoints[0][1],.2)
        self.assertEqual(checkpoints[0][2],15)
        outputs=node.sent("move_position_right")
        self.assertTrue(all(np.allclose(x[1][0]["qpos"],captured) for x in outputs[:15]))
        self.assertEqual(d.phase,"active")
        self.assertGreater(d.last_command[0],captured[0])
        self.assertLessEqual(d.last_command[0]-captured[0],.0005+1e-7)
        self.assertEqual(d.command_seq,len(outputs))


if __name__=="__main__":
    unittest.main(verbosity=2)
