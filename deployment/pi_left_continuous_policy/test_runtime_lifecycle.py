"""P0.4b 生命周期故障注入。真实SDK只编码；独立进程只操作共享假状态。"""
import json
import multiprocessing as mp
from pathlib import Path
import signal
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

import numpy as np

from encode_only import forbid_hardware_io
from execution_journal import verify_journal
from runtime_fake import FakeBus,FakeLeftDevice,PartialFakeSend,ProcessWatchdog,watchdog_worker
from runtime_owner import RuntimeOwner
from runtime_services import BoundedRecorder,FakeClock,OwnerLease,runtime_signal_handlers


def lease_probe(path,connection):
    lease=OwnerLease(path)
    try:lease.acquire();connection.send('acquired');lease.release()
    except RuntimeError:connection.send('blocked')
    finally:connection.close()


class ServiceCases(unittest.TestCase):
    def test_exclusive_lease_across_process_and_clean_release(self):
        with tempfile.TemporaryDirectory() as d:
            path=Path(d)/'owner.lock';lease=OwnerLease(path);lease.acquire()
            ctx=mp.get_context('spawn');parent,child=ctx.Pipe()
            process=ctx.Process(target=lease_probe,args=(path,child));process.start();child.close()
            self.assertTrue(parent.poll(5.));self.assertEqual(parent.recv(),'blocked');process.join(2.)
            parent.close();lease.release();other=OwnerLease(path);other.acquire();other.release()

    def test_record_pair_reserved_before_dispatch_nonblocking(self):
        with tempfile.TemporaryDirectory() as d:
            entered=threading.Event();release=threading.Event()
            def sink(value):entered.set();release.wait(2.)
            writer=BoundedRecorder(Path(d)/'unused',capacity=2,sink=sink)
            token=writer.reserve(2);token.put('prepared',0,{},key='command')
            self.assertTrue(entered.wait(1.))
            with self.assertRaisesRegex(RuntimeError,'queue full'):writer.reserve()
            token.put('result',1,{},parent_key='command');token.cancel();release.set();writer.close()
            self.assertEqual(writer.written,2)

    def test_cancel_releases_uncommitted_slots(self):
        with tempfile.TemporaryDirectory() as d:
            writer=BoundedRecorder(Path(d)/'log.jsonl',capacity=2)
            ticket=writer.reserve(2);ticket.cancel();again=writer.reserve(2);again.cancel();writer.close()

    def test_async_disk_failure_is_latched(self):
        with tempfile.TemporaryDirectory() as d:
            def bad(_):raise OSError('injected disk failure')
            writer=BoundedRecorder(Path(d)/'unused',sink=bad);writer.emit('x',1,{})
            writer.thread.join(1.)
            with self.assertRaisesRegex(RuntimeError,'Recorder failed'):writer.reserve()
            with self.assertRaisesRegex(RuntimeError,'drain failed'):writer.close()

    def test_unresponsive_record_worker_has_bounded_close(self):
        with tempfile.TemporaryDirectory() as d:
            entered=threading.Event();release=threading.Event()
            def slow(_):entered.set();release.wait(2.)
            writer=BoundedRecorder(Path(d)/'unused',sink=slow);writer.emit('x',1,{})
            self.assertTrue(entered.wait(1.))
            with self.assertRaisesRegex(RuntimeError,'timed out'):writer.close(timeout=.02)
            release.set();writer.thread.join(1.);self.assertFalse(writer.thread.is_alive())


class WatchdogCases(unittest.TestCase):
    def test_poll_error_also_enters_emergency_disable(self):
        class BrokenReceive:
            def poll(self,timeout):raise BrokenPipeError('injected poll disconnect')
            def close(self):pass
        bus=FakeBus([0.]*8)
        for i in range(8):bus.enabled[i]=1
        watchdog_worker(BrokenReceive(),threading.Event(),bus)
        self.assertEqual(bus.trip_reason.value,1);self.assertEqual(list(bus.enabled),[0]*8)
        self.assertEqual(bus.emergency_count.value,3)
    def test_eof_fences_and_disables_without_any_sdk_import(self):
        bus=FakeBus([0.]*8)
        for i in range(8):bus.enabled[i]=1
        watch=ProcessWatchdog(bus);watch.start();watch.finish(False)
        self.assertEqual(list(bus.enabled),[0]*8);self.assertEqual(bus.emergency_count.value,3)
        self.assertEqual(bus.trip_reason.value,1);self.assertEqual(bus.worker_sdk_imported.value,0)

    def test_heartbeat_timeout_fences_resumed_sender(self):
        with tempfile.TemporaryDirectory() as d:
            bus=FakeBus([0.]*8);clock=FakeClock();lease=OwnerLease(Path(d)/'lock');lease.acquire()
            device=FakeLeftDevice(bus,clock);device.attach('e',lease);device.enable('e')
            watch=ProcessWatchdog(bus);watch.start();time.sleep(.58);watch.finish(False)
            self.assertEqual(bus.trip_reason.value,2)
            packets=[dict(motor_id=i+1,payload_hex='00'*8,decoded_position_rad=0.) for i in range(8)]
            with self.assertRaisesRegex(PartialFakeSend,'fenced'):device.send('e',packets,lambda:None)
            self.assertEqual(device.fake_frames,0);lease.release()

    def test_false_disarm_claim_falls_back_instead_of_suppressing_stop(self):
        bus=FakeBus([0.]*8)
        for i in range(8):bus.enabled[i]=1
        watch=ProcessWatchdog(bus);watch.start();watch.finish(True)
        self.assertEqual(bus.trip_reason.value,1);self.assertEqual(list(bus.enabled),[0]*8)


class OwnerCases(unittest.TestCase):
    def dispatch_with_recorded_spike(self,name,feedback_age_ns,compute_ns=58_378_568):
        owner=self.owner(name);owner.start();owner.clock.advance(50_000_000)
        began=owner.clock.monotonic_ns();state=owner._snapshot();sample=owner.hold_sample()
        sample['valid_until_ns']=sample['sampled_ns']+100_000_000
        stamp=owner.clock.wall_ns()-feedback_age_ns
        state['timestamp_ns']=stamp;state['axis_timestamp_ns']=[stamp]*8
        encoded=owner.core.encode(sample,dict(timestamp_ns=sample['sampled_ns'],feedback=state))
        owner.last_control_dispatch_started_ns=began-40_000_000
        owner.clock.advance(compute_ns)
        owner.device.before_packet=lambda index:owner.clock.advance(400_000)
        return owner,lambda:owner._dispatch(encoded['packets'],state,sample=sample,encoded=encoded,cycle_began=began)

    def test_recorded_spike_old_snapshot_fails_after_six_but_refreshed_snapshot_sends_eight(self):
        old,dispatch=self.dispatch_with_recorded_spike('old_age',39_160_245)
        with self.assertRaisesRegex(PartialFakeSend,'Feedback expired') as failed:dispatch()
        self.assertEqual(failed.exception.completed,6)
        fresh,dispatch=self.dispatch_with_recorded_spike('idle_refreshed',18_000_000)
        result=dispatch()
        self.assertEqual(result['fake_frames_accepted'],8)
        self.assertIsNone(fresh.fault)

    def test_idle_refresh_does_not_allow_compute_to_exceed_original100ms(self):
        owner,dispatch=self.dispatch_with_recorded_spike('long_spike',18_000_000,101_000_000)
        before=owner.device.fake_frames
        with self.assertRaisesRegex(ValueError,'original100ms'):dispatch()
        self.assertEqual(owner.device.fake_frames,before)

    @classmethod
    def setUpClass(cls):
        cls.barrier=forbid_hardware_io();cls.attempts=cls.barrier.__enter__()
        from runtime_fixture import load_bundle
        cls.bundle=load_bundle(Path(__file__).with_name('baseline_manifest.json'))
    @classmethod
    def tearDownClass(cls):cls.barrier.__exit__(None,None,None)
    def setUp(self):self.tmp=tempfile.TemporaryDirectory();self.root=Path(self.tmp.name);self.owners=[]
    def tearDown(self):
        for owner in self.owners:
            if not owner.closed:owner.stop()
            # 故意制造停用不明的假设备用例，只在测试清理时释放隔离临时锁。
            owner.lease.release()
        self.tmp.cleanup()
    def owner(self,name='one',**kwargs):
        from runtime_fixture import make_owner
        owner=make_owner(self.root/name,self.bundle,**kwargs);self.owners.append(owner);return owner
    def tick(self,owner,ns=50_000_000):owner.clock.advance(ns);return owner.step()

    def test_nonfake_device_cannot_enter_this_runtime(self):
        with self.assertRaisesRegex(ValueError,'fake transport'):
            RuntimeOwner(device=object(),clock=None,lease_path='',recorder=None,core_factory=None,preflight_review=None)

    def test_wrong_mode_refused_without_rewriting_or_enabling(self):
        owner=self.owner();owner.device.modes[0]=2
        with self.assertRaisesRegex(ValueError,'MIT modes'):owner.start()
        self.assertEqual(owner.device.modes[0],2);self.assertEqual(owner.device.enable_calls,0)
        self.assertEqual(owner.device.disable_calls,0)

    def test_packet_interval_is_burst_start_spacing_not_previous_start_to_finish(self):
        owner=self.owner()
        with patch.object(owner.device,'send',wraps=owner.device.send) as sent:
            owner.start()
            packets=sent.call_args.args[1]
        packets=[dict(p,decoded_position_rad=-12.5+25*int.from_bytes(
            bytes.fromhex(p['payload_hex'])[:2],'big')/65535) for p in packets]
        owner.clock.advance(97_000_000);state=owner._snapshot()
        owner.last_control_dispatch_started_ns=0
        owner.device.before_packet=lambda _:owner.clock.advance(1_000_000)
        result=owner._dispatch(packets,state,cycle_began=50_000_000)
        self.assertEqual(result['fake_frames_accepted'],8)
        self.assertEqual(owner.last_control_dispatch_started_ns,97_000_000)
        self.assertEqual(owner.clock.monotonic_ns(),105_000_000)
        owner.device.before_packet=None;before=owner.device.fake_frames
        owner.clock.advance(93_000_000);state=owner._snapshot()
        with self.assertRaisesRegex(ValueError,'Actual packet interval'):
            owner._dispatch(packets,state,cycle_began=owner.clock.monotonic_ns())
        self.assertEqual(owner.device.fake_frames,before)

    def test_preexisting_enabled_state_is_not_taken_over(self):
        owner=self.owner()
        for i in range(8):owner.device.bus.enabled[i]=1
        with self.assertRaisesRegex(ValueError,'already enabled'):owner.start()
        self.assertEqual(owner.device.enable_calls,0);self.assertEqual(owner.device.disable_calls,0)
        self.assertEqual(list(owner.device.bus.enabled),[1]*8)

    def test_pose_change_refused_before_enable(self):
        owner=self.owner();owner.device.bus.q[3]+=.004
        with self.assertRaisesRegex(ValueError,'startup review'):owner.start()
        self.assertEqual(owner.device.enable_calls,0)

    def test_watchdog_ready_required_before_enable(self):
        owner=self.owner()
        with patch.object(owner.watchdog,'start',side_effect=RuntimeError('not ready')):
            with self.assertRaisesRegex(RuntimeError,'not ready'):owner.start()
        self.assertEqual(owner.device.enable_calls,0);self.assertEqual(owner.device.preload_frames,0)

    def test_ambiguous_enable_failure_still_disables_and_verifies(self):
        owner=self.owner();owner.device.fail_enable=True
        with self.assertRaisesRegex(RuntimeError,'enable failure'):owner.start()
        self.assertTrue(owner.disabled_confirmed);self.assertEqual(owner.device.disable_calls,3)
        self.assertEqual(owner.device.fake_frames,0)

    def test_duplicate_owner_opens_no_device_and_does_not_stop_first_owner(self):
        first=self.owner();first.start()
        second=self.owner('two',lease_path=first.lease.path)
        with self.assertRaisesRegex(RuntimeError,'Another left owner'):second.start()
        self.assertIsNone(second.device.epoch);self.assertEqual(second.device.read_calls,0)
        self.assertEqual(list(first.device.bus.enabled),[1]*8)

    def test_mailbox_subscribers_never_read_the_device_or_mutate_owner_state(self):
        owner=self.owner();owner.start();self.tick(owner);reads=owner.device.read_calls
        a=owner.mailbox.snapshot(session=owner.session,now_ns=owner.clock.wall_ns());a['qpos_rad'][0]=99.
        b=owner.mailbox.snapshot(session=owner.session,now_ns=owner.clock.wall_ns())
        self.assertNotEqual(b['qpos_rad'][0],99.);self.assertEqual(owner.device.read_calls,reads)
        with self.assertRaises(ValueError):owner.mailbox.snapshot(session='foreign',now_ns=owner.clock.wall_ns())

    def test_startup_preload_zero_gain_and_cold_handoff_preserves_state(self):
        from runtime_fixture import reach_ready
        owner=self.owner();owner.start();gripper=owner.core.gripper;joint2=owner.core.joint2
        reach_ready(owner)
        self.assertEqual(owner.device.preload_frames,8);self.assertTrue(owner.core.support_ready)
        self.assertIs(owner.core.gripper,gripper);self.assertIs(owner.core.joint2,joint2)
        self.assertEqual(gripper.path_starts,0);self.assertFalse(owner.core.handoff['reference_rebased_to_feedback'])
        owner.stop();self.assertTrue(owner.disabled_confirmed);self.assertIsNone(owner.record_error)
        path=self.root/'one/runtime_events.jsonl';self.assertTrue(verify_journal(path)['passed'])
        events=[json.loads(x) for x in path.read_text().splitlines()]
        prepared=[e for e in events if e['kind']=='dispatch_prepared']
        outcomes=[e for e in events if e['kind']=='dispatch_result']
        self.assertEqual(len(prepared),len(outcomes))
        self.assertTrue(all(e['data']['dispatch_monotonic_started_ns']>=e['data']['control_monotonic_started_ns'] for e in prepared))
        self.assertTrue(all('finished_monotonic_ns' in e['data'] for e in outcomes))
        latest=json.loads((self.root/'one/feedback_latest.json').read_text())
        self.assertEqual(latest['motor_status_codes'],[0]*8);self.assertEqual(latest['phase'],'STOPPED')

    def test_control_burst_or_gap_never_catches_up(self):
        for i,delay in enumerate([49_000_000,101_000_000]):
            owner=self.owner(str(i));owner.start()
            with self.assertRaisesRegex(ValueError,'burst/gap'):self.tick(owner,delay)
            self.assertEqual(owner.device.fake_frames,0);self.assertTrue(owner.disabled_confirmed)

    def test_wall_clock_jump_cannot_skip_startup_ramp(self):
        owner=self.owner();owner.start();owner.clock.wall+=10_000_000_000
        with self.assertRaisesRegex(ValueError,'clock mapping jumped'):self.tick(owner)
        self.assertEqual(owner.device.fake_frames,0);self.assertFalse(owner.core.support_ready)

    def test_stale_feedback_stops_and_does_not_claim_disable_confirmation(self):
        owner=self.owner();owner.start();owner.device.stale=True
        with self.assertRaisesRegex(ValueError,'expired'):self.tick(owner)
        self.assertEqual(owner.device.fake_frames,0);self.assertFalse(owner.disabled_confirmed)
        self.assertEqual(owner.phase,'STOP_UNCONFIRMED');self.assertIsNotNone(owner.lease.file)

    def test_encoder_delay_rechecked_before_any_packet(self):
        owner=self.owner();owner.start();original=owner.core.encode
        def delayed(*args):owner.clock.advance(101_000_000);return original(*args)
        owner.core.encode=delayed
        with self.assertRaisesRegex(ValueError,'100ms'):self.tick(owner)
        self.assertEqual(owner.device.fake_frames,0);self.assertTrue(owner.disabled_confirmed)

    def test_partial_vector_is_recorded_and_never_retried(self):
        owner=self.owner();owner.start();owner.device.fail_send_at=3
        with self.assertRaises(PartialFakeSend):self.tick(owner)
        self.assertEqual(owner.device.fake_frames,3);self.assertTrue(owner.disabled_confirmed)
        self.assertFalse(owner.return_completed)
        events=[json.loads(x) for x in (self.root/'one/runtime_events.jsonl').read_text().splitlines()]
        failed=[e['data'] for e in events if e['kind']=='dispatch_result' and not e['data']['passed']]
        self.assertEqual(failed[-1]['fake_frames_known_accepted'],3)
        with self.assertRaises(RuntimeError):self.tick(owner)
        self.assertEqual(owner.device.fake_frames,3)

    def test_mid_burst_delay_stops_remaining_packets(self):
        owner=self.owner();owner.start()
        owner.device.before_packet=lambda i:owner.clock.advance(101_000_000) if i==3 else None
        with self.assertRaises(PartialFakeSend):self.tick(owner)
        self.assertEqual(owner.device.fake_frames,3);self.assertTrue(owner.disabled_confirmed)

    def test_primary_disable_failure_uses_independent_eof_fallback(self):
        owner=self.owner();owner.start();owner.device.fail_disable=True;owner.stop()
        self.assertTrue(owner.disabled_confirmed);self.assertEqual(owner.device.bus.emergency_count.value,3)
        self.assertTrue(owner.device.bus.fenced.value)

    def test_both_disable_paths_fail_and_lease_is_retained(self):
        owner=self.owner();owner.start();owner.device.fail_disable=True;owner.device.bus.emergency_failure.value=1
        owner.stop();self.assertFalse(owner.disabled_confirmed);self.assertEqual(owner.phase,'STOP_UNCONFIRMED')
        self.assertIsNotNone(owner.lease.file)

    def test_dead_watchdog_stops_without_another_normal_command(self):
        owner=self.owner();owner.start();owner.watchdog.process.terminate();owner.watchdog.process.join(1.)
        with self.assertRaisesRegex(RuntimeError,'watchdog'):self.tick(owner)
        self.assertEqual(owner.device.fake_frames,0);self.assertTrue(owner.disabled_confirmed)

    def test_recorder_failure_stops_before_encoding_or_dispatch(self):
        owner=self.owner();owner.start();owner.recorder.error='injected disk fault'
        with self.assertRaisesRegex(RuntimeError,'Recorder'):self.tick(owner)
        self.assertEqual(owner.device.fake_frames,0);self.assertTrue(owner.disabled_confirmed)
        self.assertIsNotNone(owner.record_error)

    def test_unreviewed_return_is_not_an_automatic_fault_recovery(self):
        from runtime_fixture import reach_ready
        owner=self.owner();owner.start();reach_ready(owner);before=owner.device.fake_frames
        owner.request_return()
        with self.assertRaisesRegex(ValueError,'reviewed'):self.tick(owner)
        self.assertEqual(owner.device.fake_frames,before);self.assertFalse(owner.return_completed)

    def test_signal_sets_stop_request_without_device_io_in_handler(self):
        owner=self.owner();owner.start();before=owner.device.fake_frames
        with runtime_signal_handlers(owner):
            signal.raise_signal(signal.SIGTERM)
            self.assertFalse(owner.closed);self.assertEqual(owner.device.disable_calls,0)
            self.tick(owner)
        self.assertTrue(owner.disabled_confirmed);self.assertEqual(owner.device.fake_frames,before)

    def test_local_gripper_hold_keeps_model_identity_and_original_deadline(self):
        from runtime_fixture import reach_ready
        from runtime_references import NativeFixtureProvider
        owner=self.owner();owner.start();reach_ready(owner)
        provider=NativeFixtureProvider(self.bundle['modules'],self.bundle['model'],self.bundle['registration'],owner.session)
        for _ in range(4):owner.clock.advance(50_000_000);owner.step(provider);time.sleep(.001)
        gripper=owner.core.gripper;origin=dict(gripper.origin);deadline=gripper.deadline_ns;fresh=gripper.fresh_rows
        gripper.request_local_hold('test_controlled_stop');owner.clock.advance(50_000_000);owner.step()
        self.assertEqual(gripper.fresh_rows,fresh);self.assertEqual(gripper.origin,origin)
        self.assertEqual(gripper.deadline_ns,deadline);self.assertEqual(gripper.last['local_hold_reason'],'test_controlled_stop')

    def test_full_record_queue_stops_before_another_command(self):
        owner=self.owner();owner.start()
        limit=time.monotonic()+1.
        while owner.recorder.queue.unfinished_tasks and time.monotonic()<limit:time.sleep(.001)
        held=owner.recorder.reserve(64)
        try:
            with self.assertRaisesRegex(RuntimeError,'queue full'):self.tick(owner)
        finally:held.cancel()
        self.assertEqual(owner.device.fake_frames,0);self.assertTrue(owner.disabled_confirmed)

    def test_record_failure_mid_burst_reports_uncertain_ack_and_stops(self):
        owner=self.owner();owner.start()
        def fail(i):
            if i==3:owner.recorder.error='injected disk loss during dispatch'
        owner.device.before_packet=fail
        with self.assertRaises(PartialFakeSend):self.tick(owner)
        self.assertEqual(owner.device.fake_frames,3);self.assertTrue(owner.disabled_confirmed)
        self.assertEqual(owner.uncertain_dispatch_records,1);self.assertIsNotNone(owner.record_error)

    def test_blocked_main_loop_is_stopped_by_separate_watchdog_process(self):
        owner=self.owner();owner.start();original=owner.core.encode
        def blocked(*args):time.sleep(.58);return original(*args)
        owner.core.encode=blocked
        with self.assertRaisesRegex(RuntimeError,'watchdog'):self.tick(owner)
        self.assertEqual(owner.device.fake_frames,0);self.assertTrue(owner.disabled_confirmed)
        self.assertEqual(owner.device.bus.trip_reason.value,2)

    def test_cold_start_matches_reviewed_numeric_gravity_formula(self):
        owner=self.owner();owner.start();core=owner.core;home=np.array(core.plan['home_raw'])
        gravity=np.array([.3,.2,.1,.5,.01,.02,.01,0.])
        class StaticLoad:
            def gravity(self,q):return gravity.copy()
        core.dynamics=StaticLoad()
        with patch.object(core.joint2,'command',return_value=(home[1],0.)):
            wire,ff,_=core.command_candidates(home,gravity,3.,home,np.zeros(8,bool))
        selected=[0,2,3,4,5,6]
        np.testing.assert_allclose(ff[selected],.325*gravity[selected],rtol=0,atol=1e-14)
        np.testing.assert_allclose(wire[selected],home[selected]-.325*gravity[selected]/core.core.KP[selected],rtol=0,atol=1e-14)
        self.assertEqual(ff[1],0.);self.assertEqual(ff[7],0.)

    def test_policy_cannot_enter_before_cold_initialization(self):
        owner=self.owner();owner.start();owner.clock.advance(50_000_000)
        with self.assertRaisesRegex(ValueError,'cold ramp'):owner.step(provider=object())
        self.assertEqual(owner.device.fake_frames,0)

    def test_provider_is_retained_and_not_silently_reset_to_home(self):
        from runtime_fixture import reach_ready
        from runtime_references import NativeFixtureProvider
        owner=self.owner();owner.start();reach_ready(owner)
        provider=NativeFixtureProvider(self.bundle['modules'],self.bundle['model'],self.bundle['registration'],owner.session)
        owner.clock.advance(50_000_000);owner.step(provider)
        for _ in range(4):
            previous=owner.last_sample['q'].copy();self.tick(owner)
            self.assertIs(owner.provider,provider)
            self.assertLessEqual(float(np.max(np.abs(owner.last_sample['q']-previous))),np.deg2rad(.25)*.05+1e-10)
            time.sleep(.001)
        owner.clock.advance(50_000_000)
        with self.assertRaisesRegex(ValueError,'cannot be replaced'):owner.step(provider=object())


if __name__=='__main__':unittest.main()
