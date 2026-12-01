"""Real scheduling methods and executor call ordering, no CAN opened."""
import collections,time,unittest
from unittest.mock import Mock,patch
import numpy as np
from native_feedback import NativeFeedback
from run_j2 import Probe
from j2_bridge import J2Bridge
from j2_progress import J2Progress
from j2_contract import PARAMETERS as P
from execution_core import VectorGuard


class FeedbackScheduleTests(unittest.TestCase):
    def schedule(self):
        clock=[0.];fb=NativeFeedback.__new__(NativeFeedback)
        fb.arm=Mock();fb.monotonic=lambda:clock[0];fb.last_request=0.;fb.last_control_end=None
        fb.use_control_replies=False;fb.burst_guard_s=.005
        fb.metrics=dict(state_requests=0,max_request_gap_ms=0.,control_bursts=0,
            minimum_control_to_query_gap_ms=None,minimum_query_to_control_gap_ms=None)
        return fb,clock

    def test_idle_queries_refresh_twice_without_adjacent_transmit_bursts(self):
        fb,c=self.schedule()
        with patch('native_feedback.require_healthy'):
            c[0]=.01;fb.before_control();fb.control_sent()
            c[0]=.014;self.assertFalse(fb.request_if_due(.06))
            c[0]=.021;self.assertTrue(fb.request_if_due(.06))
            c[0]=.042;self.assertTrue(fb.request_if_due(.06))
            c[0]=.058;self.assertFalse(fb.request_if_due(.06))
            c[0]=.06;fb.before_control();fb.control_sent()
        self.assertEqual(fb.arm.refresh_all.call_count,2)
        self.assertGreaterEqual(fb.metrics['minimum_control_to_query_gap_ms'],5.)
        self.assertGreaterEqual(fb.metrics['minimum_query_to_control_gap_ms'],5.)

    def test_late_query_near_next_control_is_refused(self):
        fb,c=self.schedule();c[0]=.099
        with patch('native_feedback.require_healthy'):
            self.assertFalse(fb.request_if_due(.1))
        fb.arm.refresh_all.assert_not_called()

    def test_executor_sends_no_immediate_query_and_polls_only_idle(self):
        probe=Probe.__new__(Probe);q=np.zeros(8);q[7]=.028
        value=dict(timestamp_ns=time.time_ns(),qpos_rad=q.tolist(),qvel_rad_s=[0.]*8)
        probe.sensor=Mock(side_effect=lambda:dict(value,timestamp_ns=time.time_ns()))
        probe.began=time.monotonic()-.05;probe.previous_tick=None;probe.next_tick=time.monotonic()
        probe.stop=False;probe.auth={'expires_at_unix':time.time()+30};probe.pipe=123
        probe.g=Mock();probe.g.collision.return_value={'passed':True};probe.limits={}
        axes=np.zeros(8,bool);axes[1]=True
        probe.bridge=J2Bridge(q,q,np.zeros(8),np.zeros(8),0.,trim_axes=axes)
        probe.guard=VectorGuard(q,q-.003,q+.003);probe.guard.budget[1]=P['command_budget_nm']
        probe.last_limited=np.zeros(8,bool);probe.desired=q.copy();probe.progress=J2Progress(0.)
        probe.feedback=Mock();probe.tx=Mock();probe.audit=Mock();probe.writer=Mock();probe.history=collections.deque();probe.phase='fixture'
        probe.stats=dict(control_vectors=0,maximum_feedback_age_ms=0.,maximum_encoded_nominal_nm=0.,maximum_start_interval_ms=0.)
        calls=[];probe.feedback.before_control.side_effect=lambda:calls.append('gap')
        probe.tx.get_arm.return_value.mit_control_one.side_effect=lambda *a:calls.append('mit')
        probe.feedback.control_sent.side_effect=lambda:calls.append('record_control')
        probe.feedback.request_if_due.side_effect=lambda **kw:calls.append('idle_query')
        with patch('run_j2.os.write'),patch('run_j2.require_healthy'):probe.tick(q)
        self.assertEqual(calls[:3],['gap','mit','record_control'])
        self.assertIn('idle_query',calls[3:]);probe.feedback.request.assert_not_called()

    def test_original_expiry_threshold_is_still_hard_failure(self):
        fb=NativeFeedback.__new__(NativeFeedback);fb.arm=Mock();fb.monitor=Mock()
        fb.monitor.recvmsg.side_effect=BlockingIOError;fb.clock_ns=lambda:200_000_001
        fb.samples={i:(100_000_000,dict(q=0.,v=0.,tau=0.,mos=30,rotor=30,status=0)) for i in range(8)}
        fb.metrics=dict(max_sdk_receive_ms=0.,max_feedback_age_ms=0.)
        with self.assertRaisesRegex(ValueError,'expired'):fb.latest()
