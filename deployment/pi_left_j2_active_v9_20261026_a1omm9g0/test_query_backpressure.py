import unittest
from unittest.mock import Mock,patch
from j2_feedback import J2Feedback,query_group


class QueryBackpressureTests(unittest.TestCase):
    def setup_feedback(self):
        clock=[1.];senders=[]
        def factory(indices):
            arm=Mock();arm.indices=indices;senders.append(arm);return arm
        fb=J2Feedback((Mock(),Mock()),lambda:int(clock[0]*1e9),lambda:clock[0],query_factory=factory)
        return fb,clock,senders

    def acknowledge(self,fb,indices,stamp):
        for i in indices:fb.samples[i]=(int(stamp*1e9),{})

    def test_no_second_four_axis_burst_without_fresh_prior_replies(self):
        fb,c,senders=self.setup_feedback()
        with patch('j2_feedback.require_healthy'):
            self.assertTrue(fb.request());c[0]+=0.02
            self.acknowledge(fb,(0,1,2),c[0])
            self.assertFalse(fb.request_if_due())
            self.acknowledge(fb,(3,),.99)
            self.assertFalse(fb.request_if_due())
            self.acknowledge(fb,(3,),c[0])
            self.assertTrue(fb.request_if_due())
        self.assertEqual(senders[0].refresh_all.call_count,1);self.assertEqual(senders[1].refresh_all.call_count,1)
        self.assertEqual(fb.metrics['state_query_frames'],8)

    def test_long_delayed_reply_does_not_accumulate_more_query_bursts(self):
        fb,c,senders=self.setup_feedback()
        with patch('j2_feedback.require_healthy'):
            fb.request()
            for delay in (.01,.02,.04,.06,.08):c[0]=1.+delay;self.assertFalse(fb.request_if_due())
        self.assertEqual(sum(s.refresh_all.call_count for s in senders),1)
        self.assertEqual(fb.metrics['state_query_frames'],4)
        self.assertGreaterEqual(fb.metrics['query_backpressure_deferrals'],5)

    def test_control_and_query_gap_preserved_with_partial_bursts(self):
        fb,c,senders=self.setup_feedback();fb.last_control_end=1.
        with patch('j2_feedback.require_healthy'):
            c[0]=1.004;self.assertFalse(fb.request_if_due(1.05))
            c[0]=1.006;self.assertTrue(fb.request_if_due(1.05))
            self.acknowledge(fb,(0,1,2,3),1.007)
            c[0]=1.046;self.assertFalse(fb.request_if_due(1.05))
        self.assertEqual(fb.metrics['state_query_frames'],4)

    def test_pending_handshake_cannot_be_reset_after_control(self):
        fb,c,s=self.setup_feedback();fb.last_control_end=1.
        with self.assertRaisesRegex(ValueError,'during control'):fb.begin_handshake()

    def test_sdk_groups_only_register_four_read_axes_and_never_enable(self):
        arm=Mock()
        with patch('j2_feedback.oa.OpenArm',return_value=arm):query_group((4,5,6,7))
        self.assertEqual(arm.init_arm_motors.call_args.args[1:],([5,6,7,8],[21,22,23,24],[]))
        arm.enable_all.assert_not_called();arm.set_control_mode_all.assert_not_called()
