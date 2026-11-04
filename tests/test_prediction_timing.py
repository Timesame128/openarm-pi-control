"""Prediction queue attribution and proactive finite-source approach motion."""
import unittest
from types import SimpleNamespace
import numpy as np
from openarm_control.policy.prediction_timing import receipt_timing,RenewalMonitor,approach_renewal
import test_p1_reference as reference_cases
from openarm_control.motion.control_clock import sample_reference

MS=1_000_000


class TimingCases(unittest.TestCase):
    def timing(self,source=0,queued=100,received=380,admitted=390):
        observation=SimpleNamespace(observation_ns=source*MS,created_ns=(source+70)*MS)
        receipt=dict(worker_read_ns=(queued+5)*MS,before_send_ns=(queued+10)*MS,received_ns=received*MS)
        return receipt_timing(observation,queued*MS,receipt,admitted*MS)
    def test_all_queues_are_attributed_and_worst_case_includes_delayed_reply(self):
        m=RenewalMonitor();m.dispatched(1,100*MS);t=self.timing()
        self.assertEqual(t['input_queue_ns'],30*MS);self.assertEqual(t['worker_queue_ns'],5*MS)
        self.assertEqual(t['inference_and_transport_ns'],270*MS)
        self.assertEqual(t['response_queue_ns'],10*MS)
        m.received(1,t);m.dispatched(2,410*MS)
        m.received(2,self.timing(source=300,queued=410,received=1100,admitted=1120))
        self.assertEqual(m.snapshot['observed_dispatch_period_max_ns'],310*MS)
        self.assertEqual(m.snapshot['observed_dispatch_to_admitted_max_ns'],710*MS)
        self.assertEqual(m.snapshot['maximums_ns']['source_to_admitted_ns'],820*MS)
    def test_out_of_order_clocks_and_wrong_sequence_are_rejected(self):
        with self.assertRaises(ValueError):self.timing(received=90)
        m=RenewalMonitor();m.dispatched(1,100*MS)
        with self.assertRaises(ValueError):m.received(2,self.timing())
    def test_speed_anticipates_remaining_coverage_and_overdue_renewal(self):
        event=dict(kind='action_shadow',observation_ns=0,
            renewal_forecast=dict(expected_ready_ns=650*MS,pending_queued_ns=350*MS))
        event['renewal_forecast']['expected_ready_ns']=950*MS
        early=approach_renewal(event,650*MS,100*MS,np.zeros(7),np.ones(7))
        later=approach_renewal(event,750*MS,100*MS,np.zeros(7),np.ones(7))
        self.assertGreater(early['speed_scale'],later['speed_scale'])
        self.assertLess(early['speed_scale'],1.)
        late=approach_renewal(dict(event,renewal_forecast=dict(expected_ready_ns=700*MS,pending_queued_ns=100*MS)),
            750*MS,100*MS,np.zeros(7),np.ones(7))
        self.assertTrue(late['prediction_overdue']);self.assertLess(late['speed_scale'],1.)


class ApproachCases(unittest.TestCase):
    setUp=reference_cases.P1ReferenceCases.setUp
    planner=reference_cases.P1ReferenceCases.planner
    event=reference_cases.P1ReferenceCases.event
    feedback=reference_cases.P1ReferenceCases.feedback
    def test_renewal_slowdown_preserves_original_actions_and_continuous_handoff(self):
        p=self.planner();event=self.event(self.now,age=650*MS)
        event['renewal_forecast']=dict(expected_ready_ns=self.now+300*MS)
        first=p.publish(event,self.feedback(self.now),renewal_enabled=True)
        self.assertEqual(first['reference']['original_action'],event['original_action'])
        self.assertLess(first['reference']['task_speed_scale'],1.)
        previous=sample_reference(first,self.now+50*MS)
        renewed=self.event(self.now+50*MS,age=100*MS)
        renewed['sequence']=2;renewed['renewal_forecast']=dict(expected_ready_ns=self.now+150*MS)
        second=p.publish(renewed,self.feedback(self.now+50*MS),renewal_enabled=True)
        np.testing.assert_allclose(second['reference']['reference_start_raw'],previous['q'],atol=1e-15)
        np.testing.assert_allclose(second['reference']['reference_velocity_start_raw'],previous['velocity'],atol=1e-15)
        self.assertGreater(np.linalg.norm(previous['velocity']),0.)
    def test_late_prediction_plans_deceleration_before_source_gate_and_waits(self):
        p=self.planner();source=self.now-600*MS;segments=[]
        for i in range(7):
            now=self.now+i*50*MS;event=self.event(now,age=now-source)
            event['renewal_forecast']=dict(expected_ready_ns=self.now+400*MS)
            segment=p.publish(event,self.feedback(now),renewal_enabled=True);segments.append(segment)
            r=segment['reference']
            self.assertLessEqual(np.max(np.abs(r['reference_acceleration_raw'])-p.engine.acceleration),1e-10)
            self.assertLessEqual(np.max(np.abs(r['reference_velocity_raw'])-p.engine.speed),1e-10)
        before_gate=segments[4]['reference']
        self.assertEqual(before_gate['source_kind'],'action_shadow')
        self.assertAlmostEqual(np.linalg.norm(before_gate['reference_velocity_raw']),0.,places=12)
        self.assertEqual(segments[5]['reference']['source_kind'],'hold')
        self.assertEqual(segments[5]['reference']['renewal']['phase'],'WAIT_RENEWAL')
        self.assertEqual(segments[5]['reference']['observation_ns'],source)
    def test_normal_fresh_coverage_keeps_full_speed_scale(self):
        p=self.planner();event=self.event(self.now,age=100*MS)
        event['renewal_forecast']=dict(expected_ready_ns=self.now+100*MS)
        r=p.publish(event,self.feedback(self.now),renewal_enabled=True)['reference']
        self.assertEqual(r['task_speed_scale'],1.)


if __name__=='__main__':unittest.main()
