"""Portable feedback-admission regressions: virtual time, no SDK, sockets or CAN."""
import copy
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from openarm_control.hardware.native_can import NativeLeftDevice


class IncompleteFeedback(ValueError):
    pass


class Clock:
    def __init__(self):
        self.now = 10.0

    def monotonic(self):
        return self.now

    def wait(self, timeout):
        self.now += max(timeout, 1e-7)


def vector(stamps):
    return {"axis_timestamp_ns": list(stamps), "timestamp_ns": min(stamps)}


class MemoryFeedback:
    def __init__(self, clock, state=None, recovered=None, error=None):
        self.clock = clock
        self.state = copy.deepcopy(state)
        self.recovered = copy.deepcopy(recovered)
        self.error = error
        self.last_control_end = clock.now
        self.metrics = {"recovery_queries": 0, "recovered_vectors": 0}
        self.recovery_barrier_ns = 200

    def reply_window_s(self):
        return .010

    def latest(self):
        if self.error:
            raise ValueError(self.error)
        if self.state is None:
            raise IncompleteFeedback("No complete measured vector")
        return copy.deepcopy(self.state)

    def request_recovery(self):
        self.metrics["recovery_queries"] += 1
        if self.recovered is not None:
            self.state = copy.deepcopy(self.recovered)
        return self.recovery_barrier_ns

    def missing_axes(self, barrier):
        if self.state is None:
            return list(range(1, 9))
        return [i + 1 for i, stamp in enumerate(self.state["axis_timestamp_ns"])
                if stamp < barrier]

    def wait_update(self, timeout):
        self.clock.wait(timeout)


class FeedbackSnapshotCases(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.addCleanup(patch.stopall)
        patch("openarm_control.hardware.native_can.time.monotonic",
              self.clock.monotonic).start()
        patch("openarm_control.hardware.native_can.socket.socket",
              side_effect=AssertionError("Offline test must not open sockets")).start()

    def device(self, feedback):
        # Bypass device construction, not production admission logic. The method
        # under test receives in-memory collaborators and no native SDK objects.
        device = NativeLeftDevice.__new__(NativeLeftDevice)
        device.feedback = feedback
        device.control_replies = True
        device.last_control_reply_barrier_ns = 100
        device.read_calls = 0
        device._check = Mock()
        device._drain_audit = Mock()
        device.backend = SimpleNamespace(arm=object())
        device.modules = {
            "native_feedback": SimpleNamespace(IncompleteFeedback=IncompleteFeedback),
            "can_health": SimpleNamespace(require_healthy=Mock()),
        }
        return device

    def assert_timeout(self, device, missing):
        with self.assertRaises(ValueError) as caught:
            device.snapshot("offline-test")
        self.assertIn("missing_axes=" + repr(missing), str(caught.exception))
        self.assertIn("recovery_query=True", str(caught.exception))
        self.assertEqual(device.feedback.metrics["recovery_queries"], 1)
        self.assertEqual(device.feedback.metrics["reply_timeouts"], 1)
        self.assertEqual(device.feedback.metrics["recovered_vectors"], 0)
        self.assertLessEqual(self.clock.now - 10.0, .020001)
        device._drain_audit.assert_not_called()
        return str(caught.exception)

    def test_all_eight_missing_stops_after_one_recovery(self):
        device = self.device(MemoryFeedback(self.clock))
        error = self.assert_timeout(device, list(range(1, 9)))
        self.assertIn("after10ms receive window", error)
        self.assertEqual(device.last_control_reply_barrier_ns, 200)

    def test_old_complete_cache_is_not_returned_or_retimestamped(self):
        original = vector([99] * 8)
        feedback = MemoryFeedback(self.clock, original)
        self.assert_timeout(self.device(feedback), list(range(1, 9)))
        self.assertEqual(feedback.state, original)

    def test_partial_recovery_cannot_mix_one_old_axis_into_new_vector(self):
        partial = vector([200] * 7 + [199])
        feedback = MemoryFeedback(self.clock, vector([99] * 8), recovered=partial)
        self.assert_timeout(self.device(feedback), [8])
        self.assertEqual(feedback.state, partial)

    def test_complete_recovery_preserves_actual_axis_timestamps(self):
        recovered = vector(range(200, 208))
        feedback = MemoryFeedback(self.clock, recovered=recovered)
        device = self.device(feedback)
        result = device.snapshot("offline-test")
        self.assertEqual(result["axis_timestamp_ns"], recovered["axis_timestamp_ns"])
        self.assertEqual(result["timestamp_ns"], recovered["timestamp_ns"])
        self.assertEqual(result["provenance"], "native_kernel_timestamp_can1")
        self.assertEqual(feedback.metrics["recovery_queries"], 1)
        self.assertEqual(feedback.metrics["recovered_vectors"], 1)
        self.assertNotIn("reply_timeouts", feedback.metrics)
        device._check.assert_called_once_with("offline-test", "query")
        device._drain_audit.assert_called_once()

    def test_fresh_normal_vector_does_not_query_recovery(self):
        feedback = MemoryFeedback(self.clock, vector([100] * 8))
        device = self.device(feedback)
        self.assertEqual(device.snapshot("offline-test")["axis_timestamp_ns"], [100] * 8)
        self.assertEqual(feedback.metrics["recovery_queries"], 0)
        self.assertEqual(self.clock.now, 10.0)

    def test_receiver_fault_is_not_relabelled_as_timeout_or_retried(self):
        feedback = MemoryFeedback(self.clock, error="CAN feedback receiver failed: parser error")
        device = self.device(feedback)
        with self.assertRaisesRegex(ValueError, "parser error"):
            device.snapshot("offline-test")
        self.assertEqual(feedback.metrics["recovery_queries"], 0)
        self.assertNotIn("reply_timeouts", feedback.metrics)
        device._drain_audit.assert_not_called()

    def test_expired_feedback_remains_a_failure_after_one_recovery(self):
        feedback = MemoryFeedback(self.clock, error="Local feedback expired: 101ms")
        error = self.assert_timeout(self.device(feedback), list(range(1, 9)))
        self.assertIn("Local feedback expired: 101ms", error)


if __name__ == "__main__":
    unittest.main()
