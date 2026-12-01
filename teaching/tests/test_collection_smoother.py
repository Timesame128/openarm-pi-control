"""First keyboard target and continuity with the left handover hold, without CAN."""
import sys
import types
import unittest
from unittest.mock import patch

import numpy as np
import pyarrow as pa

from test_left_collection import AcknowledgingBus, Bus, T0, event, module, target_limits


class FirstKeyboardTargetTests(unittest.TestCase):
    def test_dropped_jaw_step_replans_one_step_from_last_dispatch_using_new_feedback(self):
        with patch.dict(sys.modules, {"dora": types.ModuleType("dora")}):
            sm = module("left_smoother", "collection/smoother.py")
        held = np.array([0., -.1, 0., .5, 0., 0., 0., .2])
        goal = held.copy()
        goal[7] -= .05
        t = [T0]

        def events():
            yield event("session", pa.array([dict(start_epoch="test", phase="active",
                                                  captured_qpos=held.tolist())]))
            base = dict(start_epoch="test", sample_time_ns=T0)
            yield event("current_position", sm.build_qpos_output(held), **base)
            yield event("target_position", sm.build_qpos_output(goal), command_seq=1, **base)
            yield event("tick", None)
            _, accepted, meta = bus.outputs[-1]
            yield event("dispatch_ack", accepted, **meta, accepted=True)
            t[0] += 20_000_000
            yield event("tick", None)
            _, _, pending = bus.outputs[-1]
            count = len(bus.outputs)
            t[0] += 103_000_000
            yield event("dispatch_ack", accepted, **meta, accepted=True)  # Old acknowledgement.
            yield event("tick", None)
            yield event("dispatch_ack", accepted, **pending, accepted=False)
            yield event("tick", None)  # No new measurement after the rejected step's source.
            self.assertEqual(len(bus.outputs), count)
            yield event("current_position", accepted, start_epoch="test", sample_time_ns=t[0])
            yield event("tick", None)
            self.assertEqual(len(bus.outputs), count+1)
            _, retry, retry_meta = bus.outputs[-1]
            self.assertEqual(retry_meta["command_seq"], pending["command_seq"]+1)
            self.assertEqual(retry_meta["target_seq"], 1)
            self.assertAlmostEqual(retry_meta["jaw_goal"], goal[7])
            self.assertEqual(retry_meta["sample_time_ns"], t[0])
            self.assertAlmostEqual(sm.extract_qpos(accepted)[7] - sm.extract_qpos(retry)[7],
                                   sm.JAW_ACCEL * sm.DT**2, places=7)

        bus = Bus(events())
        with patch.object(sm.time, "time_ns", lambda: t[0]):
            sm.run(bus, target_limits())

    def test_handover_emits_one_hold_before_position_poll_and_timer(self):
        with patch.dict(sys.modules, {"dora": types.ModuleType("dora")}):
            sm = module("left_smoother", "collection/smoother.py")
        held = [0., -.1, 0., .5, 0., 0., 0., .2]
        for age, expected in [(9_000_000, 1), (201_000_000, 0), (-1, 0)]:
            state = dict(start_epoch="epoch", phase="active", captured_qpos=held,
                         captured_sample_time_ns=T0-age)
            bus = Bus([event("session", pa.array([state])), event("session", pa.array([state]))])
            with patch.object(sm.time, "time_ns", return_value=T0):
                sm.run(bus, target_limits())
            holds = [(v,m) for k,v,m in bus.outputs if k=="move_position_right"]
            self.assertEqual(len(holds), expected)
            if holds:
                value, meta = holds[0]
                np.testing.assert_allclose(sm.extract_qpos(value), held)
                self.assertEqual((meta["command_seq"],meta["target_seq"],meta["sample_time_ns"]),
                                 (1,0,T0-age))

    def test_blocked_jaw_reference_waits_for_encoder_then_reaches_original_goal(self):
        with patch.dict(sys.modules, {"dora": types.ModuleType("dora")}):
            sm = module("left_smoother", "collection/smoother.py")
        for direction in (-1, 1):
            held = np.array([0., -.1, 0., .5, 0., 0., 0., .2])
            goal = held.copy()
            goal[7] += direction * .05
            now = [T0]
            def events():
                yield event("session", pa.array([dict(start_epoch="test", phase="active",
                                                       captured_qpos=held.tolist())]))
                for i in range(320):
                    now[0] += 20_000_000
                    meta = dict(start_epoch="test", sample_time_ns=now[0])
                    if i % 5 == 0:
                        q = held if i < 100 else sm.extract_qpos(bus.outputs[-1][1])
                        yield event("current_position", sm.build_qpos_output(q), **meta)
                    if i == 0:
                        yield event("target_position", sm.build_qpos_output(goal), command_seq=1, **meta)
                    yield event("tick", None)
            bus = AcknowledgingBus(events())
            with patch.object(sm.time, "time_ns", lambda: now[0]):
                sm.run(bus, target_limits())
            jaw = np.array([sm.extract_qpos(v)[7] for k,v,_ in bus.outputs if k=="move_position_right"])
            self.assertLessEqual(max(abs(jaw[:100]-held[7])), sm.JAW_LEAD+1e-7)
            self.assertGreater(direction*(jaw[99]-held[7]), .015)
            self.assertTrue(np.all(direction*np.diff(jaw) >= -1e-7))
            self.assertAlmostEqual(jaw[-1], goal[7], places=6)

    def test_first_feedback_anchor_preserves_the_arm_rate_jaw_hold_and_workspace(self):
        for drift in (-.004, .012):
            with self.subTest(drift=drift), patch.dict(sys.modules, {"dora": types.ModuleType("dora")}):
                smoother = module("left_smoother", "collection/smoother.py")
                held = np.array([0., -.1, 0., .5, 0., 0., 0., .2])
                measured = held.copy()
                measured[[0, 7]] += [drift, -.03]
                requested = held.copy()
                requested[0] = 1.
                clock = [T0]

                def position(port, q, stamp, **meta):
                    return event(port, smoother.build_qpos_output(q), start_epoch="test",
                                 sample_time_ns=stamp, **meta)

                def events():
                    yield event("session", pa.array([dict(start_epoch="test", phase="active",
                                                          captured_qpos=held.tolist())]))
                    yield position("current_position", held, T0)
                    yield event("tick", None)
                    # A recent target cannot anchor itself using expired observed joints.
                    clock[0] += 210_000_000
                    yield position("target_position", requested, clock[0], command_seq=1)
                    yield position("current_position", measured, clock[0])
                    yield position("current_position", held, clock[0] - 10_000_000)
                    yield event("tick", None)
                    yield position("target_position", requested, clock[0], command_seq=2)
                    for i in range(460):
                        clock[0] += 20_000_000
                        if i % 5 == 0:
                            yield position("current_position", held, clock[0])
                        if i == 120:
                            yield position("target_position", requested, clock[0], command_seq=3)
                        yield event("tick", None)

                bus = AcknowledgingBus(events())
                with patch.object(smoother.time, "time_ns", lambda: clock[0]):
                    smoother.run(bus, target_limits())
                out = [(smoother.extract_qpos(value), meta) for port, value, meta in bus.outputs
                       if port == "move_position_right"]
                q = np.stack([joints for joints, _ in out])
                self.assertEqual([meta["target_seq"] for _, meta in out[:3]], [0, 0, 2])
                self.assertEqual(out[-1][1]["target_seq"], 3)
                self.assertEqual(q[1, 0], 0.)
                self.assertEqual(q[2, 0], np.float32(np.deg2rad(8.) * .02**2))
                self.assertTrue((np.diff(q[:, 0]) >= 0).all())
                self.assertLessEqual(np.abs(np.diff(q[:, 0])).max(), np.deg2rad(2.) * .02 + 4e-8)
                self.assertTrue((q[:, 7] == np.float32(held[7])).all())
                # First case reaches the shifted soft boundary; second meets the hard boundary.
                self.assertAlmostEqual(q[-1, 0], min(drift + np.deg2rad(15.), np.deg2rad(15.5)),
                                       places=7)


if __name__ == "__main__":
    unittest.main()
