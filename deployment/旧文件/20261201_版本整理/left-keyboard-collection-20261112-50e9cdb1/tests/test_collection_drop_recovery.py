"""Exercise one delayed G step through the smoother and the fake-CAN owner."""
from contextlib import redirect_stdout
import io
import sys
import time
import types
import unittest
from unittest.mock import patch

import pyarrow as pa

from test_collection_owner import advance_to_active, collection_owner
from test_left_collection import Bus, event, module, target_limits


class DropRecoveryTests(unittest.TestCase):
    def test_episode14_delay_drops_one_unsent_step_and_resumes_the_same_g(self):
        with patch.dict(sys.modules, {"dora": types.ModuleType("dora")}):
            sm = module("drop_smoother", "collection/smoother.py")
        with collection_owner() as owner:
            advance_to_active(owner)
            arm = owner.arm
            start_ns, start_s = time.time_ns(), time.monotonic()
            elapsed = 20_000_000
            goal = arm.physical_target.copy()
            goal[7] -= .05
            events_from_owner = []
            accepted = []

            def emit(kind, value, meta):
                if kind in ("position", "dispatch_ack"):
                    port = "current_position" if kind == "position" else kind
                    fields = {k:v.tolist() for k,v in value.items() if k in ("qpos", "measured_qpos")}
                    events_from_owner.append(event(port, pa.array([fields]), **meta))
                if kind == "dispatch_ack" and meta["target_seq"]:
                    accepted.append(meta["accepted"])

            def drive():
                nonlocal elapsed
                # Seed the already-active graph; all subsequent feedback and
                # dispatch acknowledgements are emitted by the normal owner.
                yield event("session", pa.array([dict(phase="active", start_epoch=arm.epoch,
                                                       captured_qpos=arm.physical_target.tolist())]))
                owner.session.handle("request_position")
                yield events_from_owner.pop()
                yield event("target_position", sm.build_qpos_output(goal), start_epoch=arm.epoch,
                            command_seq=1, sample_time_ns=start_ns + elapsed)
                elapsed += 20_000_000
                yield event("tick", None)
                yield events_from_owner.pop()
                last_q = arm.physical_target.copy()
                heartbeat = arm.command_watchdog_at
                packets = len(owner.can.packets)

                # Episode 14 had a 74.280628 ms original observation-to-command
                # interval, then a 103.068666 ms command age at dispatch.
                elapsed = 20_000_000 + 74_280_628
                yield event("tick", None)
                yield events_from_owner.pop()
                self.assertEqual(len(owner.can.packets), packets)
                self.assertEqual(arm.command_watchdog_at, heartbeat)
                self.assertEqual(arm.physical_target[7], last_q[7])
                self.assertEqual(arm.phase, "active", arm.failure)

                # The rejected acknowledgement carried the newer CAN sample:
                # the smoother can replan before the next 10 Hz position poll.
                elapsed += 20_000_000
                yield event("tick", None)
                yield events_from_owner.pop()
                self.assertEqual(accepted, [True, False, True])
                self.assertEqual(len(owner.can.packets), packets + 1)
                self.assertGreater(arm.command_watchdog_at, heartbeat)
                self.assertAlmostEqual(arm._jaw_goal, goal[7])
                self.assertAlmostEqual(last_q[7] - arm.physical_target[7],
                                       sm.JAW_ACCEL * sm.DT**2, places=7)

            def send(port, value, meta=None):
                nonlocal elapsed
                if port != "move_position_right":
                    return
                physical = sm.extract_qpos(value)
                if meta["command_seq"] == 3:
                    self.assertEqual(meta["sample_time_ns"], start_ns + 189_280_628)
                if meta["command_seq"] != 2:
                    owner.session.handle("move_position", physical, meta)
                    return
                elapsed += 95_000_000  # Delivery to the driver, still before its deadline.
                command = arm.gravity.command

                def delayed_mapping(position):
                    nonlocal elapsed
                    elapsed += 8_068_666
                    return command(position)

                with patch.object(arm.gravity, "command", delayed_mapping):
                    owner.session.handle("move_position", physical, meta)

            bus = Bus(drive())
            bus.send_output = send
            log = io.StringIO()
            with patch.object(owner.session, "emit", emit), redirect_stdout(log), \
                    patch.object(time, "time_ns", lambda: start_ns + elapsed), \
                    patch.object(time, "monotonic", lambda: start_s + elapsed / 1e9):
                sm.run(bus, target_limits())
            self.assertIn("command_age_ns=103068666, observation_age_ns=177349294", log.getvalue())


if __name__ == "__main__":
    unittest.main()
