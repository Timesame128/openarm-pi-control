"""Native smoother -> desktop recorder -> desktop training layout, without devices."""
import contextlib
import csv
import importlib.util
import io
import os
from pathlib import Path
import sys
import tempfile
import types
import unittest
from unittest.mock import patch

import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq
from PIL import Image
import yaml

ROOT = Path(__file__).resolve().parents[1]
GRAPH = yaml.safe_load((ROOT / "dataflow-left-vr.yaml").read_text(encoding="utf-8"))
NODES = {n["id"]: n for n in GRAPH["nodes"]}
T0 = 1_800_000_000_123_456_789
sys.path[:0] = [str(ROOT/"collection"), *(str(src) for src in (ROOT/"nodes").glob("*/src"))]
from teleop_limits import target_limits


def module(name, path):
    spec = importlib.util.spec_from_file_location(name, ROOT / path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


recorder = module("left_recorder", "../src/openarm_tools/openarm_teach/recorder.py")
samples = module("left_samples", "../src/openarm_vla/openarm_lerobot/prepare_samples.py")


def event(key, value, **meta):
    return {"type": "INPUT", "id": key, "value": value, "metadata": meta}


def command(name, **meta):
    return event("command", pa.array([name]), **meta)


class Bus:
    def __init__(self, events):
        self.events = events
        self.outputs = []

    def __iter__(self):
        return iter(self.events)

    def send_output(self, key, value, metadata=None):
        self.outputs.append((key, value, metadata or {}))

    def dataflow_descriptor(self):
        # Dora's runtime descriptor includes env: null for nodes without overrides.
        return {"nodes": [{"env": None, **node} for node in GRAPH["nodes"]]}

    def node_config(self):
        return NODES["recorder"]


class AcknowledgingBus(Bus):
    """A healthy follower accepts each proposed position before the next tick."""

    def __init__(self, events, recorded=None):
        super().__init__(events)
        self.recorded = recorded

    def __iter__(self):
        for incoming in self.events:
            before = len(self.outputs)
            yield incoming
            for port, value, meta in self.outputs[before:]:
                if port == "move_position_right":
                    ack = dict(meta, accepted=True)
                    if self.recorded is not None:
                        self.recorded.append(event("arm_left_action", value, **ack))
                    yield event("dispatch_ack", value, **ack)


def record(root, events, **overrides):
    bus = Bus(events)
    env = dict(NODES["recorder"]["env"], DIRECTORY=str(root), NAME="vr-demo",
               METADATA_FILE=str(ROOT / "collection/vr_metadata.yaml"))
    env.update(overrides)
    if not (root / env["NAME"] / "metadata.yaml").exists():
        env.setdefault("OPENARM_VR_PROMPT", "Pick up the object.")
    with patch.dict(sys.modules, {"dora": types.SimpleNamespace(Node=lambda: bus)}), patch.dict(os.environ, env):
        recorder.main()
    return root / env["NAME"]


def native_events():
    events = [command("start", episode_number=0, task_index=0)]
    q = np.array([0, -.1, 0, .5, 0, 0, 0, .2])
    clock = [T0]
    def jpeg_frame(size, color):
        jpeg = io.BytesIO()
        Image.new("RGB", size, color).save(jpeg, format="JPEG")
        return pa.array(np.frombuffer(jpeg.getvalue(), dtype=np.uint8))

    wrist_frame = jpeg_frame((960, 600), (23, 130, 51))
    main_frame = jpeg_frame((640, 480), (180, 30, 20))

    def drive():
        main_index = 0
        yield event("session", pa.array([dict(start_epoch="test", phase="active", captured_qpos=q.tolist(),
                                               captured_sample_time_ns=T0)]))
        for tick in range(71):
            now = T0 + tick * 20_000_000
            clock[0] = now + 2_000_000
            if tick % 5 == 0:
                measured = smoother.build_qpos_output(q)
                events.append(event("arm_left_observation", measured, observation_timestamp=now))
                yield event("current_position", measured, start_epoch="test", sample_time_ns=now)
            if tick == 1:
                target = q.copy()
                target[0] += .025
                target[7] += .025
                yield event("target_position", smoother.build_qpos_output(target), start_epoch="test",
                            sample_time_ns=now, command_seq=1)
            yield event("tick", pa.array([True]))
            if tick % 5 == 0:
                events.append(event("camera_wrist_left", wrist_frame, capture_time_ns=now + 6_000_000, encoding="jpeg"))
            main_stamp = T0 + 6_000_000 + main_index * 1_000_000_000 // 15
            if main_stamp <= now + 6_000_000:
                events.append(event("camera_main", main_frame, capture_time_ns=main_stamp, encoding="jpeg"))
                main_index += 1

    bus = AcknowledgingBus(drive(), recorded=events)
    with patch.dict(sys.modules, {"dora": types.SimpleNamespace(Node=lambda: bus)}):
        smoother = module("full_smoother", "collection/smoother.py")
        with patch.object(smoother.time, "time_ns", lambda: clock[0]), contextlib.redirect_stdout(io.StringIO()):
            smoother.run(bus, target_limits())
    return [*events, command("success")]


class LeftCollectionTests(unittest.TestCase):
    def test_follower_waits_for_start_then_reports_missing_field_config_once(self):
        import test_native_left_driver  # Installs the fake CAN SDK.
        import openarm_driver
        follower = module("full_follower", "collection/follower.py")

        def events():
            yield event("tick", pa.array([True]))
            read_config.assert_not_called()
            construct.assert_not_called()
            self.assertEqual(bus.outputs[0][1][0].as_py()["phase"], "idle")
            yield command("start")
            status = bus.outputs[-1][1][0].as_py()
            self.assertEqual(status["phase"], "aborted")
            for reason in ("本次硬件运行授权", "已启用的左臂现场配置", "左臂标定核验", "左臂承载配置"):
                self.assertIn(reason, status["detail"])
            self.assertIn("停用交接核验记录", status["detail"])
            yield event("tick", pa.array([True]))
            yield command("start")

        bus = Bus(events())
        # Exercise the uncommissioned case even when the installed template has been calibrated.
        config = yaml.safe_load((ROOT / "configs/left-safe-native.yaml").read_text(encoding="utf-8"))
        config["left_safe"].update(hardware_enabled=False, calibration_verified=False)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "uncommissioned.yaml"
            path.write_text(yaml.safe_dump(config), encoding="utf-8")
            env = {"OPENARM_LEFT_HARDWARE_AUTHORIZED": "0",
                   "OPENARM_LEFT_CONFIG": str(path)}
            with patch.dict(os.environ, env), patch.dict(sys.modules, {"dora": types.SimpleNamespace(Node=lambda: bus)}), \
                    patch.object(openarm_driver, "Config", wraps=openarm_driver.Config) as read_config, \
                    patch.object(follower, "TeleopDriver") as construct:
                follower.main()
                read_config.assert_called_once()
                construct.assert_not_called()

    def test_desktop_startup_parameters_and_unreviewed_site_handoff(self):
        import test_native_left_driver
        follower = module("full_follower", "collection/follower.py")
        cfg = yaml.safe_load((ROOT / "configs/left-safe-native.yaml").read_text(encoding="utf-8"))
        right = ROOT / "lib/openarm_driver/src/openarm_driver/configs/openarm_cell_higher_pd_zero_offset.yaml"
        desktop = yaml.safe_load(right.read_text(encoding="utf-8"))
        plan = cfg["vr_support_plan"]
        for phase in ("seed", "hold"):
            self.assertEqual(plan[phase + "_torques"], [0] * 8)
            for name in ("kps", "kds"):
                self.assertEqual(plan[phase + "_" + name], desktop["control_gains"][name])
        self.assertEqual(plan["torque_limits"], [20., 20., 9., 9., 3., 3., 3., 2.])
        cfg["left_safe"].update(hardware_enabled=True, calibration_verified=True)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "field.yaml"
            path.write_text(yaml.safe_dump(cfg), encoding="utf-8")
            with patch.dict(os.environ, OPENARM_LEFT_CONFIG=str(path), OPENARM_LEFT_HARDWARE_AUTHORIZED="1"), \
                    patch.object(follower, "TeleopDriver") as construct:
                with self.assertRaisesRegex(follower.SafetyFault, "承载配置核验记录.*停用交接核验记录"):
                    follower.open_field_driver()
                construct.assert_not_called()

    def test_round_trip_native_actions_images_time_and_desktop_chunks(self):
        with tempfile.TemporaryDirectory() as tmp:
            dataset = record(Path(tmp), native_events())
            ep = dataset / "episodes/0"
            meta = yaml.safe_load((dataset/"metadata.yaml").read_text())
            self.assertEqual(meta["episodes"], [{"id": "0", "success": True, "task_index": 0}])
            self.assertEqual(meta["version"], "0.4.0")
            self.assertEqual(meta["frequencies"], {"action": {"arms": {"left": 50.}},
                                                   "obs": {"arms": {"left": 10.}}, "cameras": {"wrist_left": 10., "main": 15.}})
            schema = pa.schema([("timestamp", pa.timestamp("ns")), ("qpos", pa.list_(pa.float32()))])
            for role, first, count in (("obs", T0, 15), ("action", T0 + 22_000_000, 70)):
                table = pq.read_table(ep/role/"arms/left/state.parquet")
                self.assertEqual(table.schema, schema)
                self.assertEqual(table.num_rows, count)
                self.assertEqual(table["timestamp"].cast(pa.int64())[0].as_py(), first)
                q = np.array(table["qpos"].to_pylist())
                self.assertEqual(q.shape, (count, 8))
                self.assertEqual(bool(q[-1, 0] > q[0, 0] + .005), role == "action")
                self.assertEqual(bool(q[-1, 7] > q[0, 7] + .005), role == "action")
            self.assertEqual(len(list((ep/"cameras/wrist_left").glob("*.jpeg"))), 15)
            self.assertEqual(len(list((ep/"cameras/main").glob("*.jpeg"))), 22)
            with Image.open(ep / f"cameras/main/{T0+6_000_000}.jpeg") as image:
                self.assertEqual((image.size, image.mode), ((640, 480), "RGB"))
                self.assertGreater(image.getpixel((0, 0))[0], 170)
            with Image.open(ep / f"cameras/wrist_left/{T0+6_000_000}.jpeg") as image:
                self.assertEqual(image.size, (960, 600))
                image.load()
            out = dataset/"analysis"
            self.assertEqual(samples.prepare_samples(dataset, 0, out), (13, 3))
            with (out/"episode0_sync_10hz.csv").open() as f:
                rows = list(csv.DictReader(f))
            with np.load(out/"episode0_chunks_h10.npz", allow_pickle=False) as data:
                self.assertEqual(data["future_action_chunks"].shape, (3, 10, 8))
                self.assertEqual(data["observation_qpos"].dtype, np.float32)
                self.assertEqual(data["sample_timestamps_ns"][0], int(rows[0]["rgb_timestamp_ns"]))
                self.assertEqual(data["future_timestamps_ns"][0, 0], int(rows[1]["rgb_timestamp_ns"]))
                expected = [[float(row[f"action_j{j}"]) for j in range(1,9)] for row in rows[1:11]]
                np.testing.assert_array_equal(data["future_action_chunks"][0], expected)
                for image in data["image_paths"]:
                    self.assertTrue((dataset/str(image)).is_file())
            with self.assertRaisesRegex(ValueError, "already exists"):
                record(Path(tmp), [command("start", episode_number=0, task_index=0)])

    def test_full_native_fake_motor_motion_and_return_retains_jaw(self):
        import test_native_left_driver as native
        from test_collection_owner import collection_owner, run_return_frames
        import time
        with collection_owner() as owner:
            arm, can, session = owner.arm, owner.can, owner.session
            session.handle("command", "start")
            self.assertEqual(arm.phase, "ready", arm.failure)
            start = arm.start_qpos.copy()
            session.handle("tick")
            self.assertEqual(arm.phase, "ready", arm.failure)
            session.handle("tick")
            self.assertEqual(arm.phase, "active", arm.failure)
            epoch = {"start_epoch": arm.epoch}
            for seq in range(1, 111):
                target = arm.physical_target.copy()
                target[0] += .0006
                target[7] -= .0003
                arm.last_command_time_s -= .02
                session.handle("move_position", target, dict(epoch, command_seq=seq, **native.fresh_metadata()))
                self.assertEqual(arm.phase, "active", arm.failure)
            self.assertGreater(can.q[0] - start[0], .05)
            selected_jaw = arm.physical_target[7]
            self.assertGreater(can.q[7] - selected_jaw, .02)  # Stopped against the object.
            self.assertNotEqual(arm.physical_target[0], arm.motor_target[0])

            now = time.monotonic()
            session.handle("finish_return", True, epoch)
            self.assertGreater(arm.return_deadline - now, 4.25)
            run_return_frames(owner)
            self.assertEqual(arm.phase, "finished", arm.failure)
            session.handle("tick")  # Holding at the returned pose until Ctrl+Enter.
            self.assertAlmostEqual(arm.physical_target[7], selected_jaw)
            self.assertAlmostEqual(can.q[7], can.contact_position)
            np.testing.assert_allclose(can.q[:7], start[:7])
            self.assertEqual({phase for phase, _, _ in can.packets},
                             {"preflight", "ramping", "ready", "active", "returning", "finished"})
            decoded = []
            for phase, params, payload in can.packets:
                self.assertEqual((payload[3] & 15, payload[4], payload[5], payload[6] >> 4), (0, 0, 0, 0))
                torque = (((payload[6] & 15) << 8) | payload[7]) * 20 / 4095 - 10
                self.assertLessEqual(abs(torque), .15)
                decoded.append(torque)
                if phase in ("preflight", "ramping"):
                    self.assertTrue(all(p.tau == 0 for p in params[:7]))
                if phase == "active":
                    self.assertGreater(params[1].tau, .04)
                if phase == "finished":
                    self.assertTrue(all(p.tau == 0 for p in params[:7]))
            self.assertLess(min(decoded), -.14)
            self.assertEqual(can.events.count(("enable",)), 1)
            self.assertTrue(owner.lease.held)
            session.handle("command", "disable_supported", dict(epoch, externally_supported=False))
            session.handle("command", "disable_supported", dict(start_epoch="wrong", externally_supported=True))
            self.assertFalse(can.did_disable)
            session.handle("command", "disable_supported", dict(epoch, externally_supported=True))
            self.assertEqual(owner.phases, ["idle", "ready", "active", "returning", "finished", "disabled"])
            self.assertEqual(can.events[-3:], [("disable",), ("query_state",), ("readback", (0,) * 8, True)])
            self.assertTrue(owner.audit.closed)
            self.assertFalse(owner.lease.held)
            self.assertTrue(session.cleanup())

    def test_incomplete_cancel_and_relaunch_do_not_register_or_replace_data(self):
        with tempfile.TemporaryDirectory() as tmp:
            events = native_events()
            dataset = record(Path(tmp), events)
            for number, ending in ((1, "success"), (2, "cancel")):
                observation = next(e for e in events if e["id"] == "arm_left_observation")
                record(Path(tmp), [command("start", episode_number=number, task_index=0), observation, command(ending)])
                self.assertTrue((dataset/f"episodes/{number}/obs/arms/left/state.parquet").is_file())
            record(Path(tmp), [command("start", episode_number=3, task_index=0), *events[1:-1], command("fail")])
            for number, end in ((4, command("quit")), (5, {"type": "STOP"})):
                record(Path(tmp), [command("start", episode_number=number, task_index=0), *events[1:-1], end])
                self.assertTrue((dataset/f"episodes/{number}/action/arms/left/state.parquet").is_file())
            for number, missing in ((6, "camera_main"), (7, "camera_wrist_left")):
                rest = [e for e in events[1:] if e["id"] != missing]
                record(Path(tmp), [command("start", episode_number=number, task_index=0), *rest])
                self.assertFalse((dataset / f"episodes/{number}/cameras/{missing.removeprefix('camera_')}").exists())
            meta = yaml.safe_load((dataset/"metadata.yaml").read_text())
            self.assertEqual([(e["id"], e["success"]) for e in meta["episodes"]], [("0", True), ("3", False)])

    def test_missing_native_stamp_and_wrong_dimension_are_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            data = pa.array([{"qpos": [0.]*7}])
            with self.assertRaises(KeyError):
                record(Path(tmp), [command("start", episode_number=0, task_index=0),
                                   event("arm_left_action", data, timestamp=T0)])
            with self.assertRaisesRegex(ValueError, "eight finite"):
                record(Path(tmp), [command("start", episode_number=0, task_index=0),
                                   event("arm_left_observation", data, observation_timestamp=T0)],
                       NAME="wrong-shape")


if __name__ == "__main__":
    unittest.main()
