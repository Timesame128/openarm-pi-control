"""Native smoother -> desktop recorder -> desktop training layout, without devices."""
import contextlib
import csv
import importlib.util
import io
import os
from pathlib import Path
import sys
import tempfile
import time
import tomllib
import types
import unittest
from unittest.mock import patch

import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq
from PIL import Image
import yaml

ROOT = Path(__file__).resolve().parents[1]
GRAPH = yaml.safe_load((ROOT / "dataflow-left-collection.yaml").read_text(encoding="utf-8"))
NODES = {n["id"]: n for n in GRAPH["nodes"]}
T0 = 1_800_000_000_123_456_789
sys.path[:0] = [str(ROOT/"collection"), *(str(src) for src in (ROOT/"nodes").glob("*/src"))]
from teleop_limits import target_limits


def module(name, path):
    spec = importlib.util.spec_from_file_location(name, ROOT / path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


recorder = module("left_recorder", "collection/recorder.py")
samples = module("left_samples", "collection/prepare_samples.py")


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
    env = dict(NODES["recorder"]["env"], DIRECTORY=str(root),
               METADATA_FILE=str(ROOT / "collection/metadata.yaml"))
    env.update(overrides)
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
    def test_can_down_keeps_manual_start_available_after_link_recovery(self):
        import test_native_pipeline as native
        node = native.Node([native.key("Return"), lambda: native.release("Return"),
                            native.key("KP_Enter")])
        with native.loaded("collection/keyboard.py", node) as keyboard:
            with patch.object(keyboard, "can1_start_message", side_effect=["can1 DOWN", "can1 DOWN", ""]):
                keyboard.main()
        self.assertEqual(node.sent("command"), [("command", ["start"], {})])

    def test_follower_waits_for_enter_then_reports_missing_field_config_once(self):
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
        plan = cfg["keyboard_support_plan"]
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

    def test_keyboard_displays_start_failure_and_latches_enter(self):
        import test_native_pipeline as native
        detail = "使能前检查未通过，缺少覆盖完整示教范围的左臂承载配置"
        failure = native.event("session", values=[{"phase": "aborted", "start_epoch": "", "detail": detail}])
        node = native.Node([native.key("Return"), failure, lambda: native.release("Return"), native.key("Return")])
        with native.loaded("collection/keyboard.py", node) as keyboard:
            with patch.object(native.Widget, "config", autospec=True) as update:
                keyboard.main()
        self.assertEqual([x[1] for x in node.sent("command")], [["start"]])
        self.assertTrue(any(detail in call.kwargs.get("text", "") for call in update.call_args_list))

    def test_keyboard_ready_then_active_then_supported_disable(self):
        import test_native_pipeline as native
        close = lambda: native.Tk.current.protocols["WM_DELETE_WINDOW"]()
        release_enter = lambda: native.release("Return")
        support_key = native.key("Return", 4)
        node = native.Node([
            support_key, release_enter, native.key("Return"), release_enter,
            native.session("ready"), native.key("a"), native.session(),
            native.event("captured_pose", "pose", native.POSE), native.event("initial_pose", "pose", native.POSE),
            native.event("current_position", "qpos", native.Q), native.key("w"),
            close, native.session("returning"), support_key, release_enter,
            native.session("finished", "other-session"), support_key, release_enter,
            native.session("finished"), close, support_key, release_enter, support_key,
            native.session("disabled"), close,
        ])
        with native.loaded("collection/keyboard.py", node) as keyboard:
            with patch.object(native.Widget, "config", autospec=True) as update:
                keyboard.main()
        self.assertEqual(len(node.sent("target_right")), 1)
        self.assertEqual(node.sent("finish_return"), [("finish_return", [True], {"start_epoch": native.EPOCH})])
        self.assertEqual(node.sent("command"), [
            ("command", ["start"], {}),
            ("command", ["disable_supported"], {"start_epoch": native.EPOCH, "externally_supported": True})])
        messages = [call.kwargs.get("text", "") for call in update.call_args_list]
        self.assertTrue(any("重力交接" in text for text in messages))
        self.assertTrue(any("八轴停用反馈已确认" in text for text in messages))

    def test_return_send_failure_allows_retry_and_only_controller_confirms(self):
        import test_native_pipeline as native
        click = lambda: native.Tk.current.button.invoke()
        focus_out = lambda: native.Tk.current.bindings["<FocusOut>"](None)
        node = native.Node([
            *native.keyboard_prefix(), native.key("Escape"), native.key("w"),
            focus_out, native.key("Escape"), click, native.session("returning"), click,
            native.session("finished"), native.key("Return", 4), native.session("disabled"),
        ])
        original_send = node.send_output
        attempts = []
        def send(port, value, metadata=None):
            if port == "finish_return":
                attempts.append(metadata["start_epoch"])
                if len(attempts) == 1:
                    raise RuntimeError("offline transport error")
            original_send(port, value, metadata)

        node.send_output = send
        with native.loaded("collection/keyboard.py", node) as keyboard:
            with patch.object(native.Widget, "config", autospec=True) as update:
                keyboard.main()
        self.assertEqual(attempts, [native.EPOCH] * 3)
        self.assertEqual(node.sent("target_right"), [])
        self.assertEqual([cmd[1] for cmd in node.sent("command")], [["start"], ["disable_supported"]])
        messages = [call.kwargs.get("text", "") for call in update.call_args_list]
        self.assertTrue(any("发送失败" in text for text in messages))
        self.assertTrue(any("等待控制器确认" in text for text in messages))
        self.assertTrue(any("控制器已确认" in text for text in messages))

    def test_modifier_with_stale_feedback_does_not_hide_return_and_escape_works(self):
        import test_native_pipeline as native
        prefix = native.keyboard_prefix()
        node = native.Node([
            *prefix, lambda: native.release("Return"), native.key("Control_L", 4), native.key("Return", 4),
            native.key("Escape"), native.session("returning"), native.session("finished"),
        ])
        now = time.time_ns()
        with native.loaded("collection/keyboard.py", node) as keyboard:
            # Expire the samples after Tk has actually accepted them.
            with patch.object(keyboard.time, "time_ns", return_value=now) as clock, \
                    patch.object(native.Widget, "config", autospec=True) as update:
                n = len(prefix)
                node.script[n:n] = [lambda: setattr(clock, "return_value", now + 250_000_000)]
                keyboard.main()
        self.assertEqual(len(node.sent("finish_return")), 1)
        messages = [c.kwargs.get("text", "") for c in update.call_args_list]
        self.assertNotIn("Stale left feedback.", messages)
        self.assertTrue(any("请先按 Esc" in text for text in messages))

    def test_keyboard_close_during_start_can_release_after_handover_without_active_targets(self):
        import test_native_pipeline as native
        close = lambda: native.Tk.current.protocols["WM_DELETE_WINDOW"]()
        node = native.Node([native.key("Return"), lambda: native.release("Return"), close,
                            native.session("ready"), native.key("w"), native.session("finished"),
                            native.key("Return", 4)])
        with native.loaded("collection/keyboard.py", node) as keyboard:
            keyboard.main()
        self.assertEqual(node.sent("target_right"), [])
        self.assertEqual(node.sent("finish_return"), [("finish_return", [True], {"start_epoch": native.EPOCH})])
        self.assertEqual(node.sent("command")[-1],
                         ("command", ["disable_supported"], {"start_epoch": native.EPOCH, "externally_supported": True}))

    def test_graph_keeps_native_routes_and_uses_single_left_follower(self):
        base = yaml.safe_load((ROOT/"dataflow-left-cartesian.yaml").read_text(encoding="utf-8"))
        for node in base["nodes"]:
            expected = node["inputs"].copy()
            # Collection consumes joint positions only. The debug graph also requests full state.
            if node["id"] == "follower-left":
                del expected["request_state"]
                expected["request_position"] = {"source": "dora/timer/millis/100", "queue_size": 1}
                expected["tick"] = {"source": expected["tick"], "queue_size": 1}
            elif node["id"] == "smoother":
                del expected["state"]
                expected["dispatch_ack"] = "follower-left/dispatch_ack"
                expected["tick"] = {"source": expected["tick"], "queue_size": 1}
            if node["id"] == "follower-left":
                expected.update(jaw_target="keyboard/jaw_target", jaw_tick={"source": "dora/timer/millis/20", "queue_size": 1})
            if node["id"] == "keyboard":
                expected["jaw_position"] = "follower-left/jaw_position"
            for port, source in expected.items():
                if source == "follower-left/position":
                    expected[port] = "follower-left/arm_position"
            if node["id"] == "smoother":
                expected["current_position"] = {"source": "follower-left/smoother_position", "queue_size": 1}
            self.assertEqual(expected, NODES[node["id"]]["inputs"])
        common = "--mode left --xml lib/openarm_mujoco/v2/openarm_bimanual.xml --origin-frame arm_origin"
        commands = {
            "follower-left": "python collection/follower.py",
            "fk": f"dora-openarm-fk {common}",
            "ik": f"python collection/ik.py {common} --tick-hz 10 --limit-velocity",
            "keyboard": "python collection/keyboard.py",
            "smoother": "python collection/arm_smoother.py",
            "camera-wrist-left": "python collection/wrist_camera.py",
            "camera-main": "python collection/wrist_camera.py --view main",
            "ui": "python collection/ui.py",
            "recorder": "python collection/recorder.py",
        }
        self.assertEqual(set(NODES), set(commands))
        for name, command in commands.items():
            with self.subTest(node=name):
                self.assertEqual(NODES[name]["path"], "/usr/bin/env")
                self.assertEqual(NODES[name]["args"], command)
                if command.startswith("python "):
                    self.assertTrue((ROOT / command.split()[1]).is_file())
        kin = ROOT / "nodes/dora-openarm-kinematics"
        scripts = tomllib.loads((kin / "pyproject.toml").read_text(encoding="utf-8"))["project"]["scripts"]
        self.assertEqual(scripts["dora-openarm-fk"], "dora_openarm_kinematics.fk:main")
        self.assertTrue((kin / "src/dora_openarm_kinematics/fk.py").is_file())
        self.assertTrue((ROOT / "lib/openarm_mujoco/v2/openarm_bimanual.xml").is_file())
        self.assertEqual(NODES["recorder"]["inputs"], {
            "command": "ui/command", "arm_left_action": "follower-left/action",
            "arm_left_observation": "follower-left/position", "camera_wrist_left": "camera-wrist-left/image",
            "camera_main": "camera-main/image"})
        self.assertEqual(NODES["ui"]["outputs"], ["command"])
        self.assertEqual(NODES["ui"]["inputs"]["camera_main"]["source"], "camera-main/image")
        self.assertEqual(NODES["ui"]["env"]["NAME"], NODES["recorder"]["env"]["NAME"])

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

    def test_full_desktop_keys_modes_accumulation_and_left_gripper(self):
        import test_native_pipeline as native
        pose, q = list(native.POSE), list(native.Q)
        pose[7] = q[7] = .3
        node = native.Node([])
        script = [native.session(captured_qpos=q), native.event("captured_pose", "pose", pose),
                  native.event("initial_pose", "pose", pose), native.event("current_position", "qpos", q)]
        for key in ["w", "w", "j", "l", "g", "h"]:
            script += [native.key(key), native.echo_ik(node), lambda k=key: native.release(k)]
        script += [native.key("2", 4), native.key("r"), native.echo_ik(node), native.key("0", 4),
                   native.key("q"), lambda: native.release("q"), native.key("q"), native.key("i"), native.key("k")]
        node.script = script
        with native.loaded("collection/keyboard.py", node) as kb:
            kb.main()
        poses = np.array([data[0]["pose"] for _,data,_ in node.sent("target_right")])
        np.testing.assert_allclose(poses[:2,0], np.array([.01,.02])+pose[0])
        np.testing.assert_allclose(poses[2:4,6], np.sin(np.deg2rad([2.5,-2.5])))
        np.testing.assert_allclose([v[0] for _, v, _ in node.sent("jaw_target")],
                                   [.25, .3, .3+np.deg2rad(.5), .3])
        self.assertAlmostEqual(poses[-1,2]-pose[2], .05)
        targets = np.array([data[0]["qpos"] for _,data,_ in node.sent("move_position_right")][-2:])
        np.testing.assert_allclose(targets[:,0]-q[0], np.deg2rad([.5,1]))
        np.testing.assert_allclose(targets[:,7]-q[7], [0,0], atol=1e-12)

    def test_each_direction_and_yaw_preserve_the_requested_jaw(self):
        import test_native_pipeline as native
        pose, q = list(native.POSE), list(native.Q)
        pose[7] = q[7] = .3
        node = native.Node([native.session(captured_qpos=q), native.event("captured_pose", "pose", pose),
                            native.event("initial_pose", "pose", pose), native.event("current_position", "qpos", q)])
        for key in ("g", "w", "s", "a", "d", "r", "f", "j", "l", "h"):
            node.script.extend([native.key(key), lambda k=key: native.release(k)])
        with native.loaded("collection/keyboard.py", node) as kb:
            kb.main()
        goals = np.array([v[0]["pose"] for _, v, _ in node.sent("target_right")])
        for axis in range(3):
            plus = np.eye(3)[axis] * .01
            np.testing.assert_allclose(goals[2*axis:2+2*axis, :3], [pose[:3]+plus, pose[:3]-plus])
        np.testing.assert_allclose([v[0] for _, v, _ in node.sent("jaw_target")], [.25, .3])
        np.testing.assert_allclose(goals[:, 7], .3)
        self.assertAlmostEqual(goals[-1, 7], .3)

    def test_fast_taps_accumulate_before_ik_and_only_latest_feedback_is_forwarded(self):
        import test_native_pipeline as native
        node = native.Node([])
        def key_event(kind, ms):
            return lambda: native.Tk.current.bindings[kind](
                types.SimpleNamespace(keysym="w", state=0, time=ms))
        press, release = "<KeyPress>", "<KeyRelease>"
        base = time.time_ns() - 20_000_000
        def reply(seq, offset):
            return native.event("ik_position_right", "qpos", native.Q,
                                {"start_epoch": native.EPOCH, "command_seq": seq,
                                 "sample_time_ns": base + offset})
        node.script = [*native.keyboard_prefix(), key_event(press, 1), key_event(release, 3),
                       key_event(press, 6), key_event(release, 9), key_event(press, 9),
                       key_event(press, 10), key_event(release, 13), key_event(press, 15),
                       reply(2, 1), reply(3, 2), reply(3, 2), reply(3, 1), reply(3, 3),
                       native.key("Escape"), reply(3, 4)]
        with native.loaded("collection/keyboard.py", node) as keyboard:
            keyboard.main()
        goals = node.sent("target_right")
        np.testing.assert_allclose([g[1][0]["pose"][0] for g in goals],
                                   native.POSE[0] + np.array([.01, .02, .03]))
        self.assertEqual([(m["command_seq"], m["sample_time_ns"]) for _, _, m in
                          node.sent("move_position_right")], [(3, base + 2), (3, base + 3)])

    def test_left_ik_leaves_model_jaw_at_capture(self):
        import time
        import test_native_pipeline as native
        kin_module = native.fake_kinematics()
        with patch.dict(sys.modules, {"dora": types.SimpleNamespace(), "openarm_control": kin_module}):
            ik = module("full_ik", "collection/ik.py")
        kin = kin_module.Kinematics(None)
        q = [.1,-.05,0,.8,0,0,0,.2]
        pose = [.31,.1,.2,1,0,0,0,.35]
        stamp = time.time_ns()
        bus = Bus([event("session", pa.array([dict(start_epoch="left", phase="active", captured_qpos=q)])),
                   event("position_left", pa.array([{"qpos":q}]), start_epoch="left",sample_time_ns=stamp),
                   event("target_left", pa.array([{"pose":pose}]), start_epoch="left",sample_time_ns=stamp,command_seq=1),
                   event("position_left", pa.array([{"qpos":q}]), start_epoch="left",sample_time_ns=stamp),
                   event("position_left", pa.array([{"qpos":q}]), start_epoch="left",sample_time_ns=stamp+1),
                   event("finish_return", pa.array([True]), start_epoch="left"),
                   event("position_left", pa.array([{"qpos":q}]), start_epoch="left",sample_time_ns=stamp+2)])
        # The solver returns the native right[8]+left[8] layout.
        kin.solve = lambda: np.r_[np.zeros(8), q[:7], kin.gripper]
        ik.run(bus, lambda capture, limits: kin, target_limits())
        self.assertEqual([(m["command_seq"], m["sample_time_ns"]) for p, _, m in bus.outputs
                          if p == "position_left"], [(1, stamp), (1, stamp+1)])
        self.assertEqual(bus.outputs[-1][0], "position_left")
        np.testing.assert_allclose(bus.outputs[-1][1][0].as_py()["qpos"], q)
        np.testing.assert_allclose(kin.q[:8], 0)
        np.testing.assert_allclose(kin.q[8:], q)

    def test_diagonal_approach_keeps_line_and_attitude_through_jaw_and_repeated_w(self):
        import test_native_pipeline as native
        pose = list(native.POSE)
        pose[7] = .3
        drifted = [.31, .12, .21, 0., 1., 0., 0., .3]
        node = native.Node([*native.keyboard_prefix(), native.event("initial_pose", "pose", pose),
                            native.key("w"), lambda: native.release("w"),
                            native.event("initial_pose", "pose", drifted), native.key("g"),
                            native.key("w"), native.key("h"), native.key("j")])
        with patch.dict(os.environ, OPENARM_APPROACH_DIRECTION="3,4,0"), native.loaded("collection/keyboard.py", node) as kb:
            kb.main()
        goals = node.sent("target_right")
        self.assertEqual(len(goals), 3)
        self.assertEqual(len(node.sent("jaw_target")), 2)
        for (_, value, meta), length in zip(goals[:2], [.01, .02]):
            np.testing.assert_allclose([meta[f"line_start_{a}"] for a in "xyz"], pose[:3])
            np.testing.assert_allclose(value[0]["pose"][:3], pose[:3] + length*np.array([.6,.8,0]))
            np.testing.assert_allclose(value[0]["pose"][3:7], pose[3:7])
        self.assertNotIn("line_start_x", goals[-1][2])

    def test_ik_interpolates_before_solving_and_recovers_from_lateral_error(self):
        import test_native_pipeline as native
        from cartesian_line import LOOKAHEAD_M
        kin_module = native.fake_kinematics()
        with patch.dict(sys.modules, {"dora": types.SimpleNamespace(), "openarm_control": kin_module}):
            ik = module("line_ik", "collection/ik.py")
        kin = kin_module.Kinematics(None)
        start = np.array([.3, .1, .2])
        direction = np.array([.6, .8, 0.])
        end = start + .01 * direction
        pose = [*end, 0., 0., 1., 0., .3]
        q = np.array([0.,0.,0.,.8,0.,0.,0.,.3])
        t = time.time_ns() - 10_000_000
        meta = dict(start_epoch="left", sample_time_ns=t, command_seq=1,
                    **{f"line_start_{k}": v for k, v in zip("xyz", start)})
        events = [event("session", pa.array([dict(start_epoch="left", phase="active", captured_qpos=q.tolist())])),
                  event("target_left", pa.array([{"pose":pose}]), **meta)]
        # Synthetic encoder FK first goes 3 mm off the line, then recovers
        # progressively. The final measurement passes the end of the segment.
        for i, (along, lateral) in enumerate([(0,0), (.003,.003), (.003,.0008), (.003,0), (.011,0)]):
            measured = q.copy()
            measured[:3] = start + along * direction + [0.,0.,lateral]
            events.append(event("position_left", pa.array([{"qpos":measured.tolist()}]),
                                start_epoch="left", sample_time_ns=t+i+1))
        kin.fk = lambda side, measured: np.r_[measured[:3], 1.,0.,0.,0.]
        waypoints = []
        def solve():
            waypoints.append(kin.target.copy())
            return np.r_[np.zeros(8), kin.q[8:15], kin.gripper]
        kin.solve = solve
        bus = Bus(events)
        ik.run(bus, lambda captured, limits: kin, target_limits())
        expected = np.array([LOOKAHEAD_M, .003, .0036, .004, .010])
        np.testing.assert_allclose(np.array(waypoints)[:, :3], start + expected[:,None] * direction, atol=5e-8)
        np.testing.assert_array_equal(np.array(waypoints)[:, 3:7], np.tile(pose[3:7], (5,1)))
        self.assertEqual(len([o for o in bus.outputs if o[0] == "position_left"]), 5)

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
                record(Path(tmp), [command("start", episode_number=1, task_index=0),
                                   event("arm_left_observation", data, observation_timestamp=T0)])


if __name__ == "__main__":
    unittest.main()
