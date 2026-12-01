"""Synthetic episode packing and replay; no camera, robot, model or network."""
import contextlib
import copy
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from openarm_control.cli import main
from openarm_control.recording.demonstrations import (
    pack_episode, replay_frames, render_replay, validate_episode)
from openarm_control.sensing.observations import publish_snapshot


def fixture(root, source="synthetic_fixture", count=3):
    observations = root / "observations"
    commands = []
    for sequence in range(count):
        now = 1_800_000_000_000_000_000 + sequence * 100_000_000
        image = np.full((16, 20, 3), sequence * 30, dtype=np.uint8)
        observation = publish_snapshot(
            observations, session="fixture", sequence=sequence, generation=1,
            prompt="pick and place", main_frame=(now-4_000_000, image),
            wrist_frame=(now-2_000_000, image+1), state_timestamp_ns=now-1_000_000,
            model_state=np.arange(8, dtype=float), raw_motor_rad=np.arange(8, dtype=float)+1,
            created_ns=now, source_mode="synthetic_protocol_fixture" if source=="synthetic_fixture" else "owner_frame_snapshot")
        commands.append(dict(command_id=f"command-{sequence}", **observation.identity(),
                             action_timestamp_ns=now+10_000_000, clock_domain="robot_host_unix_ns",
                             source=source, action_space="raw_joint_target_rad_8",
                             values=[sequence/100.]*8, phase=("approach", "contact", "place")[sequence % 3]))
    path = root / "teacher_actions.jsonl"
    path.write_text("".join(json.dumps(value)+"\n" for value in commands), encoding="utf-8")
    return observations, path, commands


class DemonstrationCases(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.observations, self.actions, self.commands = fixture(self.root)
        self.output = self.root / "episode"
        patcher = patch("socket.socket", side_effect=AssertionError("Offline data tooling must not open sockets"))
        patcher.start()
        self.addCleanup(patcher.stop)

    def write_actions(self):
        self.actions.write_text("".join(json.dumps(value)+"\n" for value in self.commands), encoding="utf-8")

    def pack(self, **kwargs):
        return pack_episode(self.observations, self.actions, self.output,
                            episode_id="synthetic-smoke", task="fixed-table pick and place", **kwargs)

    def test_round_trip_preserves_images_commands_measurements_and_timestamps(self):
        result = self.pack()
        self.assertEqual(result["steps"], 3)
        self.assertEqual(result["mean_sample_hz"], 10.)
        self.assertEqual(result["maximum_sensor_spread_ms"], 3.)
        self.assertEqual(result["maximum_observation_to_action_ms"], 14.)
        self.assertFalse(result["training_ready"])
        self.assertFalse(result["hardware_access"])
        for i, (row, arrays) in enumerate(replay_frames(self.output)):
            self.assertEqual(row["teacher_action"], self.commands[i])
            np.testing.assert_array_equal(arrays["main_rgb"], np.full((16,20,3), i*30, dtype=np.uint8))
            np.testing.assert_array_equal(arrays["raw_motor_rad"], np.arange(8)+1)
            self.assertNotEqual(row["teacher_action"]["values"], arrays["raw_motor_rad"].tolist())

    def test_real_owner_provenance_is_not_automatically_training_qualified(self):
        directory = self.root / "human"
        directory.mkdir()
        obs, actions, _ = fixture(directory, "human_teleoperation")
        result = pack_episode(obs, actions, directory/"episode", episode_id="human",
                              task="pick", outcome="success")
        self.assertEqual(result["source"], "human_teleoperation")
        self.assertEqual(result["outcome"], "success")
        self.assertFalse(result["training_ready"])

    def test_libero_values_are_preserved_without_scaling_or_joint_conversion(self):
        for command in self.commands:
            command.update(action_space="libero_delta_7", values=[.1,.2,.3,.4,.5,.6,-1.])
        self.write_actions()
        self.pack()
        row, arrays = next(replay_frames(self.output))
        self.assertEqual(row["teacher_action"]["values"], [.1,.2,.3,.4,.5,.6,-1.])
        self.assertEqual(arrays["raw_motor_rad"].shape, (8,))

    def test_policy_output_cannot_be_labelled_as_demonstration(self):
        self.commands[0]["source"] = "policy"
        self.write_actions()
        with self.assertRaisesRegex(ValueError, "teacher source"):
            self.pack()

    def test_synthetic_observations_cannot_be_promoted_to_human(self):
        for command in self.commands:
            command["source"] = "human_teleoperation"
        self.write_actions()
        with self.assertRaisesRegex(ValueError, "relabelled"):
            self.pack()

    def test_action_dimension_and_finite_values_are_checked(self):
        original = copy.deepcopy(self.commands)
        for values in ([0.]*7, [float("nan")]*8, [True]*8):
            self.commands = copy.deepcopy(original)
            self.commands[0]["values"] = values
            self.write_actions()
            with self.assertRaisesRegex(ValueError, "finite teacher action"):
                self.pack()

    def test_wrong_observation_identity_is_rejected(self):
        self.commands[0]["session"] = "other-session"
        self.write_actions()
        with self.assertRaisesRegex(ValueError, "another observation"):
            self.pack()

    def test_command_ids_cannot_repeat(self):
        self.commands[1]["command_id"] = self.commands[0]["command_id"]
        self.write_actions()
        with self.assertRaisesRegex(ValueError, "Duplicate"):
            self.pack()

    def test_source_times_and_observation_order_are_not_resampled(self):
        self.commands.reverse()
        self.write_actions()
        with self.assertRaisesRegex(ValueError, "increasing"):
            self.pack()

    def test_stale_observation_is_not_made_fresh_by_archival(self):
        self.commands[0]["action_timestamp_ns"] += 200_000_000
        self.write_actions()
        with self.assertRaisesRegex(ValueError, "stale sensors"):
            self.pack()

    def test_action_cannot_precede_published_observation(self):
        self.commands[0]["action_timestamp_ns"] = self.commands[0]["observation_ns"]
        self.write_actions()
        with self.assertRaisesRegex(ValueError, "predates publication"):
            self.pack()

    def test_clock_domain_mismatch_is_rejected(self):
        self.commands[0]["clock_domain"] = "windows_host_ns"
        self.write_actions()
        with self.assertRaisesRegex(ValueError, "share robot_host"):
            self.pack()

    def test_one_episode_cannot_mix_action_spaces(self):
        self.commands[1].update(action_space="libero_delta_7", values=[0.]*7)
        self.write_actions()
        with self.assertRaisesRegex(ValueError, "changes action_space"):
            self.pack()

    def test_existing_episode_is_preserved(self):
        self.pack()
        before = (self.output/"episode.json").read_bytes()
        with self.assertRaises(FileExistsError):
            self.pack()
        self.assertEqual((self.output/"episode.json").read_bytes(), before)

    def test_payload_corruption_is_detected_before_replay(self):
        self.pack()
        (self.output/"frames/000000.npz").write_bytes(b"corrupt")
        with self.assertRaisesRegex(ValueError, "payload changed"):
            list(replay_frames(self.output))

    def test_index_corruption_is_detected(self):
        self.pack()
        with (self.output/"steps.jsonl").open("a", encoding="utf-8") as f:
            f.write("\n")
        with self.assertRaisesRegex(ValueError, "index changed"):
            validate_episode(self.output)

    def test_unfinished_archive_is_not_validated(self):
        self.output.mkdir()
        (self.output/"steps.jsonl").write_text("", encoding="utf-8")
        with self.assertRaises(FileNotFoundError):
            validate_episode(self.output)

    def test_html_replay_is_bounded_and_escapes_metadata(self):
        self.commands[0]["phase"] = "</script><script>alert(1)</script>"
        self.write_actions()
        self.pack()
        output = self.root/"replay.html"
        result = render_replay(self.output, output, max_frames=2)
        self.assertTrue(result["truncated"])
        self.assertEqual(result["rendered_frames"], 2)
        content = output.read_text(encoding="utf-8")
        self.assertIn("data:image/png;base64,", content)
        self.assertIn('"action_timestamp_ns": "1800000000010000000"', content)
        self.assertNotIn("</script><script>alert(1)</script>", content)
        with self.assertRaises(FileExistsError):
            render_replay(self.output, output)

    def test_cli_pack_verify_and_replay_use_offline_path(self):
        commands = [
            ["pack-episode", "--observations", str(self.observations),
             "--actions", str(self.actions), "--output", str(self.output),
             "--episode-id", "cli-smoke", "--task", "pick and place"],
            ["verify-episode", "--episode", str(self.output)],
            ["replay-episode", "--episode", str(self.output),
             "--output", str(self.root/"cli.html"), "--max-frames", "1"],
        ]
        for args in commands:
            with patch.object(sys, "argv", ["openarm-control"]+args), contextlib.redirect_stdout(io.StringIO()) as stdout:
                code = main()
            self.assertEqual(code, 0, stdout.getvalue())
            self.assertTrue(json.loads(stdout.getvalue())["passed"])


if __name__ == "__main__":
    unittest.main()
