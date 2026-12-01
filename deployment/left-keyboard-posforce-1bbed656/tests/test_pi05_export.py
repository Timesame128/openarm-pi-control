import io
import json
from pathlib import Path
import tempfile
import unittest
from types import SimpleNamespace

import numpy as np
from PIL import Image
import pyarrow.parquet as pq

from test_left_collection import ROOT, native_events, record
from export_pi05 import STEP_NS, aligned_runs, export_dataset


class TestEncoder:
    surface_height_m = .165
    joint_offsets = np.zeros(8)
    model = SimpleNamespace(urdf_sha256="test_fixture")

    def state(self, observed):
        return np.asarray(observed, np.float32)

    def action(self, observed, target, *, previous_jaw_target):
        jaw = np.sign(previous_jaw_target - target[7])
        return np.asarray([*(target[:6] - observed[:6]), jaw], np.float32)


class Pi05ExportTests(unittest.TestCase):
    def test_named_drag_task_survives_recording_resume_and_export(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            name = "海绵 放托盘"
            prompt = "把海绵放到托盘上。"
            options = dict(NAME=name, OPENARM_DRAG_DATASET_NAME=name,
                           METADATA_FILE=str(ROOT / "collection/drag_metadata.yaml"))
            dataset = record(root, native_events(), **options, OPENARM_DRAG_TASK_PROMPT=prompt)
            self.assertEqual(dataset, root / name)
            before = (dataset / "metadata.yaml").read_bytes()
            record(root, [], **options)
            with self.assertRaisesRegex(ValueError, "已登记任务"):
                record(root, [], **options, OPENARM_DRAG_TASK_PROMPT="把海绵递过来。")
            self.assertEqual((dataset / "metadata.yaml").read_bytes(), before)
            output = root / "训练 导出"
            export_dataset(dataset, output, TestEncoder())
            self.assertEqual(json.loads((output / "meta/tasks.jsonl").read_text(encoding="utf-8")),
                             {"task_index": 0, "task": prompt})

    def test_dual_camera_recording_to_lerobot(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            dataset = record(root, native_events())
            output = root / "lerobot"
            summary = export_dataset(dataset, output, TestEncoder(), task="Test fixture")
            self.assertEqual(len(summary["episodes"]), 1)
            n = summary["episodes"][0]["rows"]
            self.assertGreater(n, 10)
            audit = [json.loads(row) for row in
                     (output / "meta/openarm_sources/episode_000000.jsonl").read_text().splitlines()]
            self.assertEqual(len(audit), n)
            self.assertTrue(all(max(obs, prev, main, wrist) <= t < target <= t + STEP_NS
                                for t, obs, prev, target, main, wrist in audit))
            self.assertTrue(np.all(np.diff([s[0] for s in audit]) == STEP_NS))
            # Action and sensor clocks are offset. At 10 Hz the same actual
            # measurement serves two grid rows, with its original timestamp.
            ages = [t - obs for t, obs, *_ in audit]
            self.assertLess(STEP_NS, max(ages))
            self.assertLessEqual(max(ages), 100_000_000)
            parquet = next(output.glob("data/*/*.parquet"))
            table = pq.read_table(parquet)
            self.assertEqual(np.asarray(table["actions"].to_pylist()).shape, (n, 7))
            images = [np.array(Image.open(io.BytesIO(table[k][0].as_py()["bytes"]))) for k in
                      ("image", "wrist_image")]
            self.assertEqual(images[0].shape, (224, 224, 3))
            self.assertTrue(np.all(images[0][0] == 0))
            self.assertGreater(images[0][112,112,0], images[0][112,112,1])
            self.assertGreater(images[1][112,112,1], images[1][112,112,0])
            with self.assertRaises(FileExistsError):
                export_dataset(dataset, output, TestEncoder())

    def test_missing_main_and_sensor_gap(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            dataset = record(root, native_events())
            (dataset / "episodes/0/cameras/main").rename(root / "removed_main")
            with self.assertRaisesRegex(ValueError, "missing main RGB"):
                export_dataset(dataset, root / "result", TestEncoder())
            self.assertFalse((root / "result").exists())
        ns = (np.arange(41) * STEP_NS).astype(np.int64)
        cameras = np.r_[ns[0:11:2], ns[28:41:2]]
        runs = list(aligned_runs(ns, ns, cameras, cameras))
        self.assertEqual(len(runs), 2)
        self.assertGreater(runs[1][0][0] - runs[0][-1][0], STEP_NS)

    def test_missing_10hz_observation_splits_run_and_old_50hz_budget_stays_strict(self):
        ns = np.arange(41, dtype=np.int64) * STEP_NS
        obs = np.delete(ns[::2], 8)
        refs = np.arange(101, dtype=np.int64) * 20_000_000 + 10_000_000
        new = list(aligned_runs(obs, refs, ns, ns, obs_max_age_ns=100_000_000))
        self.assertEqual(len(new), 2)
        self.assertGreater(new[1][0][0] - new[0][-1][0], STEP_NS)
        self.assertTrue(all(0 <= stamp - obs[oi] <= 100_000_000
                            for run in new for stamp, oi, *_ in run))
        old = list(aligned_runs(obs, refs, ns, ns))
        self.assertTrue(all(0 <= stamp - obs[oi] <= STEP_NS
                            for run in old for stamp, oi, *_ in run))


if __name__ == "__main__":
    unittest.main()
