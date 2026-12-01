"""Parquet, embedded image and v2.1 metadata round trips without training dependencies."""

import io
import json
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np
from PIL import Image
import pyarrow as pa
import pyarrow.parquet as pq

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "collection"))
from pi05_lerobot import Writer


def frames(length):
    state = np.zeros(8, np.float32)
    for i in range(length):
        state[:] = i
        rgb = np.zeros((224, 224, 3), np.uint8)
        rgb[:, :, 1] = i
        yield dict(image=Image.fromarray(rgb), wrist_image=rgb[:, ::-1, :], state=state,
                   actions=np.arange(7, dtype=np.float32) + i)


class WriterTests(unittest.TestCase):
    def test_reader_layout_embedded_images_indices_and_statistics(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory) / "export"
            writer = Writer(root)
            self.assertEqual(writer.add_episode(frames(103), "拿起瓶子"), 103)
            self.assertEqual(writer.add_episode(frames(1), "放下"), 1)
            self.assertEqual(writer.add_episode(frames(2), "拿起瓶子"), 2)
            info = writer.finish()
            self.assertEqual(info, json.loads((root / "meta/info.json").read_text(encoding="utf-8")))
            self.assertEqual((info["codebase_version"], info["fps"], info["total_frames"]), ("v2.1", 20, 106))
            self.assertEqual((info["total_chunks"], info["chunks_size"], info["splits"]), (1, 1000, {"train": "0:3"}))
            self.assertEqual(info["features"]["actions"]["shape"], [7])
            self.assertEqual(info["features"]["state"]["shape"], [8])

            def meta(name):
                path = root / "meta" / (name + ".jsonl")
                return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()]

            self.assertEqual(meta("tasks"), [{"task_index": 0, "task": "拿起瓶子"}, {"task_index": 1, "task": "放下"}])
            self.assertEqual([r["length"] for r in meta("episodes")], [103, 1, 2])
            data = root / "data/chunk-000"
            table = pq.read_table(data / "episode_000000.parquet")
            self.assertEqual(table.schema.field("state").type, pa.list_(pa.float32(), 8))
            self.assertEqual(table.schema.field("actions").type, pa.list_(pa.float32(), 7))
            self.assertEqual(table.schema.field("timestamp").type, pa.float32())
            hf = json.loads(table.schema.metadata[b"huggingface"])["info"]["features"]
            self.assertEqual(hf["image"], {"_type": "Image"})
            self.assertEqual(hf["wrist_image"], hf["image"])
            self.assertEqual(hf["actions"]["length"], 7)
            np.testing.assert_array_equal(table["state"].to_pylist(), np.repeat(np.arange(103)[:, None], 8, axis=1))
            np.testing.assert_allclose(table["timestamp"].to_numpy(), np.arange(103) / 20, atol=3e-7)
            for key in ["image", "wrist_image"]:
                embedded = table[key][83].as_py()
                with Image.open(io.BytesIO(embedded["bytes"])) as im:
                    self.assertEqual((im.format, im.mode, im.size), ("PNG", "RGB", (224, 224)))
                    self.assertEqual(im.getpixel((47, 32)), (0, 83, 0))
            last = pq.read_table(data / "episode_000002.parquet")
            self.assertEqual(last["index"].to_pylist(), [104, 105])
            self.assertEqual(last["episode_index"].to_pylist(), [2, 2])
            self.assertEqual(last["task_index"].to_pylist(), [0, 0])
            self.assertEqual(last["frame_index"].to_pylist(), [0, 1])
            self.assertEqual(last["timestamp"][0].as_py(), 0.)
            stats = meta("episodes_stats")[0]["stats"]
            selected = np.rint(np.linspace(0, 102, 100))
            np.testing.assert_allclose(stats["actions"]["mean"], 51 + np.arange(7))
            np.testing.assert_allclose(stats["image"]["std"], np.array([0, selected.std() / 255, 0])[:, None, None])
            self.assertEqual(stats["image"]["count"], [100])
            self.assertEqual(stats["index"]["count"], [103])
            self.assertEqual(writer.finish(), info)
            with self.assertRaises(ValueError):
                writer.add_episode(frames(1), "finished")

    def test_failed_episode_does_not_consume_indices_or_leave_partial_files(self):
        with tempfile.TemporaryDirectory() as directory:
            writer = Writer(directory)
            for changes in [dict(image=Image.new("L", (224, 224))), dict(wrist_image=np.zeros((223, 224, 3), np.uint8)),
                            dict(state=np.zeros(7, np.float32)), dict(actions=np.full(7, np.nan, np.float32))]:
                with self.subTest(fields=changes.keys()), self.assertRaises(ValueError):
                    writer.add_episode([next(frames(1)), next(frames(1)) | changes], "discard")
            with self.assertRaises(ValueError):
                writer.add_episode([], "discard")
            with self.assertRaises(ValueError):
                writer.finish()
            self.assertFalse(list(Path(directory).rglob("*.part")))
            self.assertFalse(list(Path(directory).rglob("*.parquet")))
            writer.add_episode(frames(1), "accepted")
            self.assertEqual(writer.finish()["total_tasks"], 1)
            with self.assertRaises(FileExistsError):
                Writer(directory)


if __name__ == "__main__":
    unittest.main()
