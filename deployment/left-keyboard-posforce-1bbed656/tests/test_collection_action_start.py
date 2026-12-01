import tempfile
import unittest
from pathlib import Path

import pyarrow as pa
import pyarrow.parquet as pq

from test_left_collection import T0, native_events, record


class CollectionActionStartTests(unittest.TestCase):
    def test_record_first_keyboard_target_and_all_later_smoothed_samples(self):
        events = native_events()
        actions = [event for event in events if event["id"] == "arm_left_action"]
        first_key = next(i for i, event in enumerate(actions) if event["metadata"]["target_seq"] > 0)
        self.assertGreater(first_key, 0)
        self.assertTrue(all(event["metadata"]["target_seq"] == 0 for event in actions[:first_key]))
        self.assertTrue(all(event["metadata"]["target_seq"] > 0 for event in actions[first_key:]))
        legacy_metadata = actions[-1]["metadata"].copy()
        del legacy_metadata["target_seq"]
        legacy_metadata.pop("accepted", None)
        legacy_metadata["command_time_ns"] += 20_000_000
        rejected = dict(actions[-1]["metadata"], accepted=False)
        rejected["command_time_ns"] += 10_000_000
        events.insert(-1, dict(actions[-1], metadata=rejected))
        events.insert(-1, dict(actions[-1], metadata=legacy_metadata))

        with tempfile.TemporaryDirectory() as tmp:
            episode = record(Path(tmp), events) / "episodes/0"
            table = pq.read_table(episode / "action/arms/left/state.parquet")
            expected = [event["metadata"]["command_time_ns"] for event in actions[first_key:]]
            self.assertEqual(table["timestamp"].cast(pa.int64()).to_pylist(), expected + [legacy_metadata["command_time_ns"]])
            self.assertEqual(table["qpos"].to_pylist()[0], actions[first_key]["value"][0].as_py()["qpos"])
            obs = pq.read_table(episode / "obs/arms/left/state.parquet")
            self.assertEqual(obs["timestamp"].cast(pa.int64())[0].as_py(), T0)
            self.assertEqual(len(list((episode / "cameras/wrist_left").glob("*.jpeg"))), 15)

    def test_recording_without_a_key_retains_observations_and_images_only(self):
        events = [event for event in native_events()
                  if event["id"] != "arm_left_action" or event["metadata"]["target_seq"] == 0]
        with tempfile.TemporaryDirectory() as tmp:
            episode = record(Path(tmp), events) / "episodes/0"
            self.assertFalse((episode / "action/arms/left/state.parquet").exists())
            self.assertEqual(pq.read_table(episode / "obs/arms/left/state.parquet").num_rows, 15)
            self.assertEqual(len(list((episode / "cameras/wrist_left").glob("*.jpeg"))), 15)
