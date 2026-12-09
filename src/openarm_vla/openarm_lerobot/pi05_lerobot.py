"""Write the OpenPI LIBERO columns as self-contained LeRobot v2.1 episodes."""

import io
import json
from pathlib import Path

import numpy as np
from PIL import Image, ImageStat
import pyarrow as pa
import pyarrow.parquet as pq


IMAGE_KEYS = ("image", "wrist_image")
VECTOR_LENGTHS = {"state": 8, "actions": 7}
INDEX_KEYS = ("frame_index", "episode_index", "index", "task_index")
CHUNK_SIZE = 1000
PARQUET_PATH = "data/chunk-{episode_chunk:03d}/episode_{episode_index:06d}.parquet"
ROW_GROUP_SIZE = 32


def _schemas():
    features = {}
    hf = {}
    fields = []
    for key in IMAGE_KEYS:
        features[key] = {"dtype": "image", "shape": [224, 224, 3], "names": ["height", "width", "channels"]}
        hf[key] = {"_type": "Image"}
        fields.append((key, pa.struct([("bytes", pa.binary()), ("path", pa.string())])))
    for key, length in VECTOR_LENGTHS.items():
        features[key] = {"dtype": "float32", "shape": [length], "names": None}
        hf[key] = {"_type": "Sequence", "length": length, "feature": {"_type": "Value", "dtype": "float32"}}
        fields.append((key, pa.list_(pa.float32(), length)))
    for key in ("timestamp", *INDEX_KEYS):
        dtype = "float32" if key == "timestamp" else "int64"
        features[key] = {"dtype": dtype, "shape": [1], "names": None}
        hf[key] = {"_type": "Value", "dtype": dtype}
        fields.append((key, pa.type_for_alias(dtype)))
    metadata = {b"huggingface": json.dumps({"info": {"features": hf}}).encode()}
    return features, pa.schema(fields, metadata=metadata)


FEATURES, SCHEMA = _schemas()


def _encode_image(value):
    if isinstance(value, Image.Image):
        image = value
    else:
        array = np.asarray(value)
        if array.dtype != np.uint8 or array.shape != (224, 224, 3):
            raise ValueError("Expected a 224×224 RGB uint8 image")
        image = Image.fromarray(array)
    if image.mode != "RGB" or image.size != (224, 224):
        raise ValueError("Expected a 224×224 RGB image")
    with io.BytesIO() as stream:
        image.save(stream, "PNG", compress_level=1)
        encoded = {"bytes": stream.getvalue(), "path": None}
    stat = ImageStat.Stat(image)
    lo, hi = zip(*stat.extrema)
    return encoded, (lo, hi, stat.sum, stat.sum2)


def _image_stats(moments):
    # Use the pinned reader's sample grid without retaining full image arrays.
    n = len(moments)
    sampled = min(n, max(100, min(10000, int(n ** .75))))
    indices = np.rint(np.linspace(0, n - 1, sampled)).astype(int)
    minimum, maximum, sums, squared = np.asarray(moments)[indices].transpose(1, 0, 2)
    pixels = sampled * 224 * 224
    mean = sums.sum(axis=0) / pixels
    variance = squared.sum(axis=0) / pixels - mean ** 2
    values = {"min": minimum.min(axis=0), "max": maximum.max(axis=0),
              "mean": mean, "std": np.sqrt(variance.clip(min=0))}
    result = {key: (v / 255.).reshape(3, 1, 1).tolist() for key, v in values.items()}
    return dict(result, count=[sampled])


def _numeric_stats(rows):
    array = np.asarray(rows).reshape(len(rows), -1)
    return {"count": [len(rows)], "min": array.min(axis=0).tolist(), "max": array.max(axis=0).tolist(),
            "mean": array.mean(axis=0, dtype=np.float64).tolist(),
            "std": array.std(axis=0, dtype=np.float64).tolist()}


class Writer:
    """Build inside a new or empty staging directory. The caller publishes it after finish."""

    def __init__(self, root, fps=20):
        if type(fps) is not int or fps <= 0:
            raise ValueError("fps must be a positive integer")
        self.root = Path(root)
        self.root.mkdir(parents=True, exist_ok=True)
        if any(self.root.iterdir()):
            raise FileExistsError(f"Expected an empty staging directory: {self.root}")
        (self.root / "data").mkdir()
        (self.root / "meta").mkdir()
        self.fps = fps
        self.tasks = {}
        self.episodes = []
        self.stats = []
        self.total_frames = 0
        self.finished = False

    def add_episode(self, frames, task):
        if self.finished:
            raise ValueError("Dataset already finished")
        if not isinstance(task, str) or not task.strip():
            raise ValueError("An episode needs a non-empty task")
        episode = len(self.episodes)
        task_id = self.tasks.get(task, len(self.tasks))
        path = self.root / PARQUET_PATH.format(episode_chunk=episode // CHUNK_SIZE, episode_index=episode)
        path.parent.mkdir(exist_ok=True)
        temp = path.with_suffix(".part")
        numbers = {key: [] for key in SCHEMA.names if key not in IMAGE_KEYS}
        moments = {key: [] for key in IMAGE_KEYS}
        batch = []
        count = 0
        try:
            with pq.ParquetWriter(temp, SCHEMA, compression="snappy", use_dictionary=False) as sink:
                for frame in frames:
                    row = dict(timestamp=np.float32(count / self.fps), frame_index=count,
                               episode_index=episode, index=self.total_frames + count, task_index=task_id)
                    for key, length in VECTOR_LENGTHS.items():
                        vector = np.asarray(frame[key])
                        if vector.dtype != np.float32 or vector.shape != (length,) or not np.isfinite(vector).all():
                            raise ValueError(f"{key} must be a finite float32 vector of length {length}")
                        row[key] = vector.copy()
                    for key in numbers:
                        numbers[key].append(row[key])
                    for key in IMAGE_KEYS:
                        row[key], image_moments = _encode_image(frame[key])
                        moments[key].append(image_moments)
                    batch.append(row)
                    count += 1
                    if len(batch) == ROW_GROUP_SIZE:
                        sink.write_table(pa.Table.from_pylist(batch, schema=SCHEMA))
                        batch.clear()
                if batch:
                    sink.write_table(pa.Table.from_pylist(batch, schema=SCHEMA))
            if not count:
                raise ValueError("Cannot add an empty episode")
            stats = {k: _numeric_stats(v) for k, v in numbers.items()}
            stats.update({k: _image_stats(v) for k, v in moments.items()})
            temp.rename(path)
        finally:
            temp.unlink(missing_ok=True)
        self.episodes.append({"episode_index": episode, "tasks": [task], "length": count})
        self.stats.append({"episode_index": episode, "stats": stats})
        self.tasks[task] = task_id
        self.total_frames += count
        return count

    def finish(self):
        if not self.episodes:
            raise ValueError("Cannot finish a dataset without episodes")
        n = len(self.episodes)
        info = dict(codebase_version="v2.1", robot_type="openarm_left", total_episodes=n,
                    total_frames=self.total_frames, total_tasks=len(self.tasks), total_videos=0,
                    total_chunks=(n + CHUNK_SIZE - 1) // CHUNK_SIZE, chunks_size=CHUNK_SIZE,
                    fps=self.fps, splits={"train": f"0:{n}"}, data_path=PARQUET_PATH,
                    video_path=None, features=FEATURES)
        if not self.finished:
            meta = self.root / "meta"
            tasks = ({"task_index": idx, "task": task} for task, idx in self.tasks.items())
            for name, rows in [("tasks", tasks), ("episodes", self.episodes), ("episodes_stats", self.stats)]:
                with (meta / f"{name}.jsonl").open("w", encoding="utf-8") as stream:
                    for row in rows:
                        stream.write(json.dumps(row, ensure_ascii=False, allow_nan=False) + "\n")
            (meta / "info.json").write_text(json.dumps(info, indent=2) + "\n", encoding="utf-8")
            self.finished = True
        return info
