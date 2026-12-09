"""Build the desktop OpenArm synchronized CSV and ten-step action chunks."""
import argparse
import csv
from pathlib import Path

import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq
import yaml


def load_joints(path):
    table = pq.read_table(path, columns=["timestamp", "qpos"])
    if table["timestamp"].type != pa.timestamp("ns") or table["qpos"].type != pa.list_(pa.float32()):
        raise ValueError(f"Unexpected OpenArm state schema: {path}")
    times = np.array(table["timestamp"].cast(pa.int64()), dtype=np.int64)
    qpos = np.asarray(table["qpos"].to_pylist(), dtype=np.float32)
    if (not len(times) or qpos.shape != (len(times), 8) or not np.isfinite(qpos).all()
            or np.any(np.diff(times) <= 0)):
        raise ValueError(f"Invalid joint samples: {path}")
    return times, qpos


def prepare_samples(dataset, episode_id, output):
    meta = yaml.safe_load((dataset / "metadata.yaml").read_text(encoding="utf-8"))
    if meta["version"] != "0.4.0" or str(episode_id) not in {r["id"] for r in meta["episodes"]}:
        raise ValueError("Expected an indexed OpenArm 0.4.0 episode")
    episode = dataset / "episodes" / str(episode_id)
    obs_t, obs = load_joints(episode / "obs/arms/left/state.parquet")
    act_t, act = load_joints(episode / "action/arms/left/state.parquet")
    frames = sorted(int(p.stem) for p in (episode / "cameras/wrist_left").glob("*.jpeg"))
    if not frames:
        raise ValueError("No left wrist JPEGs")
    rgb = np.array(frames, dtype=np.int64)
    # Desktop episode3 rules: first image strictly after an observation, and
    # most recent action at/before that image. Keep one observation per image.
    lo, hi = max(rgb[0], obs_t[0], act_t[0]), min(rgb[-1], obs_t[-1], act_t[-1])
    oi = np.flatnonzero((obs_t >= lo) & (obs_t <= hi))
    ri = np.searchsorted(rgb, obs_t[oi], side="right")
    inside = ri < len(rgb)
    ri, oi = ri[inside], oi[inside]
    t = rgb[ri]
    ai = np.searchsorted(act_t, t, side="right") - 1
    valid = (t <= hi) & (t - obs_t[oi] <= 10_000_000) & (t - act_t[ai] <= 20_000_000)
    t, oi, ai = t[valid], oi[valid], ai[valid]
    if len(t):
        latest = np.r_[t[:-1] != t[1:], True]
        t, oi, ai = t[latest], oi[latest], ai[latest]
    if not len(t):
        raise ValueError("No samples meet the 10 ms observation and 20 ms action windows")

    prefix = f"episode{episode_id}"
    csv_path = output / f"{prefix}_sync_10hz.csv"
    npz_path = output / f"{prefix}_chunks_h10.npz"
    output.mkdir(parents=True, exist_ok=True)
    if csv_path.exists() or npz_path.exists():
        raise FileExistsError(f"Episode {episode_id} analysis already exists in {output}")
    image_paths = [f"cameras/wrist_left/{stamp}.jpeg" for stamp in t]
    with csv_path.open("x", encoding="utf-8", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["sample_id", "rgb_timestamp_ns", "obs_timestamp_ns",
                         "action_timestamp_ns", "rgb_path", "obs_age_ms", "action_age_ms",
                         *(f"obs_j{i}" for i in range(1, 9)), *(f"action_j{i}" for i in range(1, 9))])
        for k, (stamp, o, a) in enumerate(zip(t, oi, ai)):
            writer.writerow([k, stamp, obs_t[o], act_t[a], image_paths[k],
                             round((stamp - obs_t[o]) / 1e6, 4), round((stamp - act_t[a]) / 1e6, 4),
                             *obs[o].tolist(), *act[a].tolist()])

    good = (np.diff(t) >= 70_000_000) & (np.diff(t) <= 130_000_000)
    indices = np.array([i for i in range(len(t) - 10) if good[i:i+10].all()], dtype=int)
    if len(indices):
        future = indices[:, None] + np.arange(1, 11)
        with npz_path.open("xb") as f:
            np.savez_compressed(f, image_paths=np.array([f"episodes/{episode_id}/{image_paths[i]}" for i in indices]),
                                observation_qpos=obs[oi[indices]], future_action_chunks=act[ai[future]],
                                sample_timestamps_ns=t[indices], future_timestamps_ns=t[future])
    return len(t), len(indices)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset", type=Path)
    parser.add_argument("--episode", type=int, required=True)
    parser.add_argument("--output", type=Path, help="Default: DATASET/analysis")
    args = parser.parse_args()
    samples, chunks = prepare_samples(args.dataset, args.episode, args.output or args.dataset/"analysis")
    print(f"{samples} synchronized samples, {chunks} continuous ten-step chunks")
