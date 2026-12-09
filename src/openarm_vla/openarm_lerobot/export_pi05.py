"""Export desktop-format left keyboard episodes for the deployed pi0.5 LIBERO policy."""
import argparse
from functools import lru_cache
import io
import json
from pathlib import Path
import tempfile

import numpy as np
from PIL import Image
import yaml

from .prepare_samples import load_joints


FPS = 20  # deployed policy action row duration: 50 ms
STEP_NS = 1_000_000_000 // FPS
SENSOR_LIMIT_NS = 150_000_000  # existing dual-camera observation spread/age budget


def camera_timestamps(episode, view):
    folder = episode / "cameras" / view
    stamps = sorted(int(p.stem) for p in folder.glob("*.jpeg"))
    if not stamps:
        raise ValueError(f"{episode}: missing {view} RGB frames")
    if stamps[0] <= 0 or any(a == b for a, b in zip(stamps, stamps[1:])):
        raise ValueError(f"{folder}: invalid capture timestamps")
    return np.array(stamps, dtype=np.int64)


def policy_rgb(path):
    """Match the live camera_capture.letterbox_rgb before the policy worker."""
    import cv2

    encoded = path.read_bytes()
    with Image.open(io.BytesIO(encoded)) as im:
        if im.format != "JPEG" or im.mode != "RGB":
            raise ValueError(f"Expected an RGB JPEG: {path}")
    bgr = cv2.imdecode(np.frombuffer(encoded, np.uint8), cv2.IMREAD_COLOR)
    if bgr is None:
        raise ValueError(f"Unreadable JPEG: {path}")
    h, w = bgr.shape[:2]
    scale = min(224 / w, 224 / h)
    nw, nh = max(1, round(w * scale)), max(1, round(h * scale))
    left, top = (224 - nw) // 2, (224 - nh) // 2
    out = np.zeros((224, 224, 3), dtype=np.uint8)
    out[top:top + nh, left:left + nw] = cv2.cvtColor(
        cv2.resize(bgr, (nw, nh), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2RGB)
    return out


def aligned_runs(obs, refs, main, wrist, *, obs_max_age_ns=STEP_NS):
    """Causal observations, next-interval human references, contiguous runs."""
    start = max(t[0] for t in (obs, refs, main, wrist))
    end = min(refs[-1] - STEP_NS, obs[-1], main[-1] + SENSOR_LIMIT_NS,
              wrist[-1] + SENSOR_LIMIT_NS)
    grid = np.arange(start, end + 1, STEP_NS, dtype=np.int64)
    if not len(grid):
        return
    oi, ri, mi, wi = (np.searchsorted(t, grid, side="right") - 1
                      for t in (obs, refs, main, wrist))
    ni = np.searchsorted(refs, grid + STEP_NS, side="right") - 1
    valid = ((grid - obs[oi] <= obs_max_age_ns) & (grid - refs[ri] <= STEP_NS)
             & (grid - main[mi] <= SENSOR_LIMIT_NS) & (grid - wrist[wi] <= SENSOR_LIMIT_NS)
             & (refs[ni] > grid) & (grid + STEP_NS - refs[ni] <= STEP_NS // 2))
    indices = np.flatnonzero(valid)
    for run in np.split(indices, np.flatnonzero(np.diff(indices) != 1) + 1):
        if len(run):
            yield [(int(grid[i]), oi[i], ri[i], ni[i], mi[i], wi[i]) for i in run]


def export_dataset(dataset, output, kinematics, *, episode_ids=None, task=None):
    from .pi05_lerobot import Writer

    dataset, output = Path(dataset).resolve(), Path(output).resolve()
    if output.exists():
        raise FileExistsError(output)
    metadata = yaml.safe_load((dataset / "metadata.yaml").read_text(encoding="utf-8"))
    if metadata.get("version") != "0.4.0":
        raise ValueError("Expected an OpenArm 0.4.0 dataset")
    # A 10 Hz measurement can span two 20 Hz policy rows. Older 50 Hz
    # recordings and datasets without a declared rate keep the 50 ms budget.
    obs_hz = metadata.get("frequencies", {}).get("obs", {}).get("arms", {}).get("left")
    obs_max_age_ns = 100_000_000 if obs_hz == 10 else STEP_NS
    indexed = {int(item["id"]): item for item in metadata["episodes"]}
    selected = list(episode_ids) if episode_ids is not None else [
        value for value, item in indexed.items() if item["success"] is True]
    if not selected or len(set(selected)) != len(selected):
        raise ValueError("Select one or more distinct, indexed successful episodes")
    if any(e not in indexed or indexed[e]["success"] is not True for e in selected):
        raise ValueError("Only indexed successful demonstration episodes are exported")

    output.parent.mkdir(parents=True, exist_ok=True)
    # Publish only after every selected episode and its metadata have been written.
    with tempfile.TemporaryDirectory(prefix=".pi05-", dir=output.parent) as tmp:
        stage = Path(tmp) / "dataset"
        writer = Writer(stage, fps=FPS)
        report = []
        for e in selected:
            ep = dataset / "episodes" / str(e)
            prompt = task if task is not None else metadata["tasks"][indexed[e]["task_index"]]["prompt"]
            if not isinstance(prompt, str) or not prompt.strip():
                raise ValueError(f"Missing language instruction for episode {e}")
            obs_t, measured = load_joints(ep / "obs/arms/left/state.parquet")
            ref_t, targets = load_joints(ep / "action/arms/left/state.parquet")
            main, wrist = (camera_timestamps(ep, v) for v in ("main", "wrist_left"))
            load_image = lru_cache(maxsize=4)(policy_rgb)
            count = 0
            for run in aligned_runs(obs_t, ref_t, main, wrist, obs_max_age_ns=obs_max_age_ns):
                segment = len(report)
                source = stage / "meta" / "openarm_sources" / f"episode_{segment:06d}.jsonl"
                source.parent.mkdir(parents=True, exist_ok=True)
                def frames():
                    for stamp, oi, ri, ni, mi, wi in run:
                        state = kinematics.state(measured[oi])
                        action = kinematics.action(measured[oi], targets[ni],
                                                   previous_jaw_target=targets[ri, 7])
                        src = (stamp, obs_t[oi], ref_t[ri], ref_t[ni], main[mi], wrist[wi])
                        f.write(json.dumps([int(x) for x in src]) + "\n")
                        yield dict(image=load_image(ep / "cameras/main" / f"{main[mi]}.jpeg"),
                                   wrist_image=load_image(ep / "cameras/wrist_left" / f"{wrist[wi]}.jpeg"),
                                   state=state, actions=action)
                with source.open("x", encoding="utf-8") as f:
                    n = writer.add_episode(frames(), prompt.strip())
                report.append(dict(lerobot_episode=segment, source_episode=e, rows=n,
                                   full_h10_windows=max(0, n - 9)))
                count += n
            if not count:
                raise ValueError(f"{ep}: no aligned dual-camera observations and next-step targets")
        writer.finish()
        summary = dict(fps=FPS, episodes=report, source_timestamp_columns=[
            "policy_grid_ns", "measured_ns", "previous_target_ns", "next_target_ns",
            "main_capture_ns", "wrist_capture_ns"],
            supervision="next smoothed keyboard reference from measured EEF; jaw from target change",
            surface_height_m=kinematics.surface_height_m,
            native_joint_offsets_rad=kinematics.joint_offsets.tolist(),
            policy_urdf_sha256=kinematics.model.urdf_sha256)
        (stage / "meta/openarm_conversion.json").write_text(
            json.dumps(summary, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
        if output.exists():
            raise FileExistsError(output)
        stage.rename(output)
    return summary


def main():
    from .pi05_kinematics import Pi05Kinematics
    from openarm_motor_manager.utils.teleop_limits import config_path

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset", type=Path)
    parser.add_argument("output", type=Path, help="New local LeRobot dataset directory")
    parser.add_argument("--episode", type=int, action="append", help="Default: all indexed successes")
    parser.add_argument("--task", help="Language instruction override for the selected demonstrations")
    parser.add_argument("--runtime-root", type=Path,
                        default=Path(__file__).resolve().parents[3] / "config/export-runtime")
    parser.add_argument("--native-config", type=Path, default=config_path(),
                        help="Use the joint offsets from the configuration used when recording")
    parser.add_argument("--surface-height-m", type=float, default=.165,
                        help="Task surface height used by the deployed policy state (default: 0.165 m)")
    args = parser.parse_args()
    native = yaml.safe_load(args.native_config.read_text(encoding="utf-8"))
    encoder = Pi05Kinematics.from_runtime(args.runtime_root, surface_height_m=args.surface_height_m,
                                          joint_offsets=native["joint_offsets"]["left_arm"])
    summary = export_dataset(args.dataset, args.output, encoder, episode_ids=args.episode, task=args.task)
    print(json.dumps(summary["episodes"], ensure_ascii=False))


if __name__ == "__main__":
    main()
