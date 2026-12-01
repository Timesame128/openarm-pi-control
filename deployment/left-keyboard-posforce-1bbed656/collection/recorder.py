# Copyright 2026 Enactic, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Node to record data from OpenArm and cameras as OpenArm dataset."""

import argparse
from dataclasses import dataclass, field
import copy
import os
import pathlib
import pyarrow as pa
import pyarrow.parquet as pq
import numpy as np
from numpy.typing import ArrayLike
from filelock import FileLock
import yaml


@dataclass
class Episode:
    """Episode related data."""

    number: int = 0
    success: bool = False
    task_index: int = 0

    right_action_timestamps: ArrayLike = field(default_factory=list)
    right_actions: ArrayLike = field(default_factory=list)
    right_observation_timestamps: ArrayLike = field(default_factory=list)
    right_observations: ArrayLike = field(default_factory=list)
    left_action_timestamps: ArrayLike = field(default_factory=list)
    left_actions: ArrayLike = field(default_factory=list)
    left_observation_timestamps: ArrayLike = field(default_factory=list)
    left_observations: ArrayLike = field(default_factory=list)
    elevation_action_timestamps: ArrayLike = field(default_factory=list)
    elevation_actions: ArrayLike = field(default_factory=list)
    elevation_observation_timestamps: ArrayLike = field(default_factory=list)
    elevation_observations: ArrayLike = field(default_factory=list)


def extract_values(value: pa.Array, key: str) -> np.ndarray:
    """Read `key` from a length-1 StructArray, or a flat array as-is."""
    if pa.types.is_struct(value.type):
        value = value.field(key)[0].values
    return np.array(value, dtype=np.float32)


class EpisodeWriter:
    """Writer an episode."""

    def __init__(self, directory, episode):
        """Initialize variables."""
        self._directory = directory
        self._episode = episode
        self._base_directory = self._directory / "episodes" / str(self._episode.number)

    def write_camera_image(self, name, image, timestamp, format):
        """Write an image from a camera."""
        output_path = self._base_directory / "cameras" / name / f"{timestamp}.{format}"
        output_path.parent.mkdir(parents=True, exist_ok=True)
        with output_path.open("xb") as output:
            # Using pa.PythonFile here is for zero-copy. We can't
            # write pa.Buffer data to Python's IO directory. If we use
            # Python's IO, we need to copy data in pa.Buffer as
            # Python's bytes. We want to avoid it.
            with pa.PythonFile(output, mode="w") as pa_output:
                pa_output.write(image.buffers()[1].slice(image.offset, len(image)))

    def finish(self):
        """Write all pending data."""
        if self._episode.right_actions:
            self._write_kinematic_state(
                self._base_directory / "action" / "arms" / "right",
                self._episode.right_action_timestamps,
                self._episode.right_actions,
            )
        if self._episode.right_observations:
            self._write_kinematic_state(
                self._base_directory / "obs" / "arms" / "right",
                self._episode.right_observation_timestamps,
                self._episode.right_observations,
            )
        if self._episode.left_actions:
            self._write_kinematic_state(
                self._base_directory / "action" / "arms" / "left",
                self._episode.left_action_timestamps,
                self._episode.left_actions,
            )
        if self._episode.left_observations:
            self._write_kinematic_state(
                self._base_directory / "obs" / "arms" / "left",
                self._episode.left_observation_timestamps,
                self._episode.left_observations,
            )
        if self._episode.elevation_actions:
            self._write_positions(
                self._base_directory / "action" / "lifter" / "elevation.parquet",
                self._episode.elevation_action_timestamps,
                self._episode.elevation_actions,
            )
        if self._episode.elevation_observations:
            self._write_positions(
                self._base_directory / "obs" / "lifter" / "elevation.parquet",
                self._episode.elevation_observation_timestamps,
                self._episode.elevation_observations,
            )

    def _write_positions(self, output_path, timestamps, positions):
        output_path.parent.mkdir(parents=True, exist_ok=True)
        list_type = pa.list_(pa.float32())
        table = pa.table(
            {
                "timestamp": pa.array(timestamps, type=pa.timestamp("ns")),
                "value": pa.array(positions, type=list_type),
            }
        )
        pq.write_table(table, output_path)

    def _write_kinematic_state(self, base_path, timestamps, states):
        output_path = base_path / "state.parquet"
        output_path.parent.mkdir(parents=True, exist_ok=True)

        list_type = pa.list_(pa.float32())
        first = states[0]

        if isinstance(first, pa.StructArray):
            field_names = first.type.names
            available_field_names = [
                "qpos",
                "qvel",
                "qtorque",
                "pose",
            ]  # currently only support these fields
            state_fields = {"timestamp": pa.array(timestamps, type=pa.timestamp("ns"))}
            for field_name in field_names:
                if field_name not in available_field_names:
                    continue
                state_fields[field_name] = pa.array(
                    [extract_values(s, field_name) for s in states],
                    type=list_type,
                )
            table = pa.table(state_fields)
        else:
            # if the observation is not a struct, it should be qpos.
            table = pa.table(
                {
                    "timestamp": pa.array(timestamps, type=pa.timestamp("ns")),
                    "qpos": pa.array(states, type=list_type),
                }
            )
        pq.write_table(table, output_path)


class DatasetWriter:
    """Write a dataset."""

    _VERSION = "0.4.0"

    def __init__(self, directory, name, metadata):
        """Initialize variables."""
        self._directory = directory
        self._name = name
        self._metadata = metadata
        self._base_directory = self._directory / name
        self._episode_results = []
        if self._base_directory.exists():
            existing = self._read_existing_metadata()
            if existing is not None:
                mismatched = {
                    k: v
                    for k, v in self._metadata.items()
                    if k in existing and existing[k] != v
                }
                if mismatched:
                    raise ValueError(
                        f"Existing dataset metadata does not match: {self._base_directory / 'metadata.yaml'}\n"
                        + "\n".join(
                            f"  {k}: existing={existing.get(k)!r}, current={v!r}"
                            for k, v in mismatched.items()
                        )
                    )
        else:
            self._base_directory.mkdir(parents=True)

    def create_episode_writer(self, episode):
        """Create a writer for the given episode."""
        episode_id = str(episode.number)
        if episode_id in {result["id"] for result in self._episode_results}:
            raise ValueError(f"Episode {episode_id} already exists in dataset")
        episode_directory = self._base_directory / "episodes" / episode_id
        if episode_directory.exists():
            raise ValueError(f"Episode directory already exists: {episode_directory}")
        episode_directory.mkdir(parents=True, exist_ok=False)
        return EpisodeWriter(self._base_directory, episode)

    def finish_episode(self, episode):
        """Add a finished episode to the writer."""
        self._episode_results.append(
            dict(
                id=str(episode.number),
                success=episode.success,
                task_index=episode.task_index,
            )
        )
        self._write_metadata_file()

    def set_leader_ker_metadata(self, ker_metadata):
        """Record KER leader device metadata under equipment.leader.ker."""
        equipment = self._metadata.setdefault("equipment", {})
        leader = equipment.setdefault("leader", {})
        ker = leader.setdefault("ker", {})
        ker["id"] = "OpenArmKER"
        ker["firmware_version"] = ker_metadata.get("fw")
        ker["hardware_version"] = ker_metadata.get("hw")
        self._write_metadata_file()

    def _write_metadata_file(self):
        metadata = copy.deepcopy(self._metadata)
        metadata["version"] = self._VERSION
        metadata["episodes"] = self._episode_results
        output_path = self._base_directory / "metadata.yaml"
        pending = output_path.with_suffix(".yaml.tmp")
        with pending.open("w", encoding="utf-8") as f:
            yaml.safe_dump(metadata, f, default_flow_style=False, allow_unicode=True)
        pending.replace(output_path)

    def _read_existing_metadata(self):
        metadata_path = self._base_directory / "metadata.yaml"
        if not metadata_path.exists():
            return None
        with open(metadata_path, encoding="utf-8") as f:
            existing_metadata = yaml.safe_load(f) or {}
        self._episode_results = existing_metadata.get("episodes", [])
        return existing_metadata


class FrequencyDetector:
    """Detect frequency of an input."""

    def __init__(self, configs):
        """Initialize with node configurations."""
        self._configs = configs

    def detect(self, input):
        """Detect frequency of the given input."""
        if isinstance(input, dict):
            input = input["source"]
    
        node_id, name = input.split("/", 1)
    
        for config in self._configs:
            if config["id"] != node_id:
                continue
    
            inputs = config["inputs"]
    
            # ----------------------------------------------------
            # Prefer the timer that actually drives this output.
            #
            # follower-right/position -> request_position
            # follower-right/state    -> request_state
            # smoother/*              -> tick
            # ----------------------------------------------------
            if (
                name == "position"
                and inputs.get("request_position") is not None
            ):
                next_input = inputs.get("request_position")
    
            elif (
                name == "state"
                and inputs.get("request_state") is not None
            ):
                next_input = inputs.get("request_state")
    
            else:
                next_input = (
                    inputs.get("tick")
                    or inputs.get("request_position")
                    or inputs.get("request_state")
                )
    
            if next_input is None:
                continue
    
            if isinstance(next_input, dict):
                next_input = next_input["source"]
            if next_input.startswith("dora/timer/"):
                unit, value = next_input.split("/")[2:4]
    
                if unit == "secs":
                    rate = 1.0 / int(value)
                elif unit == "millis":
                    rate = 1_000.0 / int(value)
                else:
                    return None
                capture_fps = (config.get("env") or {}).get("CAPTURE_FPS")
                if name == "image" and capture_fps is not None:
                    return min(rate, float(capture_fps))
                return rate
    
            return self.detect(next_input)
    
        return None


def _collect_dynamic_metadata(metadata, args, node):
    metadata["operation_type"] = args.operation_type
    if args.operation_type == "teleop":
        if "equipment" not in metadata:
            metadata["equipment"] = {}
        if "embodiments" not in metadata["equipment"]:
            metadata["equipment"]["embodiments"] = {}
        # equipment.leader.ker is filled at runtime from the KER node's
        # metadata reply (see main()'s "ker_metadata" handling).
    elif args.operation_type == "rollout":
        if "model" not in metadata:
            metadata["model"] = {}
        if args.docker_image:
            metadata["model"]["docker_image"] = args.docker_image

    metadata["frequencies"] = {
        "action": {
            "arms": {},
        },
        "obs": {
            "arms": {},
        },
        "cameras": {},
    }
    frequency_detector = FrequencyDetector(node.dataflow_descriptor()["nodes"])
    for name, input in node.node_config()["inputs"].items():
        frequency = frequency_detector.detect(input)
        if not frequency:
            continue
        if name.startswith("arm_"):
            # arm_right_action -> right, action
            side, type = name.split("_")[1:3]
            if type == "observation":
                type = "obs"
            metadata["frequencies"][type]["arms"][side] = frequency
        elif name.startswith("camera_"):
            # camera_wrist_right -> wrist_right
            camera_name = name.removeprefix("camera_")
            metadata["frequencies"]["cameras"][camera_name] = frequency


def joint_sample(value, timestamp, positions, timestamps):
    # Both native ports emit a length-one struct containing eight motor radians.
    if not isinstance(value, pa.StructArray) or len(value) != 1:
        raise ValueError("Expected one native qpos struct")
    q = extract_values(value, "qpos")
    if q.shape != (8,) or not np.isfinite(q).all():
        raise ValueError("Expected eight finite left joint/gripper positions")
    if timestamps:
        if timestamp == timestamps[-1] and np.array_equal(q, positions[-1]):
            return
        if timestamp <= timestamps[-1]:
            raise ValueError("Conflicting or out-of-order joint timestamp")
    timestamps.append(timestamp)
    positions.append(q)


def run_collection(node, dataset):
    camera_inputs = [name for name in ("camera_main", "camera_wrist_left")
                     if name in node.node_config()["inputs"]]
    stamps = {
        "arm_left_action": "command_time_ns",
        "arm_left_observation": "observation_timestamp",
        **{name: "capture_time_ns" for name in camera_inputs},
    }
    episode = writer = None
    camera_frames = dict.fromkeys(camera_inputs, 0)
    last_image_ns = dict.fromkeys(camera_inputs, 0)

    def report(message, state):
        print(message, flush=True)
        node.send_output("result", pa.array([message]), {"recorder_state": state})

    def finish(command):
        nonlocal episode, writer
        if episode is None:
            return
        counts = {"action": len(episode.left_actions), "obs": len(episode.left_observations),
                  **{key.removeprefix("camera_"): value for key, value in camera_frames.items()}}
        writer.finish()
        if command in ("success", "fail") and all(counts.values()):
            episode.success = command == "success"
            dataset.finish_episode(episode)
            report(f"Episode {episode.number} saved: success={episode.success}, "
                   f"counts={counts}", "ready")
        else:
            # Leave partial/cancelled files available for inspection, outside the index.
            report(f"Episode {episode.number} excluded ({command}), counts={counts}", "ready")
        episode = writer = None

    report("Recorder ready", "ready")
    for event in node:
        kind = event["type"]
        if kind == "STOP" or (kind == "INPUT_CLOSED" and event["id"] == "command"):
            break
        if kind == "ERROR":
            raise RuntimeError(str(event.get("error")))
        if kind != "INPUT":
            continue
        key, value, meta = event["id"], event["value"], event["metadata"]
        if key == "command":
            command = value[0].as_py()
            if command == "start" and episode is None:
                number, task = meta["episode_number"], meta["task_index"]
                if type(number) is not int or number < 0 or type(task) is not int or task < 0:
                    raise ValueError("Invalid recording episode number or task index")
                episode = Episode(number=number, task_index=task)
                writer = dataset.create_episode_writer(episode)
                camera_frames = dict.fromkeys(camera_inputs, 0)
                last_image_ns = dict.fromkeys(camera_inputs, 0)
                report(f"Recording episode {number}", "recording")
            elif command in ("success", "fail", "cancel", "quit"):
                finish(command)
                if command == "quit":
                    return
            continue
        if episode is None:
            continue
        # Only dispatched teaching actions belong in the action stream.
        if key == "arm_left_action" and (meta.get("accepted") is False or meta.get("target_seq") == 0):
            continue
        stamp = meta[stamps[key]]
        if type(stamp) is not int or stamp <= 0:
            raise ValueError(f"Invalid source timestamp on {key}")
        if key == "arm_left_action":
            joint_sample(value, stamp, episode.left_actions, episode.left_action_timestamps)
        elif key == "arm_left_observation":
            joint_sample(value, stamp, episode.left_observations, episode.left_observation_timestamps)
        else:
            if meta["encoding"] != "jpeg" or stamp <= last_image_ns[key]:
                raise ValueError("Expected timestamp-ordered JPEG frames")
            if value.type != pa.uint8() or not len(value):
                raise ValueError("Expected a contiguous native uint8 JPEG")
            writer.write_camera_image(key.removeprefix("camera_"), value, stamp, "jpeg")
            last_image_ns[key] = stamp
            camera_frames[key] += 1
    finish("quit")


def main():
    import dora

    args = argparse.Namespace(directory=pathlib.Path(os.environ["DIRECTORY"]),
                              name=os.environ["NAME"], operation_type="teleop")
    with open(os.environ["METADATA_FILE"], encoding="utf-8") as source:
        metadata = yaml.safe_load(source)
    node = dora.Node()
    _collect_dynamic_metadata(metadata, args, node)
    root = args.directory / args.name
    root.mkdir(parents=True, exist_ok=True)
    with FileLock(str(root / ".recorder.lock"), timeout=0):
        if os.environ.get("OPENARM_DRAG_DATASET_NAME") == args.name:
            from drag_task import recording_tasks

            metadata["tasks"] = recording_tasks(root, os.environ.get("OPENARM_DRAG_TASK_PROMPT"), metadata)
        run_collection(node, DatasetWriter(args.directory, args.name, metadata))


if __name__ == "__main__":
    main()
