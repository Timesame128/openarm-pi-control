"""Record the existing Dora JPEG streams during one physical drag replay."""
import json
import os
from pathlib import Path
import time

import pyarrow as pa

from recorder import Episode, EpisodeWriter


CAMERAS = {"camera_main": "main", "camera_wrist_left": "wrist_left"}
REPLAY_PHASES = ("stiffening", "replay", "return_hold", "at_start")


def run(node, directory):
    writer = None
    transitions = []
    counts = dict.fromkeys(CAMERAS.values(), 0)
    last = dict.fromkeys(CAMERAS.values(), 0)
    phase = None
    try:
        for event in node:
            if event["type"] == "STOP":
                break
            if event["type"] != "INPUT":
                continue
            key, data, metadata = event["id"], event["value"], event["metadata"]
            if key == "session":
                new_phase = data[0].as_py()["phase"]
                if new_phase == phase:
                    continue
                phase = new_phase
                if writer is None and phase in REPLAY_PHASES:
                    directory.mkdir(exist_ok=False)
                    writer = EpisodeWriter(directory, Episode(number=0, task_index=0))
                    print("Replay cameras recording", flush=True)
                if writer is not None:
                    transitions.append({"phase": phase, "observed_time_ns": time.time_ns()})
                    if phase not in REPLAY_PHASES:
                        break
            elif writer is not None and key in CAMERAS:
                view = CAMERAS[key]
                stamp = metadata["capture_time_ns"]
                if metadata["encoding"] != "jpeg" or data.type != pa.uint8() or not len(data):
                    raise ValueError("Expected native camera JPEG")
                if stamp <= last[view]:
                    raise ValueError("Replay camera timestamp regressed")
                writer.write_camera_image(view, data, stamp, "jpeg")
                last[view] = stamp
                counts[view] += 1
    finally:
        if writer is not None:
            with (directory / "captures.json").open("x", encoding="utf-8") as out:
                json.dump({"phases": transitions, "frames": counts}, out, indent=2)
            print(f"Replay cameras saved: {counts}", flush=True)


if __name__ == "__main__":
    import dora

    run(dora.Node(), Path(os.environ["OPENARM_REPLAY_IMAGES"]))
