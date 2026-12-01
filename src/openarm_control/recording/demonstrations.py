"""Offline demonstration archives; consumes snapshots and commands, never devices.

Teacher values are declared commands, not measured feedback or proof of dispatch.
Packing/replay does not authorize execution or qualify an episode for training.
"""
import copy
import hashlib
import html
import json
from pathlib import Path
import struct
import zlib
import base64

import numpy as np

from openarm_control.sensing.observations import integer, read_published, validate_payload


SCHEMA = "openarm_demonstration_episode_v1"
CLOCK = "robot_host_unix_ns"
MAX_SENSOR_AGE_NS = 150_000_000
ACTION_DIMS = {"raw_joint_target_rad_8": 8, "libero_delta_7": 7}
SOURCES = {"human_teleoperation", "synthetic_fixture"}
OUTCOMES = {"success", "failure", "aborted", "unknown"}


def _json(value):
    return json.dumps(value, ensure_ascii=False, sort_keys=True, allow_nan=False)


def _sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def _text(value, name):
    if not isinstance(value, str) or not value.strip():
        raise ValueError("Missing " + name)
    return value


def _action(value):
    required = {"command_id", "session", "sequence", "generation", "observation_ns",
                "action_timestamp_ns", "clock_domain", "source", "action_space",
                "values", "phase"}
    if not isinstance(value, dict) or set(value) != required:
        raise ValueError("Expected explicit teacher command and observation identity")
    for name in ("command_id", "session", "phase"):
        _text(value[name], name)
    for name in ("sequence", "generation", "observation_ns", "action_timestamp_ns"):
        integer(value[name], name)
    if value["clock_domain"] != CLOCK:
        raise ValueError("Teacher and sensors must share robot_host_unix_ns")
    if value["source"] not in SOURCES or value["action_space"] not in ACTION_DIMS:
        raise ValueError("Unsupported teacher source or action space; policy output is not a demonstration")
    values = np.asarray(value["values"])
    if (values.dtype.kind not in "fiu" or
            values.shape != (ACTION_DIMS[value["action_space"]],) or
            not np.isfinite(values).all()):
        raise ValueError("Expected a finite teacher action of the declared dimension")
    return copy.deepcopy(value)


def _check_step(row, previous=None):
    index = integer(row["index"], "index")
    if row["payload_file"] != f"frames/{index:06d}.npz":
        raise ValueError("Unexpected frame path")
    a = _action(row["teacher_action"])
    o = row["observation"]
    for key in ("session", "sequence", "generation", "observation_ns"):
        if a[key] != o[key] or type(a[key]) is not type(o[key]):
            raise ValueError("Teacher command is paired with another observation: " + key)
    stamps = o["source_timestamps_ns"]
    if (len(stamps) != 3 or any(type(x) is not int or x < 0 for x in stamps)
            or min(stamps) != o["observation_ns"]
            or max(stamps) > o["created_ns"]
            or max(stamps) - min(stamps) > MAX_SENSOR_AGE_NS):
        raise ValueError("Invalid original sensor timestamps")
    if not o["created_ns"] <= a["action_timestamp_ns"] <= min(stamps) + MAX_SENSOR_AGE_NS:
        raise ValueError("Teacher action predates publication or uses stale sensors")
    expected = "synthetic_protocol_fixture" if a["source"] == "synthetic_fixture" else "owner_frame_snapshot"
    if o["source_mode"] != expected:
        raise ValueError("Synthetic observations cannot be relabelled as real demonstrations")
    _text(o["prompt"], "observation prompt")
    if previous is not None:
        p = previous["teacher_action"]
        for name in ("session", "generation", "source", "action_space", "clock_domain"):
            if a[name] != p[name]:
                raise ValueError("Episode changes " + name)
        if a["sequence"] <= p["sequence"] or a["action_timestamp_ns"] <= p["action_timestamp_ns"]:
            raise ValueError("Episode observation/action order is not strictly increasing")
        if o["observation_ns"] <= previous["observation"]["observation_ns"]:
            raise ValueError("Repeated or reversed observation source time")
    return a


def pack_episode(observations, actions, output, *, episode_id, task, outcome="unknown"):
    """Join explicit command identities to published snapshots without resampling."""
    _text(episode_id, "episode_id")
    _text(task, "task")
    if outcome not in OUTCOMES:
        raise ValueError("Unknown episode outcome")
    observations, actions, output = Path(observations), Path(actions), Path(output)
    commands = [json.loads(line) for line in actions.read_text(encoding="utf-8").splitlines() if line.strip()]
    if not commands:
        raise ValueError("Cannot archive an empty episode")
    rows, paths, command_ids = [], [], set()
    for command in commands:
        a = _action(command)
        path = observations / f"observation_{a['sequence']}.json"
        observation = read_published(path)
        metadata = json.loads(path.read_text(encoding="utf-8"))
        row = dict(index=len(rows), payload_file=f"frames/{len(rows):06d}.npz",
                   payload_sha256=observation.payload_sha256,
                   observation={key: metadata[key] for key in
                       ("session", "sequence", "generation", "observation_ns", "created_ns",
                        "prompt", "source_mode", "source_timestamps_ns")},
                   teacher_action=a)
        _check_step(row, rows[-1] if rows else None)
        if a["command_id"] in command_ids:
            raise ValueError("Duplicate teacher command identity")
        command_ids.add(a["command_id"])
        rows.append(row)
        paths.append(observation.input_path)
    # Existing episodes are never overwritten; a failed write has no final manifest.
    output.mkdir(parents=True, exist_ok=False)
    (output / "frames").mkdir()
    with (output / "steps.jsonl").open("x", encoding="utf-8", newline="\n") as stream:
        for row, source in zip(rows, paths):
            payload = source.read_bytes()
            if hashlib.sha256(payload).hexdigest() != row["payload_sha256"]:
                raise ValueError("Snapshot changed during archival")
            with (output / row["payload_file"]).open("xb") as destination:
                destination.write(payload)
            stream.write(_json(row) + "\n")
    first = rows[0]["teacher_action"]
    manifest = dict(schema=SCHEMA, episode_id=episode_id, task=task, outcome=outcome,
                    source=first["source"], action_space=first["action_space"], clock_domain=CLOCK,
                    steps=len(rows), steps_sha256=_sha(output / "steps.jsonl"),
                    action_semantics="declared_teacher_command_not_measured_or_proven_executed",
                    training_ready=False)
    with (output / "episode.json").open("x", encoding="utf-8") as stream:
        stream.write(_json(manifest) + "\n")
    return validate_episode(output)


def _load_episode(directory):
    root = Path(directory)
    manifest = json.loads((root / "episode.json").read_text(encoding="utf-8"))
    if (manifest.get("schema") != SCHEMA or manifest.get("clock_domain") != CLOCK
            or manifest.get("outcome") not in OUTCOMES or manifest.get("training_ready") is not False):
        raise ValueError("Invalid demonstration manifest")
    _text(manifest.get("episode_id"), "episode_id")
    _text(manifest.get("task"), "task")
    if manifest.get("action_semantics") != "declared_teacher_command_not_measured_or_proven_executed":
        raise ValueError("Teacher command semantics changed")
    path = root / "steps.jsonl"
    if _sha(path) != manifest["steps_sha256"]:
        raise ValueError("Episode index changed")
    rows = []
    commands = set()
    with path.open(encoding="utf-8") as stream:
        for line in stream:
            if not line.endswith("\n"):
                raise ValueError("Interrupted episode index")
            row = json.loads(line)
            a = _check_step(row, rows[-1] if rows else None)
            if row["index"] != len(rows):
                raise ValueError("Noncontiguous episode index")
            if a["command_id"] in commands:
                raise ValueError("Duplicate teacher command identity")
            commands.add(a["command_id"])
            for key in ("source", "action_space", "clock_domain"):
                if a[key] != manifest[key]:
                    raise ValueError("Manifest and command disagree: " + key)
            payload = root / row["payload_file"]
            if _sha(payload) != row["payload_sha256"]:
                raise ValueError("Episode payload changed")
            validate_payload(payload)
            rows.append(row)
    if not rows or type(manifest["steps"]) is not int or len(rows) != manifest["steps"]:
        raise ValueError("Incomplete episode")
    return root, manifest, rows


def validate_episode(directory):
    _, manifest, rows = _load_episode(directory)
    times = [row["teacher_action"]["action_timestamp_ns"] for row in rows]
    intervals = [b - a for a, b in zip(times, times[1:])]
    spreads = [max(row["observation"]["source_timestamps_ns"]) -
               min(row["observation"]["source_timestamps_ns"]) for row in rows]
    repeated = [sum(rows[i]["observation"]["source_timestamps_ns"][view] ==
                    rows[i-1]["observation"]["source_timestamps_ns"][view]
                    for i in range(1, len(rows))) for view in range(3)]
    return dict(passed=True, episode_id=manifest["episode_id"], steps=len(rows),
                source=manifest["source"], action_space=manifest["action_space"],
                outcome=manifest["outcome"], training_ready=False, hardware_access=False,
                duration_s=(times[-1]-times[0])/1e9,
                mean_sample_hz=(len(rows)-1)*1e9/(times[-1]-times[0]) if len(rows)>1 else None,
                maximum_step_gap_ms=max(intervals)/1e6 if intervals else 0.,
                maximum_sensor_spread_ms=max(spreads)/1e6,
                repeated_source_frames=dict(zip(("main", "left_wrist", "state"), repeated)),
                maximum_observation_to_action_ms=max(
                    row["teacher_action"]["action_timestamp_ns"]-row["observation"]["observation_ns"]
                    for row in rows)/1e6)


def replay_frames(directory):
    """Yield verified original arrays and commands, without a robot executor."""
    root, _, rows = _load_episode(directory)
    for row in rows:
        with np.load(root / row["payload_file"], allow_pickle=False) as data:
            yield copy.deepcopy(row), {key: data[key].copy() for key in
                                      ("main_rgb", "wrist_rgb", "model_state", "raw_motor_rad")}


def _png(image):
    image = np.asarray(image)
    scale = max(1, int(np.ceil(max(image.shape[:2]) / 480)))
    image = np.ascontiguousarray(image[::scale, ::scale])
    height, width = image.shape[:2]
    def chunk(kind, data):
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data) & 0xffffffff)
    scanlines = b"".join(b"\x00" + row.tobytes() for row in image)
    data = (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(scanlines)) + chunk(b"IEND", b""))
    return "data:image/png;base64," + base64.b64encode(data).decode("ascii")


def _display_times(value):
    """Keep nanosecond integers exact in JavaScript, which has a 53-bit number limit."""
    if isinstance(value, dict):
        return {key: (str(item) if key.endswith("_ns") and type(item) is int
                      else [str(x) for x in item] if key == "source_timestamps_ns"
                      else _display_times(item)) for key, item in value.items()}
    return value


def render_replay(directory, output, *, max_frames=200):
    """Write a self-contained, read-only dual-camera viewer; no hardware playback."""
    if type(max_frames) is not int or max_frames <= 0:
        raise ValueError("max_frames must be a positive integer")
    summary = validate_episode(directory)
    frames = []
    for row, arrays in replay_frames(directory):
        if len(frames) >= max_frames:
            break
        if not frames:
            first_time_ns = row["teacher_action"]["action_timestamp_ns"]
        frames.append(dict(index=row["index"], time_ms=(row["teacher_action"]["action_timestamp_ns"]-first_time_ns)/1e6,
                           main=_png(arrays["main_rgb"]), wrist=_png(arrays["wrist_rgb"]),
                           teacher=_display_times(row["teacher_action"]), observation=_display_times(row["observation"]),
                           raw_motor_rad=arrays["raw_motor_rad"].tolist(),
                           model_state=arrays["model_state"].tolist()))
    payload = _json(frames).replace("<", "\\u003c")
    title = html.escape(summary["episode_id"])
    document = """<!doctype html><html lang="zh"><meta charset="utf-8">
<title>离线示教回放</title><style>
body{font-family:system-ui;margin:24px;background:#101b28;color:#e8eef4}
.images{display:flex;gap:16px;flex-wrap:wrap}img{max-width:45vw;max-height:420px}
input{width:min(900px,90vw)}button{padding:8px 18px}pre{white-space:pre-wrap}
</style><h1>离线示教回放：__TITLE__</h1>
<p>仅显示已保存图像、指令与实测状态，不发送机器人动作。来源：__SOURCE__。
显示 __SHOWN__ / __TOTAL__ 帧；数值为原始记录，画面仅缩小预览。</p>
<button id="play">播放</button> <span id="position"></span><br>
<input id="slider" type="range" min="0" max="__MAX__" value="0">
<div class="images"><div>主相机<br><img id="main"></div><div>腕相机<br><img id="wrist"></div></div>
<pre id="details"></pre><script>
const frames=__DATA__;
let index=0,timer=null;
const slider=document.getElementById('slider'),button=document.getElementById('play');
function stop(){clearTimeout(timer);timer=null;button.textContent='播放';}
function show(){const f=frames[index];slider.value=index;
document.getElementById('main').src=f.main;document.getElementById('wrist').src=f.wrist;
document.getElementById('position').textContent=(index+1)+' / '+frames.length;
document.getElementById('details').textContent=JSON.stringify(
{frame:f.index,phase:f.teacher.phase,teacher_command:f.teacher,observation:f.observation,
measured_raw_motor_rad:f.raw_motor_rad,model_state:f.model_state},null,2);}
function next(){if(index>=frames.length-1){stop();return;}
const delay=frames[index+1].time_ms-frames[index].time_ms;
timer=setTimeout(()=>{index++;show();next();},Math.max(0,delay));}
button.onclick=()=>{if(timer!==null){stop();return;}if(index>=frames.length-1)index=0;
show();button.textContent='暂停';next();};
slider.oninput=()=>{stop();index=Number(slider.value);show();};show();
</script></html>"""
    for old, new in (("__TITLE__", title), ("__SOURCE__", html.escape(summary["source"])),
                     ("__SHOWN__", str(len(frames))), ("__TOTAL__", str(summary["steps"])),
                     ("__MAX__", str(len(frames)-1)), ("__DATA__", payload)):
        document = document.replace(old, new)
    with Path(output).open("x", encoding="utf-8") as stream:
        stream.write(document)
    return dict(passed=True, rendered_frames=len(frames), total_frames=summary["steps"],
                truncated=len(frames)<summary["steps"], output=str(output), hardware_access=False)
