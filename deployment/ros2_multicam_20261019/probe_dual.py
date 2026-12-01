"""Eight-second, capture-only simultaneous RGB test, without motor/ROS startup."""
import json
import time
import uuid
from datetime import datetime, timezone
from pathlib import Path

from camera_io import RGBStream, VIEWS, load_profiles


def main():
    run_dir = Path(__file__).resolve().parent / "capture_checks" / (
        datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ") + "_" + uuid.uuid4().hex[:8])
    run_dir.mkdir(parents=True, exist_ok=False)
    streams, pairs = {}, []
    previous = {view: 0 for view in VIEWS}
    result = {"passed": False, "hardware_control": False, "rgb_only": True}
    try:
        for view, config in load_profiles().items():
            streams[view] = RGBStream(view, config, run_dir)
        end = time.monotonic() + 8
        while time.monotonic() < end:
            frames = {view: streams[view].read() for view in VIEWS}
            now = time.time_ns()
            if all(frame is not None and frame[0] != previous[view] and
                   0 <= now - frame[0] <= 150_000_000 for view, frame in frames.items()):
                difference_ms = abs(frames["main"][0] - frames["left_wrist"][0]) / 1e6
                if difference_ms <= 150:
                    pairs.append(difference_ms)
                    previous = {view: frames[view][0] for view in VIEWS}
            time.sleep(0.01)
        result["paired_frames"] = len(pairs)
        result["max_camera_host_time_difference_ms"] = max(pairs) if pairs else None
    except Exception as exc:
        result["error"] = str(exc)
    finally:
        for stream in streams.values():
            try:
                stream.close()
            except Exception as exc:
                result["close_error"] = str(exc)
        result["cameras"] = {view: stream.summary() for view, stream in streams.items()}
        result["passed"] = (len(streams) == 2 and result.get("paired_frames", 0) >= 30 and
                             "error" not in result and "close_error" not in result and
                             all(stream.error is None and len(stream.timestamps) >= 40 for stream in streams.values()))
        (run_dir / "result.json").write_text(json.dumps(result, indent=2) + "\n")
        print(json.dumps({"passed": result["passed"], "result": str(run_dir / "result.json"),
                          "paired_frames": result.get("paired_frames"), "error": result.get("error")}))
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
