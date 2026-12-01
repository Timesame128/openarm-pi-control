"""Bounded read-only capture followed by idle USB enumeration monitoring."""
import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid


def devices(vendor, product):
    found = []
    for port in Path("/sys/bus/usb/devices").glob("*"):
        try:
            if (port / "idVendor").read_text().strip() != vendor:
                continue
            if (port / "idProduct").read_text().strip() != product:
                continue
            found.append({"port": port.name, "devnum": (port / "devnum").read_text().strip(),
                          "power_control": (port / "power/control").read_text().strip(),
                          "runtime_status": (port / "power/runtime_status").read_text().strip()})
        except (FileNotFoundError, PermissionError):
            continue
    return found


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", required=True)
    parser.add_argument("--active-seconds", type=int, default=20)
    parser.add_argument("--idle-seconds", type=int, default=90)
    args = parser.parse_args()
    if not 1 <= args.active_seconds <= 60 or not 1 <= args.idle_seconds <= 120:
        parser.error("Active duration must be 1..60 seconds; idle 1..120 seconds")
    root = Path(__file__).resolve().parent
    tag = datetime.now(timezone.utc).strftime("stability_%Y%m%dT%H%M%SZ_") + uuid.uuid4().hex[:8]
    snapshots = []
    child = None
    error = None
    log_path = root / f"{tag}.capture.log"
    samples_path = root / f"{tag}.samples.jsonl"
    started = time.monotonic()
    idle_started = None

    def terminate(_number, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, terminate)
    with log_path.open("x", encoding="utf-8") as capture_log, samples_path.open("x", encoding="utf-8") as sample_log:
        try:
            before_camera = devices("04b4", "4950")
            before_can = devices("0c72", "0011")
            if len(before_camera) != 1 or len(before_can) != 1:
                raise RuntimeError("Exactly one camera and one CAN adapter must be present")
            if before_camera[0]["power_control"] != "on":
                raise RuntimeError("Camera power/control must be on for this diagnostic")
            child = subprocess.Popen(
                ["bash", str(root / "run_observations.sh"), "--device", args.device,
                 "--duration", str(args.active_seconds)],
                stdout=capture_log, stderr=subprocess.STDOUT, start_new_session=True,
            )
            print("ACTIVE_CAPTURE", flush=True)
            while True:
                now = time.monotonic()
                exit_code = child.poll()
                if exit_code is not None and idle_started is None:
                    idle_started = now
                    print(f"IDLE_OBSERVATION capture_exit={exit_code}", flush=True)
                snapshot = {"timestamp_ns": time.time_ns(), "elapsed_s": now - started,
                            "phase": "capture" if idle_started is None else "idle",
                            "camera": devices("04b4", "4950"), "can": devices("0c72", "0011")}
                snapshots.append(snapshot)
                sample_log.write(json.dumps(snapshot) + "\n")
                sample_log.flush()
                if idle_started is not None and now - idle_started >= args.idle_seconds:
                    break
                if idle_started is None and now - started > args.active_seconds + 20:
                    raise RuntimeError("Capture exceeded its bounded startup/runtime allowance")
                time.sleep(1)
        except KeyboardInterrupt:
            error = "Interrupted"
        except Exception as exception:
            error = str(exception)
        finally:
            if child is not None and child.poll() is None:
                os.killpg(child.pid, signal.SIGINT)
                try:
                    child.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid, signal.SIGKILL)
                    child.wait(timeout=3)
    camera_missing = sum(len(s["camera"]) != 1 for s in snapshots)
    can_missing = sum(len(s["can"]) != 1 for s in snapshots)
    camera_identities = sorted({(d["port"], d["devnum"]) for s in snapshots for d in s["camera"]})
    can_identities = sorted({(d["port"], d["devnum"]) for s in snapshots for d in s["can"]})
    power_controls = sorted({d["power_control"] for s in snapshots for d in s["camera"]})
    exit_code = child.returncode if child is not None else None
    passed = (error is None and exit_code == 0 and bool(snapshots)
              and camera_missing == 0 and can_missing == 0
              and len(camera_identities) == 1 and len(can_identities) == 1 and power_controls == ["on"])
    result = {"passed": passed, "error": error, "capture_exit_code": exit_code,
              "active_seconds_requested": args.active_seconds, "idle_seconds_requested": args.idle_seconds,
              "elapsed_s": time.monotonic() - started, "samples": len(snapshots),
              "camera_missing_samples": camera_missing, "can_missing_samples": can_missing,
              "camera_usb_identities": camera_identities, "can_usb_identities": can_identities,
              "camera_power_controls": power_controls, "capture_log": str(log_path),
              "samples_file": str(samples_path), "result_file": str(root / f"{tag}.json"),
              "limitation": "Bounded test; one-second sysfs polling with USB device-number change detection"}
    with (root / f"{tag}.json").open("x", encoding="utf-8") as result_file:
        json.dump(result, result_file, indent=2)
    print(json.dumps(result, indent=2), flush=True)
    raise SystemExit(0 if passed else 1)


if __name__ == "__main__":
    main()
