"""Bounded ROS2 process orchestration and evidence checks for the local flow."""
import argparse
import json
import os
import signal
import subprocess
import sys
import time
import uuid
from datetime import datetime, timezone
from pathlib import Path

import numpy as np


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--camera", choices=["real", "synthetic"], default="real")
    parser.add_argument("--duration", type=float, default=20)
    args = parser.parse_args()
    if not 18 <= args.duration <= 30:
        parser.error("Duration must be between 18 and 30 seconds for the injected-outage check")
    root = Path(__file__).resolve().parent
    run_dir = root / "runs" / (
        datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ") + "_" + uuid.uuid4().hex[:8])
    run_dir.mkdir(parents=True, exist_ok=False)
    env = dict(os.environ, ROS_LOG_DIR=str(run_dir / "ros_logs"))
    processes, logs, exit_codes = {}, [], {}
    summary = {"passed": False, "hardware_control": False, "learned_policy": False,
               "remote_autodl": False, "camera_source": args.camera, "run_dir": str(run_dir)}

    def start(name, command):
        output = (run_dir / f"{name}.log").open("x")
        logs.append(output)
        processes[name] = subprocess.Popen(command, stdout=output, stderr=subprocess.STDOUT,
                                            env=env, start_new_session=True)

    try:
        start("mock", ["bash", str(root.parent / "ros2_offline_20261019/run_mock.sh")])
        start("service", [sys.executable, str(root / "test_policy_server.py"),
                          "--run-dir", str(run_dir), "--fail-after", "10"])
        deadline = time.monotonic() + 5
        address = run_dir / "service_address.json"
        while not address.exists() and time.monotonic() < deadline:
            time.sleep(0.05)
        url = json.loads(address.read_text())["url"]
        time.sleep(2.5)
        if any(p.poll() is not None for p in processes.values()):
            raise RuntimeError("Mock launch or test policy service exited early")
        for role in ("executor", "policy", "observer"):
            start(role, [sys.executable, str(root / "flow_nodes.py"), role,
                         "--run-dir", str(run_dir), "--duration", str(args.duration),
                         "--camera", args.camera, "--url", url])
        deadline = time.monotonic() + args.duration + 10
        while time.monotonic() < deadline:
            roles = [processes[k] for k in ("executor", "policy", "observer")]
            if any(p.poll() not in (None, 0) for p in roles):
                raise RuntimeError("A ROS2 flow node failed; inspect the role logs")
            if all(p.poll() is not None for p in roles):
                break
            time.sleep(0.1)
        else:
            raise RuntimeError("ROS2 flow exceeded the bounded duration")
    except Exception as exc:
        summary["error"] = f"{type(exc).__name__}: {exc}"
    finally:
        for name, proc in reversed(list(processes.items())):
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
                try:
                    proc.wait(timeout=7)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait(timeout=3)
            exit_codes[name] = proc.returncode
        for output in logs:
            output.close()
        summary["exit_codes"] = exit_codes

    try:
        stats = {role: json.loads((run_dir / f"{role}.stats.json").read_text())
                 for role in ("observer", "policy", "executor", "service")}
        summary["stats"] = stats
        obs, policy, exe, service = [stats[k] for k in ("observer", "policy", "executor", "service")]
        records = [json.loads(line) for line in (run_dir / "observer.events.jsonl").read_text().splitlines()]
        states = np.asarray([r["state"] for r in records if r["event"] == "observation"])
        spans = np.ptp(states, axis=0)
        summary["observed_motion_span_rad"] = spans.tolist()
        checks = {
            "all_nodes_ended_normally": all(v == 0 for v in exit_codes.values()),
            "valid_observations": obs["observations"] >= 50 and obs["max_pair_difference_ms"] <= 150,
            "http_policy_roundtrips": policy["successful_requests"] == service["successes"] == 10,
            "four_actions_per_chunk": exe["chunks_completed"] >= 7 and
                                      exe["goals_succeeded"] == 4 * exe["chunks_completed"],
            "no_rejected_chunks": exe["rejected_chunks"] == 0,
            "new_observations_contain_both_arm_and_gripper_motion":
                all(spans[i] > 0.001 for i in (6, 7, 14, 15)),
            "injected_policy_outage_seen": service["injected_failures"] > 0 and policy["service_errors"] > 0,
            "watchdog_held_position": exe["watchdog_holds"] >= 1 and exe.get("hold_samples", 0) >= 10 and
                                      exe.get("hold_position_span_rad", 1) <= 0.0001,
            "no_role_failure": all(not stats[k]["failed"] for k in ("observer", "policy", "executor")),
        }
        summary["checks"] = checks
        summary["passed"] = "error" not in summary and all(checks.values())
    except Exception as exc:
        summary["validation_error"] = f"{type(exc).__name__}: {exc}"
    (run_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"passed": summary["passed"], "summary": str(run_dir / "summary.json"),
                      "error": summary.get("error", summary.get("validation_error")),
                      "checks": summary.get("checks")}))
    return 0 if summary["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
