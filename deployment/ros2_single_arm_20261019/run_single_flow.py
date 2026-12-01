"""Run and verify the isolated real-camera/simulated-left-arm loop, then stop it."""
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

from single_model import COMPONENT, CONTROLLERS, GROUPS, JOINTS, NAMESPACE


def main():
    root = Path(__file__).resolve().parent
    run_dir = root / "runs" / (datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ") + "_" + uuid.uuid4().hex[:8])
    run_dir.mkdir(parents=True, exist_ok=False)
    env = dict(os.environ, ROS_LOG_DIR=str(run_dir / "ros_logs"))
    processes, logs = {}, []
    result = {"passed": False, "arm_side": "left", "hardware_control": False, "learned_policy": False,
              "remote_autodl": False, "joint_count": 8, "namespace": NAMESPACE, "run_dir": str(run_dir)}

    def start(name, command):
        log = (run_dir / f"{name}.log").open("x")
        logs.append(log)
        processes[name] = subprocess.Popen(command, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)

    try:
        profiles = json.loads((root / "camera_profiles.json").read_text())
        busy = subprocess.run(["fuser", *[p["device"] for p in profiles.values()]], capture_output=True)
        if busy.returncode == 0:
            raise RuntimeError("Cameras are in use. Close the direct preview window (Q/Esc) before running this flow.")
        start("mock", ["bash", str(root / "run_mock.sh")])
        start("service", [sys.executable, str(root / "test_service.py"), "--run-dir", str(run_dir)])
        address, deadline = run_dir / "service_address.json", time.monotonic() + 5
        while not address.exists() and time.monotonic() < deadline:
            time.sleep(0.05)
        url = json.loads(address.read_text())["url"]
        time.sleep(2.5)
        if any(p.poll() is not None for p in processes.values()):
            raise RuntimeError("Single-left mock launch or test service exited early")
        for role in ("audit", "executor", "policy", "observer"):
            start(role, [sys.executable, str(root / "single_nodes.py"), role, "--run-dir", str(run_dir),
                         "--duration", "22" if role == "audit" else "20", "--url", url])
        deadline = time.monotonic() + 35
        while time.monotonic() < deadline:
            nodes = [processes[role] for role in ("audit", "executor", "policy", "observer")]
            if any(p.poll() not in (None, 0) for p in nodes):
                raise RuntimeError("A single-left flow node failed; inspect the role log")
            if all(p.poll() is not None for p in nodes):
                break
            time.sleep(0.1)
        else:
            raise RuntimeError("Single-left flow exceeded the time limit")
    except Exception as exc:
        result["error"] = f"{type(exc).__name__}: {exc}"
    finally:
        for _, process in reversed(list(processes.items())):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=7)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait(timeout=3)
        result["exit_codes"] = {name: p.returncode for name, p in processes.items()}
        for log in logs:
            log.close()
    try:
        stats = {role: json.loads((run_dir / f"{role}.stats.json").read_text())
                 for role in ("observer", "policy", "executor", "audit", "service")}
        result["stats"] = stats
        obs, policy, exe, audit, service = [stats[k] for k in ("observer", "policy", "executor", "audit", "service")]
        observations = [json.loads(line) for line in (run_dir / "observer.events.jsonl").read_text().splitlines()]
        execution = [json.loads(line) for line in (run_dir / "executor.events.jsonl").read_text().splitlines()]
        states = np.asarray([e["state"] for e in observations if e["event"] == "observation"])
        span = np.ptp(states, axis=0)
        goals = [e for e in execution if e["event"] == "goal_sent"]
        expected_actions = sorted(f"{NAMESPACE}/{c}/follow_joint_trajectory" for c in GROUPS)
        no_other_goals = all(e["controller"] in GROUPS and e["joint_names"] == GROUPS[e["controller"]] for e in goals)
        result.update(observed_motion_span_rad=span.tolist(), right_arm_goal_count=sum(
            "right" in e["controller"] or any("right" in j for j in e["joint_names"]) for e in goals))
        checks = {
            "all_processes_ended_normally": all(code == 0 for code in result["exit_codes"].values()),
            "one_left_mock_hardware": len(audit["hardware"]) == 1 and audit["hardware"][0]["name"] == COMPONENT,
            "only_left_controllers": {c["name"] for c in audit["controllers"]} == set(CONTROLLERS),
            "only_eight_left_state_values": states.shape[1] == 8 and all(e["joint_order"] == JOINTS for e in observations),
            "two_real_cameras": set(obs["cameras"]) == {"main", "left_wrist"} and
                all(c["frames"] >= 100 and c["error"] is None for c in obs["cameras"].values()),
            "paired_observations": obs["observations"] >= 50 and obs["max_timestamp_spread_ms"] <= 150,
            "two_views_reached_service": service["validated_view_counts"] == {"main": 10, "left_wrist": 10},
            "eight_dimensional_service_contract": set(service["state_dimensions"]) == {8} and set(service["action_dimensions"]) == {8},
            "policy_roundtrips": policy["successful_requests"] == service["successes"] == 10,
            "two_left_actions_per_chunk": exe["chunks_completed"] == 10 and exe["goals_succeeded"] == 20 and len(goals) == 20,
            "no_right_arm_targets": no_other_goals and result["right_arm_goal_count"] == 0 and
                exe["action_clients"] == sorted(GROUPS) and audit.get("action_interfaces") == expected_actions and
                audit.get("executor_client_targets") == expected_actions and not audit["unexpected_targets"],
            "independent_audit_observed_flow": audit["graph_checks"] >= 10 and audit["observations_seen"] >= 50 and audit["chunks_seen"] >= 8,
            "left_joint7_and_gripper_moved_in_feedback": span[6] > 0.001 and span[7] > 0.001,
            "no_rejected_chunks": exe["rejected_chunks"] == 0 and service["invalid_requests"] == 0,
            "policy_outage_seen": service["injected_failures"] > 0 and policy["service_errors"] > 0,
            "watchdog_held_position": exe["watchdog_holds"] >= 1 and exe.get("hold_samples", 0) >= 10 and exe.get("hold_position_span_rad", 1) <= 0.0001,
            "no_role_failures": all(not stats[k]["failed"] for k in ("observer", "policy", "executor", "audit")),
        }
        checks = {name: bool(value) for name, value in checks.items()}
        result["checks"] = checks
        result["passed"] = "error" not in result and all(checks.values())
    except Exception as exc:
        result["validation_error"] = f"{type(exc).__name__}: {exc}"
    (run_dir / "summary.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps({"passed": result["passed"], "summary": str(run_dir / "summary.json"),
                      "error": result.get("error", result.get("validation_error")), "checks": result.get("checks")}))
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
