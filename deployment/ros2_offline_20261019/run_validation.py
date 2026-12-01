"""Launch, check and shut down the isolated mock graph in a bounded run."""
import os
import signal
import subprocess
import sys
import time
import uuid
from datetime import datetime, timezone
from pathlib import Path


def main():
    task_dir = Path(__file__).resolve().parent
    run_dir = task_dir / "validation_runs" / (
        datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ") + "_" + uuid.uuid4().hex[:8])
    run_dir.mkdir(parents=True, exist_ok=False)
    env = dict(os.environ, ROS_LOG_DIR=str(run_dir / "ros_logs"))
    launch = None
    check = None
    code = 1
    with (run_dir / "launch.log").open("w") as launch_log, (run_dir / "check.log").open("w") as check_log:
        try:
            launch = subprocess.Popen(["bash", str(task_dir / "run_mock.sh")], env=env,
                                      stdout=launch_log, stderr=subprocess.STDOUT, start_new_session=True)
            time.sleep(2.5)
            if launch.poll() is not None:
                raise RuntimeError("Mock launch exited before the check started")
            check = subprocess.Popen([sys.executable, str(task_dir / "verify_mock.py")], env=env,
                                     stdout=check_log, stderr=subprocess.STDOUT, start_new_session=True)
            code = check.wait(timeout=55)
        finally:
            for proc in (check, launch):
                if proc is not None and proc.poll() is None:
                    os.killpg(proc.pid, signal.SIGINT)
                    try:
                        proc.wait(timeout=8)
                    except subprocess.TimeoutExpired:
                        os.killpg(proc.pid, signal.SIGKILL)
                        proc.wait(timeout=3)
    print((run_dir / "check.log").read_text(), end="")
    print(f"Logs: {run_dir}")
    return code


if __name__ == "__main__":
    raise SystemExit(main())
