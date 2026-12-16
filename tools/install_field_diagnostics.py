"""Install the pinned modules required by the field diagnostic commands."""
import argparse
import hashlib
import os
from pathlib import Path
import subprocess
import tempfile

REPO = Path(__file__).resolve().parents[1]
TREE = "8f20d2de172d766c2ef574c375578957fe6ea6b1"
TAG_TREE = "ubuntu-source-20261201:deployment/pi_left_continuous_policy"

# Dependencies of the pinned CLI, including suites loaded by unittest name and
# files read directly to check source hashes in historical preparations.
REQUIRED_FILES = {
    "active_policy.py", "active_runtime.py", "async_worker.py", "audit_active_runtime.py",
    "audit_p1.py", "baseline.py", "buffer_binding.py", "camera_source.py", "can_preflight.py",
    "cartesian_reference.py", "continuous_support.py", "control_clock.py",
    "controller_replay.py", "encode_only.py", "episode_contract.py", "execution_journal.py",
    "execution_records.py", "feedback_receive.py", "fresh_buffer.py", "grasp_task.py",
    "ingress.py", "main.py", "motion_evidence.py", "native_camera_shadow.py", "native_can.py",
    "native_watchdog.py", "observations.py", "p1_reference.py", "p1_review.py",
    "persistent_gripper.py", "policy_limits.py", "prediction_timing.py",
    "readonly_publisher.py", "reference_replay.py", "render_recorded_pi_pose.py",
    "runtime_core.py", "runtime_fake.py", "runtime_fixture.py", "runtime_model_guard.py",
    "runtime_owner.py", "runtime_references.py", "runtime_scope.py", "runtime_services.py",
    "scoped_references.py", "shadow_pipeline.py", "task_configuration.py",
    "task_scene_input.py", "test_baseline.py", "test_controller.py", "test_native_can.py",
    "test_p1_geometry.py", "test_p1_reference.py", "test_persistent_gripper.py",
    "test_runtime_lifecycle.py", "test_scoped_runtime.py", "test_task_configuration.py",
    "verify_native_software.py", "verify_runtime.py", "verify_scoped_runtime.py",
    "verify_task_runtime.py", "video_recording.py",
}


def git(*args):
    return subprocess.check_output(["git", "-C", str(REPO), *args])


def check_blob(path, oid):
    if path.is_symlink() or not path.is_file():
        raise ValueError(f"Expected an installed regular file: {path}")
    data = path.read_bytes()
    actual = hashlib.sha1(b"blob " + str(len(data)).encode() + b"\0" + data).hexdigest()
    if actual != oid:
        raise ValueError(f"Installed diagnostic differs from its Git object: {path}")


def install_new(target, objects, links):
    target.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=target.parent, prefix=".install-") as tmp:
        staging = Path(tmp) / "tree"
        staging.mkdir()
        for name in sorted(REQUIRED_FILES):
            (staging / name).write_bytes(git("cat-file", "blob", objects[name]))
        for name, source in links.items():
            (staging / name).symlink_to(os.path.relpath(source, target))
        try:
            staging.rename(target)
        except OSError:
            if target.is_symlink() or not target.is_dir():
                raise
            # A concurrent installation created the target. Verify it below.


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="Verify files and links without changing the installation.")
    args = parser.parse_args()
    if git("rev-parse", TAG_TREE).decode().strip() != TREE:
        raise SystemExit("Ubuntu diagnostic sources do not match the pinned source tree")

    objects = {}
    for line in git("ls-tree", "-z", TREE).split(b"\0"):
        if line:
            header, name = line.split(b"\t", 1)
            mode, _, oid = header.split()
            if mode in (b"100644", b"100755") and name.endswith(b".py"):
                objects[name.decode()] = oid.decode()
    missing = REQUIRED_FILES.difference(objects)
    if missing:
        raise ValueError(f"Required files missing from pinned tree: {sorted(missing)}")

    # The historical audit reads prepared source paths relative to its own
    # file. Link those paths back to the maintained package and field config.
    package = REPO / "openarm_control"
    links = {p.name: p for p in package.iterdir() if p.name != "__pycache__" and not p.name.startswith(".")}
    links["baseline_manifest.json"] = REPO / "runtime/pi-control/baseline_manifest.json"
    links["task_bottle.json"] = REPO / "config/task_bottle.json"
    target = REPO / "runtime" / "field-diagnostics" / TREE
    if not os.path.lexists(target):
        if args.check:
            raise FileNotFoundError(target)
        install_new(target, objects, links)
    if target.is_symlink() or not target.is_dir():
        raise ValueError(f"Expected the diagnostic installation directory: {target}")
    for name in REQUIRED_FILES:
        check_blob(target / name, objects[name])
    for name, source in links.items():
        link = target / name
        if not link.is_symlink() or link.resolve() != source.resolve():
            raise ValueError(f"Installed artifact points elsewhere: {link}")

    # Only exact Git originals from the former full-tree install may be removed.
    obsolete = sorted(name for name in objects.keys() - REQUIRED_FILES if os.path.lexists(target / name))
    if obsolete and args.check:
        raise SystemExit(f"{len(obsolete)} retired diagnostic files are installed. Run without --check to clean them.")
    for name in obsolete:
        check_blob(target / name, objects[name])
    for name in obsolete:
        (target / name).unlink(missing_ok=True)
    print(f"{len(REQUIRED_FILES)} pinned diagnostic and support modules: {target}")
    if obsolete:
        print(f"Removed {len(obsolete)} retired files from the full-tree installation.")


if __name__ == "__main__":
    main()
