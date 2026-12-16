"""Install site-specific resources for running the repository's π controller on Ubuntu."""
import argparse
import filecmp
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

from install_field_can_lock import install_field_can_lock


SOURCE_TAG = "ubuntu-source-20261201"
EXPORT_TREE = "3f5756b35388967a506044febe507b243e7e06a1"
ADAPTER = "pi_left_adapter_20261019"
CALIBRATION = "pi_left_libero_contract_20261020"
SCENE = "pi_left_bottle_task_v2_20261027_cj31od5n"
CONTACT = "pi_left_bottle_supported_v3_20261027_w5jsjod2"
OFFLINE = "pi_left_offline_adapter_20261021_v2"
CAMERA = "ros2_multicam_20261019"
CAPTURE = "ros2_flow_20261019"
GRAVITY = "pi_left_peer_recovery_20261020"
CLIENT = "pi_checkpoint_bridge_20261019"
CAMERA_PROFILE = Path(CAMERA) / "camera_profiles.json"
SCENE_DIRECTORY = Path(SCENE) / "approach_preparation/scene"
SHARED_SCENE_CONFIGS = ("selected_initialization.json", "task_scene.json")
GRAVITY_MODEL = GRAVITY + "/src/openarm_left_peer_recovery/model/peer_inertial.xml"
TAGGED_SOURCES = (
    OFFLINE + "/offline_adapter.py", SCENE + "/task_scene.py", CONTACT + "/contact_control.py",
    CAMERA + "/camera_io.py", CAMERA + "/probe_video.py", CAPTURE + "/camera_capture.py",
)


def git(repo, *args):
    return subprocess.check_output(["git", "-C", str(repo), *args])


def symlink(path, target):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.symlink_to(target)


def stage_resources(staging, repo, field):
    from openarm_control.motion.field_model import materialize_field_scene

    env = field.parent
    vendor = repo / "vendor/frozen_robot"
    manifest = json.loads((repo / "config/baseline_manifest.json").read_bytes())
    # Keep the original plan, component and evidence hashes. The verifier still
    # requires each of its 95 bound files to resolve inside the selected vendor root.
    manifest["robot_root"] = str(vendor)
    (staging / "baseline_manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n")
    for name in TAGGED_SOURCES:
        data = git(repo, "show", SOURCE_TAG + ":deployment/" + name)
        dest = staging / "modules" / name
        dest.parent.mkdir(parents=True, exist_ok=True)
        dest.write_bytes(data)

    camera_profiles = repo / "config/field-camera-profiles.json"
    if hashlib.sha256(camera_profiles.read_bytes()).hexdigest() != "aed32456d44c1555a1cbd30ee9cb608514f587ca12fa507ff5846e65d39a43cc":
        raise ValueError("Field camera profiles differ from the verified installation")
    symlink(staging / "modules" / CAMERA_PROFILE, camera_profiles)
    symlink(staging / "modules" / GRAVITY_MODEL, repo / "config/field-model/peer_inertial.xml")

    entries = {}
    for name in [ADAPTER, CALIBRATION]:
        directory = repo / "config/export-runtime" / name
        originals = git(repo, "ls-tree", "--name-only", f"{EXPORT_TREE}:{name}").decode().splitlines()
        for filename in originals:
            if (directory / filename).read_bytes() != git(repo, "show", f"{EXPORT_TREE}:{name}/{filename}"):
                raise ValueError("The export and control adapters differ: " + filename)
        entries[name] = directory

    for name in [OFFLINE, SCENE, CONTACT, CAMERA, CAPTURE, GRAVITY, CLIENT]:
        entries[name] = field / "modules" / name
    entries[".venv"] = env / "site"
    # Both native and historical consumers must continue using the same lock inode.
    entries["left_arm_commissioning"] = env / "state"
    symlink(staging / "modules" / CLIENT / ".venv", env / "policy-client")
    scene = staging / "modules" / SCENE_DIRECTORY
    materialize_field_scene(repo, scene)
    for name in SHARED_SCENE_CONFIGS:
        original = repo / "config/export-runtime" / SCENE_DIRECTORY / name
        generated = scene / name
        if generated.read_bytes() != original.read_bytes():
            raise ValueError("The field scene requires a generated copy: " + name)
        generated.unlink()
        generated.symlink_to(original)
    return entries


def previous_resources(staged, field, site):
    """Upgrade only files and links from a known previous installation."""
    modules = Path("modules")
    scene = modules / SCENE_DIRECTORY
    previous = []
    copies = [modules / GRAVITY_MODEL, modules / CAMERA_PROFILE]
    if (field / scene).is_symlink():
        if (field / scene).readlink() == site / SCENE_DIRECTORY:
            previous.append(scene)
    else:
        copies.extend(scene / name for name in SHARED_SCENE_CONFIGS)
    for relative in copies:
        target = field / relative
        if not target.is_symlink() and target.is_file() and target.read_bytes() == (staged / relative).read_bytes():
            previous.append(relative)
    return previous


def check_existing(expected, installed, upgrades=()):
    for directory, directories, files in os.walk(expected):
        for name in directories + files:
            src = Path(directory) / name
            relative = src.relative_to(expected)
            if relative in upgrades or any(parent in upgrades for parent in relative.parents):
                continue
            target = installed / relative
            if src.is_symlink():
                matches = target.is_symlink() and target.readlink() == src.readlink()
            elif src.is_dir():
                matches = target.is_dir() and not target.is_symlink()
            else:
                matches = target.is_file() and not target.is_symlink() and filecmp.cmp(src, target, shallow=False)
            if not matches:
                raise ValueError("Existing field install differs: " + str(target))


def install(repo, site, check_only=False):
    vendor = repo / "vendor/frozen_robot"
    env = repo / "runtime"
    field = env / "pi-control"
    if not (env / "site/bin/python").is_file() or not (env / "policy-client/bin/python").is_file():
        raise FileNotFoundError("The installed site and π-client environments must be present in " + str(env))
    install_field_can_lock(repo, site, check_only=check_only)
    sys.path.insert(0, str(repo))
    with tempfile.TemporaryDirectory(prefix=".pi-resources-", dir=None if check_only else env) as tmp:
        staged = Path(tmp) / "field"
        staged.mkdir()
        entries = stage_resources(staged, repo, field)
        new = not os.path.lexists(field)
        upgrades = []
        if not new:
            if field.is_symlink() or not field.is_dir():
                raise ValueError("Invalid field resource directory: " + str(field))
            if not check_only:
                upgrades = previous_resources(staged, field, site)
            check_existing(staged, field, upgrades)
        if check_only and new:
            raise FileNotFoundError(field)
        missing = []
        for relative, target in entries.items():
            dest = vendor / relative
            if os.path.lexists(dest):
                if not dest.is_symlink() or dest.readlink() != target:
                    raise ValueError("Refusing to replace an existing resource: " + str(dest))
            else:
                if check_only:
                    raise FileNotFoundError(dest)
                missing.append((dest, target))
        rules = ["/" + str((vendor / rel).relative_to(repo)) for rel in entries]
        graph = Path(git(repo, "rev-parse", "--path-format=absolute", "--git-path", "info/exclude").decode().strip())
        before = graph.read_bytes() if graph.exists() else b""
        additions = [r for r in rules if r not in before.decode().splitlines()]
        linked = []
        wrote_rules = False
        installed_now = False
        replaced = []
        try:
            if new:
                staged.rename(field)
                installed_now = True
            for index, relative in enumerate(upgrades):
                target = field / relative
                backup = Path(tmp) / f"previous-{index}"
                target.rename(backup)
                replaced.append((relative, backup))
                (staged / relative).rename(target)
            for dest, target in missing:
                dest.symlink_to(target)
                linked.append(dest)
            if additions and not check_only:
                graph.parent.mkdir(parents=True,exist_ok=True)
                graph.write_bytes(before.rstrip(b"\n") + b"\n" + ("\n".join(additions) + "\n").encode())
                wrote_rules = True
            result = json.loads(subprocess.check_output(
                [str(env / "site/bin/python"), "-B", "-c",
                 "import json,sys; from openarm_control.validation.baseline import verify_manifest;"
                 " from openarm_control.runtime.review_inputs import FIELD_REVIEW,load_review_inputs;"
                 " load_review_inputs(FIELD_REVIEW);"
                 " print(json.dumps(verify_manifest(sys.argv[1])))", str(field / "baseline_manifest.json")],
                cwd=repo, env=dict(os.environ, PYTHONPATH=str(repo), PYTHONDONTWRITEBYTECODE="1")))
            if not result["passed"] or result["files_checked"] != 95:
                raise ValueError("Frozen controls failed validation: " + str(result["errors"]))
        except BaseException:
            if wrote_rules:
                graph.write_bytes(before)
            for dest in reversed(linked):
                dest.unlink()
            for relative, backup in reversed(replaced):
                target = field / relative
                if os.path.lexists(target):
                    target.rename(staged / relative)
                backup.rename(target)
            if installed_now:
                field.rename(staged)
            raise
    return field / "baseline_manifest.json"


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot-root", type=Path, default=Path.home() / "openarm-field")
    parser.add_argument("--repo-root", type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument("--check", action="store_true", help="Verify the existing install and hashes.")
    args=parser.parse_args()
    print(install(args.repo_root.resolve(strict=True),args.robot_root.resolve(strict=True),args.check))


if __name__ == "__main__":
    main()
