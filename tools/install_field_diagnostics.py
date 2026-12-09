"""Install byte-identical field diagnostics from the local, tagged Ubuntu sources."""
import argparse
import hashlib
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

REPO = Path(__file__).resolve().parents[1]
TREE = "8f20d2de172d766c2ef574c375578957fe6ea6b1"
TAG_TREE = "ubuntu-source-20261201:deployment/pi_left_continuous_policy"


def git(*args):
    return subprocess.check_output(["git", "-C", str(REPO), *args])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="Verify the installed diagnostic sources and links.")
    args = parser.parse_args()
    if git("rev-parse", TAG_TREE).decode().strip() != TREE:
        raise SystemExit("Ubuntu diagnostic sources do not match the pinned source tree")
    target = REPO / "runtime" / "field-diagnostics" / TREE
    if args.check:
        if not target.is_dir():
            raise FileNotFoundError(target)
    else:
        target.parent.mkdir(parents=True, exist_ok=True)
    manifest = {}
    for line in git("ls-tree", "-z", TREE).split(b"\0"):
        if line:
            header, name = line.split(b"\t", 1)
            mode, _, oid = header.split()
            if mode in (b"100644", b"100755") and name.endswith(b".py"):
                manifest[name.decode()] = oid.decode()
    staging = Path(tempfile.mkdtemp(dir=None if args.check else target.parent, prefix=".install-"))
    try:
        for name, oid in manifest.items():
            data = git("cat-file", "blob", oid)
            (staging / name).write_bytes(data)
        # Original diagnostics read the baseline and task configuration beside themselves.
        # A current preparation's source_sha256 uses the paths inside the maintained package.
        package = REPO / "src/openarm_control"
        materials = [(p.name, p) for p in package.iterdir() if p.name != "__pycache__" and not p.name.startswith(".")]
        field_manifest = REPO / "runtime/pi-control/baseline_manifest.json"
        # The manifest can be installed before or after the diagnostics.
        materials.extend([("baseline_manifest.json", field_manifest), ("task_bottle.json", REPO / "config/task_bottle.json")])
        for name, source in materials:
            path = staging / name
            if path.exists():
                raise RuntimeError(f"Source path collides with diagnostic file: {name}")
            path.symlink_to(os.path.relpath(source, staging), target_is_directory=source.is_dir())
        if target.exists():
            for name, oid in manifest.items():
                data = (target / name).read_bytes()
                actual = hashlib.sha1(b"blob " + str(len(data)).encode() + b"\0" + data).hexdigest()
                if actual != oid:
                    raise ValueError(f"Installed diagnostic differs from its Git object: {name}")
            for name, source in materials:
                if (target / name).resolve() != source.resolve():
                    raise ValueError(f"Installed artifact points elsewhere: {name}")
        else:
            try:
                staging.rename(target)
            except OSError:
                if not target.is_dir():
                    raise
                raise SystemExit("A concurrent installation finished. Run this command again to verify it.")
    finally:
        if staging.exists():
            shutil.rmtree(staging)
    print(f"{len(manifest)} original diagnostic and support modules: {target}")


if __name__ == "__main__":
    main()
