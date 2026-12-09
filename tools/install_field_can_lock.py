"""Install the field CAN lock without ever changing the inode used by existing owners."""
import argparse
import fcntl
import os
from pathlib import Path
import tempfile


def replace_link(path, target):
    with tempfile.TemporaryDirectory(dir=path.parent, prefix=".can-lock-") as tmp:
        link = Path(tmp) / "link"
        link.symlink_to(target)
        os.replace(link, path)


def install_field_can_lock(repo, site, *, check_only=False):
    state = repo / "runtime/state"
    lock = state / "can1-control.lock"
    archived = site / "旧文件/原部署/left_arm_commissioning"
    legacy_dir = archived if archived.is_dir() else site / "left_arm_commissioning"
    legacy = legacy_dir / "can1-control.lock"
    vendor = repo / "vendor/frozen_robot/left_arm_commissioning"
    if state.is_symlink() or lock.is_symlink() or (lock.exists() and not lock.is_file()):
        raise ValueError(f"Expected a physical lock under {state}")
    if os.path.lexists(vendor) and not (
        vendor.is_symlink() and vendor.resolve() in (legacy.parent.resolve(), state.resolve())
    ):
        raise ValueError(f"Unexpected frozen-controller lock location: {vendor}")

    # A legacy process that opened its file before the switch keeps the same inode.
    if legacy.exists() and lock.exists() and not legacy.samefile(lock):
        raise ValueError(f"Conflicting CAN lock files: {legacy}, {lock}")
    if legacy.is_symlink() and legacy.resolve() != lock:
        raise ValueError(f"Unexpected legacy CAN lock target: {legacy}")
    if os.path.lexists(legacy) and not legacy.is_file():
        raise ValueError(f"Invalid legacy CAN lock: {legacy}")
    legacy_in_state = legacy.parent.resolve() == state.resolve()
    legacy_ready = legacy_in_state or not legacy.parent.exists() or (
        legacy.is_symlink() and lock.is_file() and legacy.samefile(lock)
    )
    vendor_ready = not os.path.lexists(vendor) or vendor.resolve() == state.resolve()
    if lock.is_file() and legacy_ready and vendor_ready:
        return lock
    if check_only:
        raise ValueError(f"Field CAN lock installation is incomplete: {lock}")
    state.mkdir(exist_ok=True, parents=True)
    # At an existing deployment create an initial lock at the old location first,
    # so any concurrent legacy opener competes for exactly the same file.
    origin = legacy if legacy.exists() or (not lock.exists() and legacy.parent.is_dir()) else lock
    with origin.open("a+b") as held:
        try:
            fcntl.flock(held, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError(f"CAN lock in use: {origin}") from exc
        if not lock.exists():
            os.link(origin, lock)
        if not os.path.samestat(os.fstat(held.fileno()), lock.stat()):
            raise RuntimeError("CAN lock inode changed during migration")
        if not legacy_in_state and legacy.parent.is_dir() and not legacy.is_symlink():
            if legacy.exists() and not legacy.samefile(lock):
                raise RuntimeError(f"A different legacy lock appeared: {legacy}")
            if legacy.exists():
                replace_link(legacy, lock)
            else:
                legacy.symlink_to(lock)
        if not vendor_ready:
            replace_link(vendor, state)
    return lock


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repo-root", type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument("--robot-root", type=Path, default=Path.home() / "openarm_reproduce_20261017")
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    print(install_field_can_lock(args.repo_root.resolve(strict=True),
                                 args.robot_root.resolve(strict=True), check_only=args.check))
