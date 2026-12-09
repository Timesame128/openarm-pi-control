"""Point the field's installed teaching packages at the current source checkout."""
import argparse
import base64
import csv
import hashlib
import io
import json
import os
from pathlib import Path
import tempfile


PACKAGES = [
    "lib/openarm_control", "lib/openarm_driver", "lib/openarm_mujoco",
    "nodes/dora-openarm", "nodes/dora-openarm-kinematics",
    "nodes/dora-openarm-smoother",
]
ORIGINAL = Path("OpenArmVisionGrasping/06_data_collection/dora-openarm-data-collection")


def install(repo, site, check_only):
    packages, = (repo / "runtime/site/lib").glob("python*/site-packages")
    for path in map(Path, PACKAGES):
        project = repo / "teaching" / path
        archived = site / "旧文件/原部署" / ORIGINAL / path
        if not (project / "src").is_dir():
            raise FileNotFoundError(project / "src")
        name = path.name.replace("-", "_")
        pointer, = packages.glob(f"__editable__.{name}-*.pth")
        dist_info = packages / (pointer.name[len("__editable__."):-len(".pth")] + ".dist-info")
        metadata = dist_info / "direct_url.json"
        record = dist_info / "RECORD"
        allowed = [site / ORIGINAL / path, archived, project]
        direct = json.loads(metadata.read_bytes())
        if (Path(pointer.read_text().strip()).parent not in allowed
                or direct["url"] not in {p.as_uri() for p in allowed}
                or direct.get("dir_info", {}).get("editable") is not True):
            raise ValueError(f"Unrecognized editable installation: {pointer}")
        direct["url"] = project.as_uri()
        payloads = {
            pointer: (str(project / "src") + "\n").encode(),
            metadata: json.dumps(direct, separators=(",", ":")).encode(),
        }
        rows = list(csv.reader(record.read_text().splitlines()))
        by_name = {row[0]: row for row in rows}
        for p, data in payloads.items():
            row = by_name[p.relative_to(packages).as_posix()]
            digest = base64.urlsafe_b64encode(hashlib.sha256(data).digest()).decode().rstrip("=")
            row[1:] = ["sha256=" + digest, str(len(data))]
        output = io.StringIO(newline="")
        ending = "\r\n" if b"\r\n" in record.read_bytes() else "\n"
        csv.writer(output, lineterminator=ending).writerows(rows)
        payloads[record] = output.getvalue().encode()
        for p, data in payloads.items():
            if p.read_bytes() == data:
                continue
            if check_only:
                raise ValueError(f"Editable installation needs updating: {p}")
            with tempfile.NamedTemporaryFile(dir=p.parent, delete=False) as tmp:
                tmp.write(data)
                os.fchmod(tmp.fileno(), p.stat().st_mode & 0o777)
            os.replace(tmp.name, p)
    print(f"{len(PACKAGES)} editable packages verified in {packages}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot-root", type=Path, default=Path.home() / "openarm_reproduce_20261017")
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    install(Path(__file__).resolve().parents[1], args.robot_root.resolve(strict=True), args.check)
