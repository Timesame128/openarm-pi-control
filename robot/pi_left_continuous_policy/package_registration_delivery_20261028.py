"""New immutable archive of step16 sources/docs/evidence; no device access."""
import hashlib,json
from pathlib import Path
import zipfile
root=Path(__file__).resolve().parent;workspace=root.parent
audit=json.loads((root/'evidence/registration_final_audit_20261028.json').read_text())
files=[root/name for name in audit['source_snapshots_sha256']]
files += [root/name for name in ('audit_visual_surface_difference.py','depth_environment.py','README.md',
    'CAMERA_REGISTRATION_REVIEW_20261028.md','DEPTH_ENVIRONMENT_REVIEW_20261028.md',
    'verify_p2_local_artifacts_20261028.py','baseline_manifest.json')]
files += [workspace/'PI05_START_HERE.md',workspace/'docs/pi05/NEXT_STEPS.md',workspace/'docs/pi05/FILE_INDEX.md']
files += sorted((root/'evidence').glob('registration_final*'))
files += [root/'evidence/registration_visual_surface_audit_20261028.json',
          root/'evidence/registration_nominal_NOT_RELEASED_20261028.json',
          root/'evidence/step_16_camera_registration_20261028.json']
archive=root/'registration_delivery_20261028_v1.zip'
with zipfile.ZipFile(archive,'x',compression=zipfile.ZIP_DEFLATED) as z:
    for p in dict.fromkeys(files):z.write(p,p.relative_to(workspace).as_posix())
print(json.dumps(dict(passed=True,file=str(archive),files=len(set(files)),sha256=hashlib.sha256(archive.read_bytes()).hexdigest(),
    registration_validated=False,hardware_control=False)))
