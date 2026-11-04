"""Add already recorded ABC metric anchors, without re-extracting any data."""
import argparse,json,shutil
from pathlib import Path
import numpy as np
from observations import sha256

p=argparse.ArgumentParser();p.add_argument('--dataset',required=True);p.add_argument('--output',required=True);a=p.parse_args()
src=Path(a.dataset);out=Path(a.output);out.mkdir(parents=True,exist_ok=False)
for name in ('visual_mesh.npz','validation.npz','validation_manifest.json'):shutil.copyfile(src/name,out/name)
manifest=json.loads((src/'training_manifest.json').read_text());values=dict(np.load(src/'training.npz'))
reference=Path(__file__).parent/'runs/p2b_registration_final_20261028_v4_mount_diagnosis/summary.json'
assert sha256(reference)==manifest['source_final_summary_sha256']
data=json.loads(reference.read_text());values['camera_abc_m']=np.array(data['corner_camera_m'])[:3]
with (out/'training.npz').open('xb') as f:np.savez_compressed(f,**values)
manifest.update(training_sha256=sha256(out/'training.npz'),parent_training_manifest_sha256=sha256(src/'training_manifest.json'),
    objective_regions=['housing_1','image_ABC','metric_ABC'],additional_source='existing ABC depth corners; D remains excluded',
    augmentation_source_sha256=sha256(__file__))
with (out/'training_manifest.json').open('x') as f:json.dump(manifest,f,indent=2)
print(json.dumps(dict(passed=True,no_new_extraction=True,hardware_control=False,added_measurements='ABC depth only')))
