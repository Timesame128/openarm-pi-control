"""Training-only CLI. It never opens the separate validation NPZ or manifest."""
import os
for _name in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):os.environ[_name]='1'
import argparse,json,shutil
from pathlib import Path
import numpy as np
from encode_only import forbid_hardware_io
from observations import sha256
from registration_refinement import refine,PARAMETERS


def fit(dataset,output,hard_image_limit_px=None):
    data=Path(dataset);out=Path(output);out.mkdir(parents=True,exist_ok=False)
    manifest=json.loads((data/'training_manifest.json').read_text())
    assert sha256(data/'training.npz')==manifest['training_sha256']
    assert sha256(data/'visual_mesh.npz')==manifest['mesh_sha256']
    # Write the fixed experimental scope BEFORE calling the optimizer.
    declaration=dict(parameters=PARAMETERS,fit_regions=manifest['objective_regions'],
        never_read_files=['validation.npz','validation_manifest.json'],validation_standard_m=.01,
        initial_pose='ABC depth only',selection_rule='training_loss_only',physical_error_bound_inferred=False,
        hard_image_limit_px=hard_image_limit_px,hard_metric_limit_m=.008 if hard_image_limit_px is not None else None)
    with (out/'declaration.json').open('x') as f:json.dump(declaration,f,indent=2)
    with forbid_hardware_io() as attempts:
        training=dict(np.load(data/'training.npz'));mesh=np.load(data/'visual_mesh.npz')
        result=refine(training,mesh['triangles_base_m'],lambda row:print(json.dumps(row),flush=True),hard_image_limit_px=hard_image_limit_px)
        result.update(training_manifest_sha256=sha256(data/'training_manifest.json'),training_sha256=manifest['training_sha256'],
            mesh_sha256=manifest['mesh_sha256'],declaration_sha256=sha256(out/'declaration.json'),
            hardware_control=False,can_opened=False,camera_opened=False,inference_requests=0,hardware_io_attempts=attempts,
            validated=False,execution_eligible=False,position_uncertainty_bound_m=None,
            source_sha256={p.name:sha256(p) for p in [Path(__file__),Path(__file__).with_name('registration_refinement.py')]})
        snapshots=out/'sources';snapshots.mkdir()
        for name in result['source_sha256']:shutil.copyfile(Path(__file__).with_name(name),snapshots/name)
    with (out/'training_candidate.json').open('x') as f:json.dump(result,f,indent=2,allow_nan=False)
    print(json.dumps(dict(training_completed=True,validated=False,base_from_depth_camera=result['base_from_depth_camera'],
        parameter_limit_reached=result['parameter_limit_reached'],training_cost=result['training_cost'])))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--dataset',required=True);p.add_argument('--output',required=True);p.add_argument('--hard-image-limit-px',type=float)
    a=p.parse_args();fit(a.dataset,a.output,a.hard_image_limit_px)
