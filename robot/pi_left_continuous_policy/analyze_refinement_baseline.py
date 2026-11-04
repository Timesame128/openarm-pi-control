"""Re-evaluate saved calibration against URDF-corrected visual surfaces.

No optimization and no hardware. Original measurements and old diagnostic
results remain intact; a visual-origin bug is not a camera pose correction.
"""
import os
for _name in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):os.environ[_name]='1'
import argparse,json
from pathlib import Path
import numpy as np
from audit_visual_surface_difference import exact_surface_distance
from encode_only import forbid_hardware_io
from observations import sha256


def run(dataset,output):
    data=Path(dataset);out=Path(output);out.mkdir(parents=True,exist_ok=False)
    train=json.loads((data/'training_manifest.json').read_text());vm=json.loads((data/'validation_manifest.json').read_text())
    assert sha256(data/'visual_mesh.npz')==train['mesh_sha256']
    assert sha256(data/'validation.npz')==vm['validation_sha256']
    mesh=np.load(data/'visual_mesh.npz');validation=np.load(data/'validation.npz')
    tri=mesh['triangles_base_m'];T=validation['nominal_base_from_depth'];results=[]
    with forbid_hardware_io() as attempts:
        for frame in range(1,4):
            for region in ('housing','wrist'):
                p=validation[f'{region}_{frame}'];q=p@T[:3,:3].T+T[:3,3]
                error=exact_surface_distance(q,tri)
                result=dict(frame=frame,region=region,points=len(p),median_m=float(np.median(error)),
                    p95_m=float(np.percentile(error,95)),maximum_m=float(error.max()),passed_p95_10mm=bool(np.percentile(error,95)<=.01))
                results.append(result);print(json.dumps(result),flush=True)
        report=dict(analysis_completed=True,pose_changed=False,URDF_visual_origin_applied=True,frames=results,
            visual_origin_matrices={x['link']:x['visual_origin_matrix'] for x in train['assets']},
            training_manifest_sha256=sha256(data/'training_manifest.json'),validation_manifest_sha256=sha256(data/'validation_manifest.json'),
            hardware_control=False,can_opened=False,camera_opened=False,inference_requests=0,
            hardware_io_attempts=attempts,source_sha256=sha256(__file__))
    with (out/'summary.json').open('x') as f:json.dump(report,f,indent=2,allow_nan=False)
    print(json.dumps(dict(analysis_completed=True,pose_changed=False,all_regions_below_10mm=all(r['passed_p95_10mm'] for r in results))))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--dataset',required=True);p.add_argument('--output',required=True);a=p.parse_args();run(a.dataset,a.output)
