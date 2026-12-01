"""Saved RGB-D -> camera-frame surfaces -> gated collision proposal; offline."""
import os
for _name in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):
    os.environ[_name]='1'
import argparse,json,traceback
from pathlib import Path
import numpy as np
from depth_environment import observed_scene,reject_observed_collision
from encode_only import forbid_hardware_io
from observations import sha256


def analyze(capture, output):
    capture=Path(capture);output=Path(output);output.mkdir(parents=True,exist_ok=False)
    result=dict(passed=False,error=None,hardware_control=False,new_frames=0,new_inference_requests=0,
        actions_executed=0,supplied_target_position_used=False,robot_frame_registered=False,
        motion_clearance_qualified=False)
    try:
        with forbid_hardware_io() as attempts:
            meta=json.loads((capture/'summary.json').read_text());assert meta['passed'] and meta['camera_pipeline_stopped']
            samples=[]
            for item in meta['samples']:
                path=capture/item['file'];assert sha256(path)==item['sha256']
                with np.load(path,allow_pickle=False) as z:
                    points=z['points_xyz_depth_m'];mask=z['valid_depth_mask']
                    assert points.shape==(480,640,3) and mask.shape==(480,640)
                    # Spatial stride lowers CPU cost without inventing absent points.
                    p=points[::2,::2][mask[::2,::2]]
                    scene=observed_scene(p,receipt_ns=item['received_host_ns'],
                        camera_sha256=meta['serial_sha256'],frame_sha256=item['sha256'],
                        frame_id=meta['frame_id'],view_epoch=capture.name,
                        valid_fraction=item['bounded_valid_fraction'])
                    scene_path=output/('scene_'+path.stem+'.json')
                    with scene_path.open('x') as f:json.dump(scene,f,indent=2,allow_nan=False)
                    # Diagnostic depth visualization only: invalid depth stays
                    # black/unknown, never interpolated into free space.
                    import cv2
                    from analyze_p2_task_progress_20261028 import write_rgb_png
                    scaled=np.uint8(np.clip((z['points_xyz_depth_m'][:,:,2]-.2)/1.3,0,1)*255)
                    heat=cv2.cvtColor(cv2.applyColorMap(255-scaled,cv2.COLORMAP_TURBO),cv2.COLOR_BGR2RGB)
                    heat[~mask]=0
                    heat_path=output/('depth_'+path.stem+'.png');write_rgb_png(heat_path,heat)
                    gate=reject_observed_collision(scene,None,np.array([[[0,0,0],[.1,.1,.1]]]),now_ns=item['received_host_ns'])
                    assert not gate['passed'] and not gate['execution_eligible']
                    samples.append(dict(source=item['file'],source_sha256=item['sha256'],
                        observed_points=scene['observed_points'],occupied_voxels=len(scene['occupied_centers_camera_m']),
                        planes=scene['planes'],parallel_plane_separations=scene['parallel_plane_separations'],
                        scene_file=scene_path.name,scene_file_sha256=sha256(scene_path),scene_sha256=scene['scene_sha256'],
                        diagnostic_depth_image=heat_path.name,diagnostic_depth_image_sha256=sha256(heat_path),
                        registration_gate=gate))
            result.update(passed=True,capture_summary_sha256=sha256(capture/'summary.json'),
                samples=samples,hardware_io_attempts=attempts,
                next_required='Validated camera-to-arm registration; do not substitute factory depth-to-color extrinsics',
                source_sha256={p.name:sha256(p) for p in [Path(__file__),Path(__file__).with_name('depth_environment.py')]})
    except Exception as exc:result.update(error=repr(exc),traceback=traceback.format_exc())
    with (output/'summary.json').open('x') as f:json.dump(result,f,indent=2,allow_nan=False)
    print(json.dumps(result));return result


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--capture',required=True);parser.add_argument('--output',required=True)
    a=parser.parse_args();r=analyze(a.capture,a.output);raise SystemExit(0 if r['passed'] else 1)
