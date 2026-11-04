"""Independent audit of saved native SDK XYZ, voxelization and refusal gate."""
import os
for _name in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):os.environ[_name]='1'
import argparse,json,sys,traceback
from pathlib import Path
import numpy as np
from encode_only import forbid_hardware_io
from observations import sha256
from inspect_depth_device import SDK
from depth_environment import verify_scene


def audit(capture, analysis, output):
    capture=Path(capture);analysis=Path(analysis);output=Path(output);output.mkdir(parents=True,exist_ok=False)
    result=dict(passed=False,error=None,hardware_control=False,can_opened=False,
        camera_stream_started=False,new_inference_requests=0,actions_executed=0,
        robot_frame_registered=False,motion_clearance_qualified=False)
    try:
        with forbid_hardware_io() as attempts:
            meta=json.loads((capture/'summary.json').read_text());report=json.loads((analysis/'summary.json').read_text())
            assert meta['passed'] and meta['camera_pipeline_stopped'] and report['passed']
            assert sha256(capture/'summary.json')==report['capture_summary_sha256']
            for name,h in report['source_sha256'].items():assert sha256(Path(__file__).parent/name)==h
            sys.path.insert(0,str(SDK));import pyrealsense2 as rs
            inp=meta['depth_intrinsics'];intr=rs.intrinsics()
            for key in ('width','height','fx','fy','ppx','ppy'):setattr(intr,key,inp[key])
            intr.coeffs=inp['coeffs'];intr.model=rs.distortion.brown_conrady
            checks=[];maximum_sdk_error=0.;maximum_z_error=0.;maximum_valid_z_error=0.
            for item,r in zip(meta['samples'],report['samples']):
                path=capture/item['file'];assert sha256(path)==item['sha256']==r['source_sha256']
                scene_path=analysis/r['scene_file'];assert sha256(scene_path)==r['scene_file_sha256']
                scene=json.loads(scene_path.read_text());verify_scene(scene)
                assert scene['scene_sha256']==r['scene_sha256'] and scene['camera_robot_transform'] is None
                assert not scene['free_space_certified'] and scene['unseen_and_missing_depth_are_unknown']
                assert scene['object_target_xyz'] is None and not scene['supplied_bottle_position_used']
                assert r['registration_gate']['reason']=='Verified camera-to-arm registration unavailable'
                assert not r['registration_gate']['passed'] and not r['registration_gate']['execution_eligible']
                assert sha256(analysis/r['diagnostic_depth_image'])==r['diagnostic_depth_image_sha256']
                with np.load(path,allow_pickle=False) as z:
                    xyz=z['points_xyz_depth_m'];raw=z['depth_z16'];mask=z['valid_depth_mask']
                    expected=(raw>0)&np.isfinite(xyz).all(axis=2)&(xyz[:,:,2]>.1)&(xyz[:,:,2]<2.)
                    np.testing.assert_array_equal(mask,expected)
                    maximum_z_error=max(maximum_z_error,float(np.max(abs(xyz[:,:,2]-raw*meta['depth_scale_m_per_unit']))))
                    maximum_valid_z_error=max(maximum_valid_z_error,float(np.max(abs(xyz[:,:,2][mask]-raw[mask]*meta['depth_scale_m_per_unit']))))
                    if meta.get('geometry_is_unmapped_native_depth'):
                        # Native SDK performs float32 depth-unit multiplication.
                        # Check its exact arithmetic over ALL pixels, including
                        # far outliers; keep the absolute threshold on bounded
                        # points used by the environment calculation.
                        np.testing.assert_array_equal(xyz[:,:,2],raw.astype(np.float32)*np.float32(meta['depth_scale_m_per_unit']))
                    indices=np.argwhere(mask)
                    for y,x in indices[np.linspace(0,len(indices)-1,1000,dtype=int)]:
                        expected_xyz=rs.rs2_deproject_pixel_to_point(intr,[float(x),float(y)],float(raw[y,x]*meta['depth_scale_m_per_unit']))
                        maximum_sdk_error=max(maximum_sdk_error,float(np.max(abs(xyz[y,x]-expected_xyz))))
                    p=xyz[::2,::2][mask[::2,::2]].astype(float)
                    keys=np.unique(np.floor(p/.01).astype(np.int64),axis=0)
                    np.testing.assert_allclose((keys+.5)*.01,scene['occupied_centers_camera_m'],atol=1e-14,rtol=0)
                    for plane in scene['planes']:
                        n=np.asarray(plane['normal_camera']);assert abs(np.linalg.norm(n)-1)<1e-10
                        distances=np.abs(p@n+plane['offset_m'])
                        assert np.sum(distances<=.006)>=plane['observed_inliers']
                    checks.append(dict(file=item['file'],xyz_points=len(indices),observed_voxels=len(keys),
                        planes=len(scene['planes']),missing_depth_pixels=int(np.sum(raw==0)),
                        unknown_not_marked_free=True))
            result.update(maximum_SDK_deprojection_error_m=maximum_sdk_error,
                maximum_raw_depth_Z_error_m=maximum_z_error,maximum_bounded_valid_Z_error_m=maximum_valid_z_error)
            assert meta.get('geometry_is_unmapped_native_depth') and meta.get('geometry_and_texture_processors_separate')
            assert maximum_sdk_error<5e-7 and maximum_valid_z_error<5e-7
            result.update(passed=True,native_depth_to_XYZ_checks=3000,maximum_SDK_deprojection_error_m=maximum_sdk_error,
                maximum_raw_depth_Z_error_m=maximum_z_error,samples=checks,
                capture_summary_sha256=sha256(capture/'summary.json'),analysis_summary_sha256=sha256(analysis/'summary.json'),
                missing_registration_refused_on_all_samples=True,hardware_io_attempts=attempts,
                auditor_sha256=sha256(__file__),
                limitation='Camera-frame observation/negative collision adapter only. Full camera-to-robot pose and free-space coverage remain unqualified.')
    except Exception as exc:result.update(error=repr(exc),traceback=traceback.format_exc())
    with (output/'summary.json').open('x') as f:json.dump(result,f,indent=2)
    print(json.dumps(result));return result


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--capture',required=True);parser.add_argument('--analysis',required=True);parser.add_argument('--output',required=True)
    a=parser.parse_args();r=audit(a.capture,a.analysis,a.output);raise SystemExit(0 if r['passed'] else 1)
