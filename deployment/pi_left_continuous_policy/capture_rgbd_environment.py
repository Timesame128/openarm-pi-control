"""Bounded D436 RGB/depth acquisition only; no robot or model I/O.

Preserve native depth and distortion/extrinsics. XYZ comes from SDK-calibrated
depth vertices, not from pretending the color image is an undistorted pinhole.
"""
import os
for _name in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ[_name] = '1'
import argparse
import hashlib
import json
from pathlib import Path
import sys
import time
import traceback
import numpy as np
from encode_only import forbid_hardware_io
from inspect_depth_device import SDK
from observations import sha256
from analyze_p2_task_progress_20261028 import write_rgb_png


def intrinsics(p):
    i = p.as_video_stream_profile().get_intrinsics()
    return dict(width=i.width, height=i.height, fx=i.fx, fy=i.fy, ppx=i.ppx, ppy=i.ppy,
                model=str(i.model), coeffs=list(i.coeffs))


def capture(output):
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    result=dict(passed=False,error=None,hardware_control=False,can_opened=False,
        inference_requests=0,actions_executed=0,firmware_or_options_changed=False,
        sdk_directory=str(SDK),samples=[],frames_received=0,
        timestamp_basis='host receipt and original device timestamps stored separately; no exposure/host-clock synchronization claim',
        frame_id='d436_depth_optical_frame',axes='x right, y down, z forward',
        robot_frame_registered=False,collision_qualified=False)
    pipeline=None;started=False
    try:
        with forbid_hardware_io() as attempts:
            sys.path.insert(0,str(SDK));import pyrealsense2 as rs
            ctx=rs.context();devices=list(ctx.query_devices())
            if len(devices)!=1 or 'D436' not in devices[0].get_info(rs.camera_info.name):
                raise ValueError('Expected exactly the existing D436')
            serial=devices[0].get_info(rs.camera_info.serial_number)
            pipeline=rs.pipeline(ctx);config=rs.config();config.enable_device(serial)
            config.enable_stream(rs.stream.depth,640,480,rs.format.z16,15)
            config.enable_stream(rs.stream.color,640,480,rs.format.rgb8,15)
            profile=pipeline.start(config);started=True
            depth_profile=profile.get_stream(rs.stream.depth);color_profile=profile.get_stream(rs.stream.color)
            ext=depth_profile.get_extrinsics_to(color_profile)
            scale=profile.get_device().first_depth_sensor().get_depth_scale()
            result.update(depth_scale_m_per_unit=scale,depth_intrinsics=intrinsics(depth_profile),
                color_intrinsics=intrinsics(color_profile),sdk_version='2.57.7.10387',
                serial_sha256=hashlib.sha256(serial.encode()).hexdigest(),
                depth_to_color_extrinsics=dict(rotation_column_major=list(ext.rotation),translation_m=list(ext.translation)),
                profiles=dict(depth='640x480 z16 15fps',color='640x480 rgb8 15fps'))
            # Keep the geometry processor permanently UNMAPPED. SDK texture
            # mapping includes occlusion invalidation and may zero vertices;
            # those texture decisions must never delete native geometry.
            geometry_cloud=rs.pointcloud();texture_cloud=rs.pointcloud();align=rs.align(rs.stream.color)
            result.update(geometry_is_unmapped_native_depth=True,geometry_and_texture_processors_separate=True,
                          warmup_before_first_save_s=1.5,maximum_acquisition_s=5.)
            began=time.monotonic();next_save=1.5;frame_times=[]
            while time.monotonic()-began<5.:
                frames=pipeline.wait_for_frames(1000);receipt=time.time_ns();mono=time.monotonic()
                depth=frames.get_depth_frame();color=frames.get_color_frame()
                if not depth or not color:continue
                result['frames_received']+=1;frame_times.append(mono)
                age=mono-began
                if age<next_save or len(result['samples'])>=3:continue
                aligned=align.process(frames).get_depth_frame()
                points=geometry_cloud.calculate(depth)
                vertices=np.asanyarray(points.get_vertices()).view(np.float32).reshape(480,640,3).copy()
                texture_cloud.map_to(color)
                # Texture coordinates must be calculated with the selected map.
                mapped_points=texture_cloud.calculate(depth)
                uv=np.asanyarray(mapped_points.get_texture_coordinates()).view(np.float32).reshape(480,640,2).copy()
                mapped_xyz=np.asanyarray(mapped_points.get_vertices()).view(np.float32).reshape(480,640,3)
                texture_valid=(mapped_xyz[:,:,2]>0)&np.isfinite(uv).all(axis=2)&(uv[:,:,0]>=0)&(uv[:,:,0]<1)&(uv[:,:,1]>=0)&(uv[:,:,1]<1)
                z=np.asanyarray(depth.get_data()).copy();rgb=np.asanyarray(color.get_data()).copy()
                valid=(z>0)&np.isfinite(vertices).all(axis=2)&(vertices[:,:,2]>.10)&(vertices[:,:,2]<2.)
                path=output/f'rgbd_{len(result["samples"])+1}.npz'
                with path.open('xb') as f:
                    np.savez_compressed(f,depth_z16=z,color_rgb=rgb,aligned_depth_z16=np.asanyarray(aligned.get_data()).copy(),
                        points_xyz_depth_m=vertices,texture_uv_color=uv,texture_valid_mask=texture_valid,valid_depth_mask=valid)
                image_path=path.with_suffix('.png');write_rgb_png(image_path,rgb)
                result['samples'].append(dict(file=path.name,sha256=sha256(path),image=image_path.name,image_sha256=sha256(image_path),
                    received_host_ns=receipt,depth_timestamp_ms=depth.get_timestamp(),color_timestamp_ms=color.get_timestamp(),
                    depth_timestamp_domain=str(depth.get_frame_timestamp_domain()),color_timestamp_domain=str(color.get_frame_timestamp_domain()),
                    depth_frame_number=depth.get_frame_number(),color_frame_number=color.get_frame_number(),
                    native_valid_fraction=float(np.mean(z>0)),bounded_valid_fraction=float(valid.mean()),
                    depth_range_m=[float(vertices[:,:,2][valid].min()),float(vertices[:,:,2][valid].max())] if valid.any() else None))
                next_save=age+1.
            result.update(passed=len(result['samples'])==3 and all(s['bounded_valid_fraction']>.1 for s in result['samples']),
                acquisition_elapsed_s=time.monotonic()-began,hardware_io_attempts=attempts,
                measured_received_fps=(len(frame_times)-1)/(frame_times[-1]-frame_times[0]) if len(frame_times)>1 else 0.)
    except Exception as exc:result.update(error=repr(exc),traceback=traceback.format_exc())
    finally:
        if started:
            try:pipeline.stop()
            except Exception as exc:result.update(passed=False,stop_error=repr(exc))
    result['camera_pipeline_stopped']=started and not result.get('stop_error')
    with (output/'summary.json').open('x') as f:json.dump(result,f,indent=2,allow_nan=False)
    print(json.dumps(result));return result


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--output',required=True)
    args=parser.parse_args();r=capture(args.output);raise SystemExit(0 if r['passed'] else 1)
