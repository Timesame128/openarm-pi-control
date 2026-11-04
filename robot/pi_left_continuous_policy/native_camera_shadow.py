"""P0.4c唯一编排：查询进程→双相机/状态→真实冻结客户端→shadow缓冲。"""
import datetime
import json
from pathlib import Path
import uuid

from camera_source import camera_shadow
from readonly_publisher import ReadonlyOwnerProcess


def capture_probe(*,manifest,geometry,feedback_file,session,prompt,endpoint,output,
                  duration_s,max_requests,diagnostic_max_age_ns,owner_fault):
    """AutoDL关机时先验证新观测；明确记录零推理，不能冒充P0.4c完成。"""
    import time
    from camera_source import OwnerCameraSource
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    config=json.loads(Path(manifest).read_text())
    source=OwnerCameraSource(root=config['robot_root'],geometry=geometry,feedback_file=feedback_file,
        directory=output/'observations',session=session,prompt=prompt)
    result=dict(passed=False,mode='capture_only_preparation',new_inference_requests=0,
        hardware_control=False,execution_eligible=False,actions_executed=0,error=None)
    try:
        source.start();started=time.monotonic()
        while time.monotonic()-started<min(duration_s,5.):
            if owner_fault():raise RuntimeError(owner_fault())
            source.publish_once();time.sleep(.02)
        result.update(passed=source.sequence>=3,producer_snapshots=source.sequence)
    except Exception as exc:result['error']=repr(exc)
    finally:
        try:source.close()
        except Exception as exc:result['close_error']=repr(exc);result['passed']=False
        result['camera_streams']={v:s.summary() for v,s in source.streams.items() if hasattr(s,'summary')}
    result['camera_timestamp_provenance']='host_time_after_cv2_read_not_hardware_exposure_timestamp'
    with (output/'camera_summary.json').open('x',encoding='utf-8') as f:json.dump(result,f,ensure_ascii=False,indent=2)
    return result


def native_camera_shadow(*,manifest,geometry,prompt,endpoint,output,duration_s=12.,
                         max_requests=5,diagnostic_max_age_ns=600_000_000,
                         owner_factory=ReadonlyOwnerProcess,camera_runner=camera_shadow,capture_only=False):
    if not 1<=duration_s<=30 or not 1<=max_requests<=20:raise ValueError('Bounded read-only online run required')
    if not 50_000_000<=diagnostic_max_age_ns<=2_000_000_000:raise ValueError('Explicit diagnostic age limit required')
    output=Path(output).resolve();output.mkdir(parents=True,exist_ok=False)
    session='native_camera_shadow_'+uuid.uuid4().hex
    result=dict(schema='pi05_p0_4c_live_shadow_v1',passed=False,session=session,
        recorded_at_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
        hardware_control=False,execution_eligible=False,actions_executed=0,
        control_frames_transmitted=0,right_arm_read=False,right_arm_commanded=False,
        error=None,close_errors=[])
    owner=owner_factory(manifest,output/'owner',session)
    try:
        ready=owner.start()
        result['camera_pipeline']=(capture_probe if capture_only else camera_runner)(manifest=manifest,geometry=geometry,
            feedback_file=ready['feedback_file'],session=session,prompt=prompt,endpoint=endpoint,
            output=output/'pipeline',duration_s=duration_s,max_requests=max_requests,
            diagnostic_max_age_ns=diagnostic_max_age_ns,owner_fault=owner.fault)
    except Exception as exc:result['error']=repr(exc)
    finally:
        try:result['query_owner']=owner.close()
        except Exception as exc:result['close_errors'].append(repr(exc))
    query=result.get('query_owner',{});camera=result.get('camera_pipeline',{})
    result['can_opened']=query.get('can_opened',False)
    result['control_frames_transmitted']=query.get('control_frames_transmitted',0)
    result['passed']=bool(not result['error'] and not result['close_errors'] and query.get('passed') and camera.get('passed'))
    result['scope']=('capture_only_preparation_no_policy_inference' if capture_only else
        'fresh_observation_real_policy_and_rolling_shadow_only_no_actuation_or_grasp_qualification')
    with (output/'summary.json').open('x',encoding='utf-8') as f:json.dump(result,f,ensure_ascii=False,indent=2,allow_nan=False)
    return result
