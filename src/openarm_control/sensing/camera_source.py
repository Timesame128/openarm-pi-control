"""真实双相机生产者：只读唯一所有者的反馈文件，绝不另开 CAN。"""
import json
from pathlib import Path
import sys
import threading
import time

import numpy as np

from openarm_control.sensing.observations import publish_snapshot
from openarm_control.policy.shadow_pipeline import stream_observations


class OwnerCameraSource:
    def __init__(self, *, root, geometry, feedback_file, directory, session, prompt,
                 stream_factory=None, encoder=None, clock_ns=time.time_ns,
                 feedback_reader=None,active_owner=False,allow_disabled_start=False,
                 source_mode='owner_frame_snapshot',record_main_video=False):
        self.root=Path(root);self.geometry=Path(geometry);self.feedback_file=Path(feedback_file)
        self.directory=Path(directory);self.session=session;self.prompt=prompt
        self.factory=stream_factory;self.encoder=encoder;self.clock=clock_ns
        self.streams={};self.sequence=0;self.last_source=-1
        self.feedback_reader=feedback_reader;self.active_owner=active_owner
        self.allow_disabled_start=allow_disabled_start;self.source_mode=source_mode
        self.record_main_video=record_main_video;self.video_recorder=None;self.video_summary=None

    def read_owner(self,*,starting=False):
        state=(self.feedback_reader() if self.feedback_reader is not None else json.loads(self.feedback_file.read_text()))
        if (state.get('owner')!='openarm_left_runtime' or state.get('interface')!='can1'
                or state.get('session')!=self.session):
            raise ValueError('Feedback is not from the expected sole CAN1 owner/session')
        timestamp=state.get('timestamp_ns');generation=state.get('generation')
        if (type(timestamp) is not int or not 0<=self.clock()-timestamp<=150_000_000
                or type(generation) is not int or generation<0):
            raise ValueError('Owner feedback expired or generation missing')
        raw=np.asarray(state.get('qpos_rad'),float)
        if raw.shape!=(8,) or not np.isfinite(raw).all():
            raise ValueError('Malformed owner joint state')
        if self.active_owner:
            disabled=starting and self.allow_disabled_start and state.get('phase')=='PREFLIGHT' and state.get('motor_status_codes')==[0]*8
            active=state.get('phase') in ('READY','RUNNING') and generation>=1 and state.get('motor_status_codes')==[1]*8
            if not (disabled or active):raise ValueError('Camera source requires the active owner, not a promoted readonly snapshot')
        return state,raw

    def start(self):
        # 先验证唯一所有者和新鲜反馈。没有所有者时不打开相机，更不会读取 CAN。
        self.read_owner(starting=True)
        if self.encoder is None:
            sys.path[:0]=[str(self.root/'pi_left_adapter_20261019'),
                          str(self.root/'pi_left_libero_contract_20261020')]
            from adapter import LeftArmModel
            from registered_calibration import RegisteredCalibration
            model=LeftArmModel(self.geometry.read_text());calibration=RegisteredCalibration()
            self.encoder=lambda raw:calibration.state(model,raw)[0]
        if self.factory is None:
            sys.path.insert(0,str(self.root/'ros2_multicam_20261019'))
            from camera_io import RGBStream, load_profiles, check_profile
            profiles=load_profiles()
            for view,template in profiles.items():
                candidates=[]
                for node in sorted(Path('/dev').glob('video[0-9]*')):
                    candidate=dict(template,device=str(node))
                    try:check_profile(candidate)
                    except (OSError,ValueError,RuntimeError):continue
                    stable=[p for p in Path('/dev/v4l/by-path').glob('*video-index0') if p.resolve()==node.resolve()]
                    if len(stable)==1:candidates.append(dict(template,device=str(stable[0])))
                if len(candidates)!=1:raise ValueError('Expected one matching camera: '+view)
                profiles[view]=candidates[0]
            def factory():
                if self.record_main_video:
                    from openarm_control.recording.video_recording import MainVideoRecorder,prepare_latest_video_directory
                    p=profiles['main']
                    self.video_recorder=MainVideoRecorder(prepare_latest_video_directory()/'main_video',
                        width=p['width'],height=p['height'],fps=p['fps'])
                for view,config in profiles.items():
                    sink=self.video_recorder.submit if view=='main' and self.video_recorder else None
                    self.streams[view]=RGBStream(view,config,self.directory,full_frame_sink=sink)
                return self.streams
            self.factory=factory
        self.directory.mkdir(parents=True,exist_ok=True)
        self.streams=self.factory()
        if set(self.streams)!={'main','left_wrist'}:
            raise ValueError('Expected main and left_wrist RGB streams')

    def publish_once(self):
        state,raw=self.read_owner()
        frames={view:stream.read() for view,stream in self.streams.items()}
        if any(frame is None for frame in frames.values()):return None
        stamps=[state['timestamp_ns'],frames['main'][0],frames['left_wrist'][0]]
        now=self.clock()
        if (any(type(t) is not int for t in stamps) or max(stamps)>now
                or now-min(stamps)>150_000_000):return None
        oldest=min(stamps)
        if oldest<=self.last_source:return None
        model_state=self.encoder(raw)
        self.sequence+=1
        obs=publish_snapshot(self.directory,session=self.session,sequence=self.sequence,
            generation=state['generation'],prompt=self.prompt,
            main_frame=frames['main'][:2],wrist_frame=frames['left_wrist'][:2],
            state_timestamp_ns=state['timestamp_ns'],model_state=model_state,raw_motor_rad=raw,
            created_ns=self.clock(),source_mode=self.source_mode)
        self.last_source=oldest
        return obs

    def close(self):
        errors=[]
        for stream in self.streams.values():
            try:stream.close()
            except Exception as exc:errors.append(repr(exc))
        if self.video_recorder is not None:
            try:self.video_summary=self.video_recorder.close()
            except Exception as exc:errors.append('Main video: '+repr(exc))
        if errors:raise RuntimeError('Camera close failure: '+str(errors))


def camera_shadow(*, manifest, geometry, feedback_file, session, prompt, endpoint,
                  output, duration_s, max_requests, diagnostic_max_age_ns,owner_fault=None):
    """单入口串起相机生产者和异步接入口；需要已有新鲜反馈发布者。"""
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    config=json.loads(Path(manifest).read_text())
    source=OwnerCameraSource(root=config['robot_root'],geometry=geometry,
        feedback_file=feedback_file,directory=output/'observations',session=session,prompt=prompt)
    errors=[];stop=threading.Event();thread=None;result=None
    try:
        source.start()
        def produce():
            try:
                while not stop.is_set():
                    if owner_fault is not None and owner_fault():raise RuntimeError(str(owner_fault()))
                    source.publish_once();stop.wait(.02)
            except Exception as exc:errors.append(repr(exc))
        thread=threading.Thread(target=produce,daemon=True);thread.start()
        result=stream_observations(manifest=manifest,observations=source.directory,
            session=session,endpoint=endpoint,output=output/'buffer',duration_s=duration_s,
            max_requests=max_requests,diagnostic_max_age_ns=diagnostic_max_age_ns,
            producer_fault=lambda:errors[0] if errors else None)
    except Exception as exc:
        result=dict(passed=False,error=repr(exc),hardware_control=False,
                    execution_eligible=False,actions_executed=0,can_opened=False)
    finally:
        stop.set()
        if thread:thread.join(timeout=2)
        try:source.close()
        except Exception as exc:errors.append(repr(exc))
    result.update(source='live_dual_rgb_plus_owner_feedback_file',source_errors=errors,
                  owner_feedback_file=str(feedback_file),producer_snapshots=source.sequence,
                  feedback_read_via_file_only=True,current_motor_status_read=False,
                  model_state_mapping='RegisteredCalibration diagnostic mapping; metric precision unverified',
                  camera_timestamp_provenance='host_time_after_cv2_read_not_hardware_exposure_timestamp',
                  camera_streams={view:stream.summary() for view,stream in source.streams.items() if hasattr(stream,'summary')})
    if errors or (thread is not None and thread.is_alive()):result['passed']=False
    with (output/'camera_summary.json').open('x',encoding='utf-8') as f:
        json.dump(result,f,ensure_ascii=False,indent=2)
    return result
