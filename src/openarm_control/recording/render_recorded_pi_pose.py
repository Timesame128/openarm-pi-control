"""MuJoCo pose playback of recorded native pi targets, references and encoders.

Reads an existing run only. No CAN owner, camera capture or inference request.
"""
import argparse
import hashlib
import json
from pathlib import Path
import zipfile

import cv2
import mujoco
import numpy as np

from openarm_control.runtime.bundle import load_scoped_bundle


def text(im, value, xy, size=.62, color=(235, 240, 248)):
    cv2.putText(im, value, xy, cv2.FONT_HERSHEY_SIMPLEX, size, color, 1, cv2.LINE_AA)


def extra_geom(scene, kind, size, position, color):
    if scene.ngeom >= scene.maxgeom:
        raise ValueError('Playback scene capacity')
    geom = scene.geoms[scene.ngeom]
    mujoco.mjv_initGeom(geom, kind, np.asarray(size, float), np.asarray(position, float),
                       np.eye(3).ravel(), np.asarray(color, np.float32))
    scene.ngeom += 1
    return geom


def line(scene, a, b, color, width=.002, arrow=False):
    if np.linalg.norm(np.asarray(b)-a) < 1e-8:
        return
    kind = mujoco.mjtGeom.mjGEOM_ARROW if arrow else mujoco.mjtGeom.mjGEOM_CAPSULE
    geom = extra_geom(scene, kind, [width, width, width], a, color)
    mujoco.mjv_connector(geom, kind, width, np.asarray(a), np.asarray(b))


def observation_views(args):
    """Same saved RGB/encoder snapshot in real, front and side views."""
    prep = json.loads((args.run/'preparation/preparation.json').read_text())
    root = Path(prep['manifest']).parent
    bundle = load_scoped_bundle(root/'baseline_manifest.json', prep['p1_review'])
    g = bundle['g']; reg = bundle['registration']
    directory = args.run/'hardware/pipeline/observations'
    entries = []
    for path in sorted(directory.glob('observation_*.json'),
                       key=lambda p: int(p.stem.rsplit('_', 1)[1])):
        meta = json.loads(path.read_text())
        source = directory/meta['input_file']
        if hashlib.sha256(source.read_bytes()).hexdigest() != meta['payload_sha256']:
            raise ValueError('Saved observation identity differs')
        with np.load(source, allow_pickle=False) as n:
            entries.append(dict(sequence=meta['sequence'],
                stamp=meta['source_timestamps_ns'][1],
                state_stamp=meta['source_timestamps_ns'][0],
                q=n['raw_motor_rad'].copy(), rgb=n['main_rgb'].copy()))
    if len(entries) < 2:
        raise ValueError('Need saved paired camera and encoder observations')
    first = entries[0]['stamp']
    times = np.array([(x['stamp']-first)/1e9 for x in entries])
    if np.any(np.diff(times) <= 0):
        raise ValueError('Recorded camera time did not increase')
    g.m.vis.headlight.ambient[:] = [.5]*3
    g.m.vis.headlight.diffuse[:] = [.9]*3
    g.m.vis.global_.fovy = 18.
    for i in range(g.m.ngeom):
        body = mujoco.mj_id2name(g.m, mujoco.mjtObj.mjOBJ_BODY,
                                 int(g.m.geom_bodyid[i])) or ''
        if 'left' in body: g.m.geom_rgba[i] = [.34, .62, .88, 1.]
        if i in [21, 22]: g.m.geom_group[i] = 5
    option = mujoco.MjvOption(); option.geomgroup[5] = False
    cameras = []
    for azimuth, elevation in [(180, -28), (-90, -8)]:
        camera = mujoco.MjvCamera(); mujoco.mjv_defaultCamera(camera)
        camera.lookat[:] = [.065, .12, -.285]
        camera.distance = 2.65; camera.azimuth = azimuth; camera.elevation = elevation
        cameras.append(camera)
    renderer = mujoco.Renderer(g.m, height=480, width=640)
    writer = cv2.VideoWriter(str(args.output/'camera_encoder_views.mp4'),
        cv2.VideoWriter_fourcc(*'mp4v'), args.fps, (1920, 660))
    if not writer.isOpened(): raise RuntimeError('Video writer unavailable')
    count = int(np.ceil(times[-1]*args.fps))+1
    loaded = []; frames = []
    with zipfile.ZipFile(args.output/'frames.zip', 'x', compression=zipfile.ZIP_STORED) as archive:
        for number, t in enumerate(np.linspace(0., times[-1], count)):
            index = max(0, min(len(entries)-1, int(np.searchsorted(times, t, side='right')-1)))
            item = entries[index]; q = item['q']; model_q = reg.model_q(q[:7])
            g.set_q(model_q, q[7]); loaded.append(g.d.qpos[:7].copy())
            # Main RGB is 640x480 letterboxed into 224x224 by the recorded source.
            rgb = item['rgb']; pad = (rgb.shape[0]-round(rgb.shape[1]*480/640))//2
            image = cv2.resize(rgb[pad:rgb.shape[0]-pad], (640,480), interpolation=cv2.INTER_LINEAR)
            views = [image]
            for camera in cameras:
                renderer.update_scene(g.d, camera=camera, scene_option=option)
                views.append(renderer.render().copy())
            canvas = np.full((660,1920,3), [16,23,36], np.uint8)
            canvas[72:552] = np.hstack(views)
            text(canvas, 'Same recorded camera / encoder samples', (24,28), .8)
            text(canvas, f'{t:05.2f} / {times[-1]:.2f} s   sequence {item["sequence"]}', (1460,28), .65)
            for x, label in [(24,'REAL MAIN CAMERA'),(664,'ENCODERS: FRONT VIEW'),(1304,'SAME ENCODERS: SIDE VIEW')]:
                text(canvas, label, (x,60), .67)
            dq = np.rad2deg(q[:7]-entries[0]['q'][:7])
            text(canvas, 'Joint delta (deg): '+ '   '.join(f'J{i+1} {v:+.2f}' for i,v in enumerate(dq)), (24,589), .66)
            text(canvas, 'Two MuJoCo views use identical recorded joint angles. Camera views are illustrative, not image-registered.', (24,622), .58)
            text(canvas, 'Saved RGB: 224px source | no new camera capture, inference, or motor commands', (24,648), .52, (160,178,202))
            ok, encoded = cv2.imencode('.png', canvas[:,:,::-1])
            if not ok: raise RuntimeError('Frame encoding failed')
            archive.writestr(f'{number:04d}.png', encoded.tobytes())
            writer.write(canvas[:,:,::-1]); frames.append(dict(time_s=float(t),sequence=item['sequence'],q_rad=q[:7].tolist()))
            if number in [0, count-1]: (args.output/f'keyframe_{number:04d}.png').write_bytes(encoded.tobytes())
    writer.release(); renderer.close()
    actual = np.array([x['q'][:7] for x in entries]); selected = np.array([x['q_rad'] for x in frames])
    error = float(np.max(np.abs(np.array(loaded)-selected)))
    if error > 1e-12: raise ValueError('Rendered encoder angle differs from source')
    report = dict(schema='pi05_same_snapshot_motion_views_v1',source_run=str(args.run),
        saved_observations=len(entries),duration_s=float(times[-1]),frames=count,fps=args.fps,
        hardware_control=False,new_control_frames=0,new_inference_requests=0,new_camera_capture=False,
        max_camera_state_difference_ms=max(abs(x['stamp']-x['state_stamp']) for x in entries)/1e6,
        max_render_joint_difference_rad=error,source_range_deg=np.rad2deg(np.ptp(actual,axis=0)).tolist(),
        rendered_range_deg=np.rad2deg(np.ptp(selected,axis=0)).tolist(),front_azimuth_deg=180,side_azimuth_deg=-90,
        camera_extrinsics_fitted=False)
    (args.output/'summary.json').write_text(json.dumps(report,indent=2))
    (args.output/'frames.json').write_text(json.dumps(frames,separators=(',',':')))
    print(json.dumps(report),flush=True)


def recorded_main_video(args):
    """Align full-resolution camera frames with recorded pi/positioning references."""
    preparation=getattr(args,'preparation',None) or args.run/'preparation/preparation.json'
    runtime=getattr(args,'runtime',None) or args.run/'hardware'
    prep=json.loads(preparation.read_text())
    root=Path(prep['manifest']).parent
    bundle=load_scoped_bundle(root/'baseline_manifest.json',prep['p1_review'])
    g=bundle['g'];reg=bundle['registration']
    recording=args.run/'hardware/pipeline/main_video'
    runtime_summary=runtime/'summary.json'
    if runtime_summary.exists():
        current=json.loads(runtime_summary.read_text()).get('pipeline',{}).get('main_video') or {}
        if current.get('video'):recording=Path(current['video']).parent
    video=json.loads((recording/'summary.json').read_text())
    timeline=[json.loads(s) for s in (recording/'frames.jsonl').read_text().splitlines()]
    refs=[];target=None
    for event_line in (runtime/'runtime_events.jsonl').open():
        event=json.loads(event_line);v=event['data'];e=v.get('encoded');sample=v.get('sample')
        if event['kind']!='dispatch_prepared' or not e or not sample:continue
        proposal=sample.get('reference_proposal') or {}
        if 'base_tcp_target' in proposal:target=proposal['base_tcp_target']
        reason=sample.get('local_reason')
        stage=('RETURN' if reason=='scoped_current_start_return' else
               'POSITIONING' if reason=='bottle_return_to_contact_pose' else
               'PI / HOLD' if target is not None else 'START / PRESHAPE')
        refs.append(dict(stamp=sample['sampled_ns'],q=e['sampled_reference_raw'],
            target=target,stage=stage,source=e['reference_source_kind'],
            sequence=e.get('sequence'),row=e.get('row')))
    if not refs:raise ValueError('No recorded runtime references')
    if len(timeline)!=video['frames']:raise ValueError('Recorded video timestamp count differs')
    g.m.vis.headlight.ambient[:]=[.5]*3;g.m.vis.headlight.diffuse[:]=[.9]*3
    for i in range(g.m.ngeom):
        body=mujoco.mj_id2name(g.m,mujoco.mjtObj.mjOBJ_BODY,int(g.m.geom_bodyid[i])) or ''
        if 'left' in body:g.m.geom_rgba[i]=[.34,.62,.88,1.]
        if i in [21,22]:g.m.geom_group[i]=5
    option=mujoco.MjvOption();option.geomgroup[5]=False
    camera=mujoco.MjvCamera();mujoco.mjv_defaultCamera(camera)
    camera.lookat[:]=[.065,.12,-.285];camera.distance=1.15
    camera.azimuth=180;camera.elevation=-28
    renderer=mujoco.Renderer(g.m,height=480,width=640)
    fourcc=cv2.VideoWriter_fourcc(*'mp4v');fps=video['fps']
    writers=[cv2.VideoWriter(str(args.output/name),fourcc,fps,size) for name,size in
        [('realsense_aligned.mp4',(640,480)),('mujoco_reference.mp4',(640,480)),
         ('synchronized_comparison.mp4',(1280,600))]]
    if not all(w.isOpened() for w in writers):raise RuntimeError('Comparison video encoder unavailable')
    cap=cv2.VideoCapture(str(recording/'realsense_main.mp4'))
    index=0;written=0;decoded=0;max_age=0.;stages={};first_stamp=None;last_stamp=None
    for name in ('summary.json','first.png','first_pi.png'):
        (args.output/name).unlink(missing_ok=True)
    with (args.output/'paired_frames.jsonl').open('w') as pairs:
        for item in timeline:
            ok,bgr=cap.read()
            if not ok:raise ValueError('Main camera video ended before its timestamp index')
            decoded+=1;stamp=item['timestamp_ns']
            if stamp<refs[0]['stamp'] or stamp>refs[-1]['stamp']:continue
            while index+1<len(refs) and refs[index+1]['stamp']<=stamp:index+=1
            ref=refs[index];q=np.asarray(ref['q']);g.set_q(reg.model_q(q[:7]),q[7])
            if args.pi_only and ref['stage']!='PI / HOLD':continue
            renderer.update_scene(g.d,camera=camera,scene_option=option)
            if ref['target'] is not None and ref['stage']=='PI / HOLD':
                goal=np.asarray(ref['target']);tcp=g.model.fk(reg.model_q(q[:7]))[:3,3]
                extra_geom(renderer.scene,mujoco.mjtGeom.mjGEOM_SPHERE,[.007]*3,
                    goal[:3,3],[1.,.8,.1,1.])
                line(renderer.scene,tcp,goal[:3,3],[1.,.8,.1,1.],width=.002,arrow=True)
            model=renderer.render().copy()
            if bgr.shape[:2]!=(480,640):raise ValueError('Expected original RealSense640x480')
            if first_stamp is None:first_stamp=stamp
            last_stamp=stamp;t=(stamp-first_stamp)/1e9
            canvas=np.full((600,1280,3),[16,23,36],np.uint8)
            canvas[60:540]=np.hstack([cv2.cvtColor(bgr,cv2.COLOR_BGR2RGB),model])
            text(canvas,'REALSENSE MAIN | original recording',(20,28),.68)
            text(canvas,'MUJOCO | recorded pi / positioning reference',(660,28),.61)
            text(canvas,f'{t:.2f} s   {ref["stage"]}   sequence {ref["sequence"]}',(20,568),.59)
            text(canvas,'Same camera-frame timeline | yellow: latest pi target | model camera is illustrative',(20,592),.49)
            writers[0].write(bgr);writers[1].write(cv2.cvtColor(model,cv2.COLOR_RGB2BGR))
            writers[2].write(cv2.cvtColor(canvas,cv2.COLOR_RGB2BGR))
            age=(stamp-ref['stamp'])/1e6;max_age=max(max_age,age)
            pairs.write(json.dumps(dict(frame=written,camera_frame=item['frame'],timestamp_ns=stamp,
                reference_timestamp_ns=ref['stamp'],reference_age_ms=age,stage=ref['stage'],
                source=ref['source'],sequence=ref['sequence'],row=ref['row']))+'\n')
            if written in [0]:(args.output/'first.png').write_bytes(cv2.imencode('.png',canvas[:,:,::-1])[1].tobytes())
            if ref['source']=='action_shadow' and stages.get('PI_FRAME',0)==0:
                (args.output/'first_pi.png').write_bytes(cv2.imencode('.png',canvas[:,:,::-1])[1].tobytes())
            if ref['source']=='action_shadow':stages['PI_FRAME']=stages.get('PI_FRAME',0)+1
            stages[ref['stage']]=stages.get(ref['stage'],0)+1;written+=1
            if written%300==0:print(json.dumps(dict(rendered_frames=written,time_s=t)),flush=True)
    cap.release()
    for writer in writers:writer.release()
    renderer.close()
    report=dict(schema='pi05_full_realsense_reference_videos_v1',source_run=str(args.run),
        source_video=str(recording/'realsense_main.mp4'),source_frames=decoded,paired_frames=written,
        fps=fps,width=640,height=480,first_timestamp_ns=first_stamp,last_timestamp_ns=last_stamp,
        span_s=(last_stamp-first_stamp)/1e9 if written else 0.,max_reference_age_ms=max_age,
        stages=stages,pi_only=args.pi_only,recording_passed=video['passed'],recording_dropped_frames=video['dropped'],
        reference_sampling='preceding recorded reference, no angular scale or interpolation',
        camera_extrinsics_fitted=False,dynamics_integration=False,hardware_control=False,
        new_control_frames=0,new_inference_requests=0)
    if not written:raise ValueError('No camera frame overlaps runtime references')
    (args.output/'summary.json').write_text(json.dumps(report,indent=2))
    print(json.dumps(report),flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--run', required=True, type=Path)
    ap.add_argument('--output', type=Path)
    ap.add_argument('--runtime',type=Path,help='真实运行日志目录，默认run/hardware')
    ap.add_argument('--preparation',type=Path,help='本轮准备文件，默认run/preparation/preparation.json')
    ap.add_argument('--fps', default=10, type=int)
    ap.add_argument('--observation-views', action='store_true')
    ap.add_argument('--recorded-main-video', action='store_true')
    ap.add_argument('--pi-only', action='store_true',help='连续录像对照只输出π阶段')
    args = ap.parse_args()
    if args.output is None:
        if not args.recorded_main_video:ap.error('--output is required for legacy playback')
        from openarm_control.recording.video_recording import latest_video_directory
        args.output=latest_video_directory()
    args.output.mkdir(parents=True, exist_ok=args.recorded_main_video)
    if args.recorded_main_video:
        recorded_main_video(args)
        return
    if args.observation_views:
        observation_views(args)
        return
    prep = json.loads((args.run/'preparation/preparation.json').read_text())
    root = Path(prep['manifest']).parent
    bundle = load_scoped_bundle(root/'baseline_manifest.json', prep['p1_review'])
    g = bundle['g']
    reg = bundle['registration']
    samples = []
    target = None
    for value in (args.run/'hardware/runtime_events.jsonl').open():
        event = json.loads(value)
        data = event['data']
        if event['kind'] != 'dispatch_prepared' or not data.get('encoded'):
            continue
        e = data['encoded']
        sample = data.get('sample') or {}
        proposal = sample.get('reference_proposal') or {}
        if e['reference_source_kind'] == 'action_shadow':
            target = np.asarray(proposal['base_tcp_target'])
        if target is None:
            continue
        samples.append(dict(age=e['age_s'],reference=e['sampled_reference_raw'],
            actual=data['feedback']['qpos_rad'],target=target.tolist(),
            source=e['reference_source_kind'],sequence=e.get('sequence'),row=e.get('row'),
            action=proposal.get('original_action'),
            twist_projection=proposal.get('task_twist_projection_fraction')))
    if not samples:
        raise ValueError('No recorded pi reference samples')
    start = samples[0]['age']
    for sample in samples:
        sample['time_s'] = sample['age']-start
    duration = samples[-1]['time_s']
    stamps = np.asarray([x['time_s'] for x in samples])
    fk = lambda q: g.model.fk(reg.model_q(np.asarray(q[:7])))
    initial = fk(samples[0]['actual'])[:3, 3]

    # Display measured object dimensions instead of collision inflation. XY
    # remains the saved scene estimate; the task's known table height is used.
    support = prep['task_configuration']['policy_surface_height_m']
    mujoco.mj_forward(g.m, g.d)
    table = next(i for i in range(g.m.ngeom)
                 if mujoco.mj_id2name(g.m, mujoco.mjtObj.mjOBJ_GEOM, i) == 'workspace_table_plane')
    table_z = float(g.m.geom_pos[table, 2])
    for i in range(g.m.ngeom):
        name = mujoco.mj_id2name(g.m, mujoco.mjtObj.mjOBJ_GEOM, i) or ''
        body = mujoco.mj_id2name(g.m, mujoco.mjtObj.mjOBJ_BODY, int(g.m.geom_bodyid[i])) or ''
        if 'left' in body:
            g.m.geom_rgba[i] = [.34, .62, .88, 1.]
        if name == 'task_raised_platform':
            mesh = int(g.m.geom_dataid[i])
            begin = int(g.m.mesh_vertadr[mesh])
            count = int(g.m.mesh_vertnum[mesh])
            vertices = g.m.mesh_vert[begin:begin+count] @ g.d.geom_xmat[i].reshape(3,3).T
            half = np.ptp(vertices, axis=0)/2
            platform_position = g.d.geom_xpos[i].copy()
            platform_position[2] = table_z+support/2
            platform_size = [half[0]-g.task_scene_config['horizontal_inflation_m'], half[1], support/2]
            g.m.geom_group[i] = 5
        if i == g.task_bottle_geom:
            bottle_position = g.d.geom_xpos[i].copy()
            bottle_position[2] = table_z+support+.1
            g.m.geom_group[i] = 5
    if abs(bottle_position[2]-.1-(platform_position[2]+platform_size[2])) > 1e-10:
        raise ValueError('Displayed bottle bottom differs from displayed wood surface')
    g.m.vis.headlight.ambient[:] = [.5]*3
    g.m.vis.headlight.diffuse[:] = [.9]*3
    g.m.vis.global_.fovy = 18.
    camera = mujoco.MjvCamera()
    mujoco.mjv_defaultCamera(camera)
    camera.lookat[:] = [.065, .12, -.285]
    camera.distance = 2.65
    camera.azimuth = -90
    camera.elevation = -8
    renderer = mujoco.Renderer(g.m, height=480, width=640)
    option = mujoco.MjvOption()
    option.flags[mujoco.mjtVisFlag.mjVIS_TRANSPARENT] = False
    option.geomgroup[5] = False
    zip_path = args.output/'frames.zip'
    writer = cv2.VideoWriter(str(args.output/'pi_pose_replay.mp4'),
                             cv2.VideoWriter_fourcc(*'mp4v'), args.fps, (1280, 680))
    if not writer.isOpened():
        raise RuntimeError('Video writer unavailable')
    frame_count = int(np.ceil(duration*args.fps))+1
    frame_times = np.linspace(0., duration, frame_count)
    paths = [[], []]
    with zipfile.ZipFile(zip_path, 'x', compression=zipfile.ZIP_STORED) as archive:
        for number, t in enumerate(frame_times):
            index = min(len(samples)-1, max(0, int(np.searchsorted(stamps, t, side='right')-1)))
            data = samples[index]
            target = np.asarray(data['target'])
            panels = []
            for panel, key in enumerate(['reference', 'actual']):
                q = data[key]
                g.set_q(np.asarray(q[:7]), q[7])
                renderer.update_scene(g.d, camera=camera, scene_option=option)
                scene = renderer.scene
                # The frozen geometry updater caches static mesh rotations.
                # Draw uninflated display primitives in world coordinates.
                extra_geom(scene, mujoco.mjtGeom.mjGEOM_BOX, platform_size,
                           platform_position, [.57, .38, .19, 1.])
                extra_geom(scene, mujoco.mjtGeom.mjGEOM_CYLINDER, [.0325, .1, 0.],
                           bottle_position, [.86, .10, .12, 1.])
                tcp = fk(q)[:3, 3]
                paths[panel].append(tcp.copy())
                extra_geom(scene, mujoco.mjtGeom.mjGEOM_SPHERE, [.007]*3, tcp, [.08, .88, 1., 1.])
                extra_geom(scene, mujoco.mjtGeom.mjGEOM_SPHERE, [.007]*3, target[:3, 3], [1., .80, .10, 1.])
                line(scene, tcp, target[:3, 3], [1., .80, .10, 1.], width=.002, arrow=True)
                for axis, color in enumerate([[1., .28, .23, 1.], [.25, 1., .35, 1.], [.3, .65, 1., 1.]]):
                    line(scene, target[:3, 3], target[:3, 3]+.035*target[:3, axis], color, width=.0016)
                for a, b in zip(paths[panel][:-1], paths[panel][1:]):
                    line(scene, a, b, [.2, .88, 1., 1.], width=.0013)
                panels.append(renderer.render().copy())
            canvas = np.full((680, 1280, 3), [16, 23, 36], np.uint8)
            canvas[72:552] = np.hstack(panels)
            text(canvas, 'PI 0.5 | recorded targets and robot poses', (24, 28), .78)
            text(canvas, 'IK REFERENCE', (24, 59), .67)
            text(canvas, 'ENCODER POSE', (664, 59), .67)
            text(canvas, f'{t:05.2f} / {duration:.2f} s   1x', (1010, 28), .6)
            text(canvas, 'Cyan: TCP and path   Yellow: latest native PI target   RGB: target axes', (24, 582), .61)
            dref = np.rad2deg(np.asarray(data['reference'][:7]))
            dactual = np.rad2deg(np.asarray(data['actual'][:7]))
            text(canvas, f'J1 {dref[0]:+.2f} deg   J2 {dref[1]:+.2f} deg   J4 {dref[3]:+.2f} deg', (24, 612), .6)
            text(canvas, f'J1 {dactual[0]:+.2f} deg   J2 {dactual[1]:+.2f} deg   J4 {dactual[3]:+.2f} deg', (664, 612), .6)
            delta = (fk(data['actual'])[:3, 3]-initial)*1000
            text(canvas, f'Encoder TCP delta: X {delta[0]:+.1f}  Y {delta[1]:+.1f}  Z {delta[2]:+.1f} mm', (24, 643), .58)
            text(canvas, 'Wood: 165 mm; bottle XY: saved scene estimate', (664, 643), .54)
            text(canvas, 'Recorded pose playback | no new inference or hardware commands', (24, 668), .5, (160, 178, 202))
            ok, encoded = cv2.imencode('.png', canvas[:, :, ::-1])
            if not ok:
                raise RuntimeError('Frame encoding failed')
            archive.writestr(f'{number:04d}.png', encoded.tobytes())
            writer.write(canvas[:, :, ::-1])
            if number in [0, frame_count//2, frame_count-1]:
                (args.output/f'keyframe_{number:04d}.png').write_bytes(encoded.tobytes())
            if number % 20 == 0:
                print(f'frame {number+1}/{frame_count}', flush=True)
    writer.release()
    renderer.close()
    summary = dict(schema='pi05_mujoco_recorded_pose_playback_v1',
        source_run=str(args.run),preparation_sha256=prep['preparation_sha256'],
        hardware_control=False,new_control_frames=0,new_inference_requests=0,
        playback='mujoco_mj_forward_recorded_pose',dynamics_integration=False,
        duration_s=duration,fps=args.fps,frames=frame_count,
        source_samples=len(samples),policy_samples=sum(s['source']=='action_shadow' for s in samples),
        native_delta_scale=dict(position_m=.05,rotation_rad=.5),
        added_action_rotation=False,scene_support_height_m=support,
        bottle_xy_source='existing scene estimate',
        start_actual_deg=np.rad2deg(samples[0]['actual'][:7]).tolist(),
        end_actual_deg=np.rad2deg(samples[-1]['actual'][:7]).tolist(),
        tcp_delta_mm=((fk(samples[-1]['actual'])[:3,3]-initial)*1000).tolist(),
        source_config=g.task_scene_config,frames_zip=str(zip_path))
    (args.output/'summary.json').write_text(json.dumps(summary, indent=2))
    (args.output/'samples.json').write_text(json.dumps(samples, separators=(',', ':')))
    print(json.dumps(summary), flush=True)


if __name__ == '__main__':
    main()
