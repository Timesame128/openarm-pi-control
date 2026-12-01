"""MuJoCo pose playback of recorded native pi targets, references and encoders.

Reads an existing run only. No CAN owner, camera capture or inference request.
"""
import argparse
import json
from pathlib import Path
import zipfile

import cv2
import mujoco
import numpy as np

from verify_scoped_runtime import load_scoped_bundle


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


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--run', required=True, type=Path)
    ap.add_argument('--output', required=True, type=Path)
    ap.add_argument('--fps', default=10, type=int)
    args = ap.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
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
