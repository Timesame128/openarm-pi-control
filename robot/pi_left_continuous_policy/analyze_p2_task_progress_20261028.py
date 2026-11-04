"""Offline task-progress diagnosis from the completed P1c run.

No acquisition, policy calls or device construction. All quantities labelled
"task" use the existing approximate tabletop registration, not a camera pose
estimate. Per-row solver comparisons share the recorded state and are NOT
counterfactual physical trajectories or proposed hardware authorization.
"""
import os
for _name in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ[_name] = '1'
import argparse
from collections import Counter
from dataclasses import replace
import json
import math
from pathlib import Path
import struct
import traceback
import xml.etree.ElementTree as ET
import zlib
import numpy as np
from scipy.spatial.transform import Rotation

from encode_only import forbid_hardware_io
from observations import read_published, sha256
from cartesian_reference import ContinuousReference
from control_clock import reserve_policy_headroom
from execution_journal import verify_journal
from runtime_services import record_value
from scoped_references import ScopedNativeProvider


def write_rgb_png(path, array):
    """Lossless export of saved RGB pixels, using only the standard library."""
    assert array.dtype == np.uint8 and array.ndim == 3 and array.shape[2] == 3
    height, width, _ = array.shape
    def chunk(kind, data):
        return struct.pack('>I', len(data)) + kind + data + struct.pack('>I', zlib.crc32(kind + data) & 0xffffffff)
    pixels = b''.join(b'\0' + row.tobytes() for row in array)
    with path.open('xb') as f:
        f.write(b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', width, height, 8, 2, 0, 0, 0))
                + chunk(b'IDAT', zlib.compress(pixels)) + chunk(b'IEND', b''))


def statistics(values):
    values = np.asarray(values, float)
    return dict(minimum=float(values.min()), median=float(np.median(values)),
                mean=float(values.mean()), maximum=float(values.max())) if values.size else None


def chain_bound(xml, model, registration, scope):
    """Configuration-independent TCP displacement bound in this joint box.

    Telescoping one joint change at a time gives <=sum(2 L_i sin(dq_i/2)).
    L_i is the sum of downstream URDF translation lengths, which bounds the
    distance from that hinge to the nominal TCP at every intervening pose.
    Independently check this URDF chain against the actual runtime FK first.
    """
    doc = ET.fromstring(xml)
    by_child = {j.find('child').get('link'): j for j in doc.findall('joint')}
    chain = []
    child = 'openarm_left_grasp_frame'
    while child != 'openarm_left_base_link':
        joint = by_child[child]
        chain.append(joint)
        child = joint.find('parent').get('link')
    chain.reverse()
    names = [f'openarm_left_joint{i}' for i in range(1, 8)]
    def origin(j):
        x = j.find('origin')
        xyz = np.fromstring(x.get('xyz', '0 0 0'), sep=' ') if x is not None else np.zeros(3)
        rpy = np.fromstring(x.get('rpy', '0 0 0'), sep=' ') if x is not None else np.zeros(3)
        t = np.eye(4); t[:3, :3] = Rotation.from_euler('xyz', rpy).as_matrix(); t[:3, 3] = xyz
        return t
    def fk(raw):
        q = registration.model_q(raw)
        result = np.eye(4)
        for joint in chain:
            result = result @ origin(joint)
            if joint.get('type') == 'fixed':
                continue
            assert joint.get('type') in ('revolute', 'continuous')
            index = names.index(joint.get('name'))
            axis = np.fromstring(joint.find('axis').get('xyz'), sep=' ')
            assert np.isclose(np.linalg.norm(axis), 1.)
            t = np.eye(4); t[:3, :3] = Rotation.from_rotvec(axis * q[index]).as_matrix()
            result = result @ t
        return result
    error = float(np.max(abs(fk(scope.start[:7]) - model.fk(registration.model_q(scope.start[:7])))))
    assert error < 1e-9, ('URDF TCP differs from runtime FK', error)
    lever = np.zeros(7)
    for i, joint in enumerate(chain):
        if joint.get('name') in names:
            lever[names.index(joint.get('name'))] = sum(np.linalg.norm(origin(j)[:3, 3]) for j in chain[i + 1:])
    delta = np.maximum(abs(scope.lower - scope.start[:7]), abs(scope.upper - scope.start[:7]))
    assert np.max(delta) < math.pi
    bound = float(np.sum(2 * lever * np.sin(delta / 2)))
    return dict(method='telescoping_hinge_rotations_with_downstream_URDF_length_bounds',
                independent_FK_max_abs_error=error, hinge_lever_bound_m=lever.tolist(),
                maximum_joint_excursion_from_scoped_start_rad=delta.tolist(),
                maximum_TCP_displacement_m=bound,
                scope='kinematic reference box only; excludes unknown real tracking/tool/calibration errors')


def analyze(root, output):
    output.mkdir(parents=True, exist_ok=False)
    result = dict(passed=False, hardware_control=False, execution_eligible=False,
                  can_opened=False, new_camera_frames=0, new_inference_requests=0,
                  actions_executed=0, error=None)
    try:
        with forbid_hardware_io() as attempts:
            from active_runtime import load_preparation
            prep_path = root / 'runs/p1c_preparation_20261028_v11/preparation.json'
            run = root / 'runs/p1c_hardware_20261028_v9'
            complete_path = root / 'runs/p1c_qualified_completion_20261028_v1/summary.json'
            completion = json.loads(complete_path.read_text())
            assert completion['passed'] and completion['bounded_normal_flow_qualified']
            for name, digest in completion['evidence_sha256'].items():
                assert sha256(name) == digest, name
            prep, bundle = load_preparation(prep_path)
            g, model, reg, scope = bundle['g'], bundle['g'].model, bundle['registration'], bundle['scope']
            assert prep['preparation_sha256'] == completion['preparation_sha256']
            paths = [run / 'runtime_events.jsonl', run / 'pipeline/pipeline_events.jsonl']
            assert all(verify_journal(path)['passed'] for path in paths)
            owner_events, pipeline_events = [[json.loads(s) for s in p.read_text().splitlines()] for p in paths]
            rows = [e['data'] for e in owner_events if e['kind'] == 'dispatch_prepared'
                    and e['data']['sample'] and 'reference_proposal' in e['data']['sample']]
            assert len(rows) > 2
            responses = {e['data']['receipt']['sequence']: e['data'] for e in pipeline_events if e['kind'] in ('active_response', 'active_response_after_suspend')}
            snapshots = {}
            source_hashes = {str(f): sha256(f) for f in [prep_path, complete_path, *paths]}
            for path in (run / 'pipeline/observations').glob('observation_*.json'):
                ob = read_published(path)
                snapshots[ob.sequence] = ob
                source_hashes[str(path)] = sha256(path)
                source_hashes[str(ob.input_path)] = ob.payload_sha256
            all_actions = []
            for seq, response in responses.items():
                path = run / 'pipeline' / f'actions_{seq}.npy'
                assert sha256(path) == response['actions_sha256']
                a = np.load(path, allow_pickle=False)
                np.testing.assert_array_equal(a, response['original_actions'])
                assert a.shape == (10, 7)
                all_actions.extend(a)
                source_hashes[str(path)] = sha256(path)
            all_actions = np.asarray(all_actions)
            cfg_path = bundle['modules']['root'] / 'pi_left_libero_contract_20261020/task_tool_gripper_calibration.json'
            source_hashes[str(cfg_path)] = sha256(cfg_path)
            cfg = json.loads(cfg_path.read_text())
            task_from_base = np.asarray(cfg['frame_registration']['task_from_arm_base_matrix'])
            scene = g.task_scene_config
            initial = np.asarray(scene['initial_tcp_base_m'])
            bottle = (task_from_base @ np.r_[initial[0] + scene['bottle_forward_from_initial_tcp_m'], initial[1], 0., 1.])[:3]
            # The previous line sets XY only; use platform top plus half height.
            bottle[2] = scene['support_height_m'] + .5 * scene['bottle_height_m']
            def task_pose(raw):
                return task_from_base @ model.fk(reg.model_q(np.asarray(raw)[:7])) @ reg.tcp_to_eef
            start_xyz = task_pose(scope.start)[:3, 3]
            goal_vector = bottle - start_xyz
            task_rotation_from_policy = task_from_base[:3, :3] @ reg.world_from_base[:3, :3].T
            baseline = ScopedNativeProvider(bundle['modules'], model, reg, scope, rows[0]['session'])
            consumed, trace, projections, cosines, residuals, cf_projections = [], [], [], [], [], []
            pause_counts = np.zeros(7, int)
            at_envelope = np.zeros(7, int)
            replay_error = 0.
            suppressions = Counter()
            target_deltas = []
            for row in rows:
                sample = row['sample']; event = sample['buffer_event']; state = row['feedback']
                proposal = sample['reference_proposal']; now = sample['sampled_ns']
                baseline.offer(event)
                replay = baseline.sample(now, state)
                replay_error = max(replay_error, float(np.max(abs(np.asarray(replay['reference_proposal']['reference_raw']) - proposal['reference_raw']))))
                assert replay['reference_proposal']['following_paused_axes'] == proposal['following_paused_axes']
                pause_counts += np.asarray(proposal['following_paused_axes'], int)
                ref = np.asarray(sample['q'])
                at_envelope += ((ref - scope.lower < 2 * 25 / 65535) | (scope.upper - ref < 2 * 25 / 65535))
                actual_xyz = task_pose(state['qpos_rad'])[:3, 3]
                reference_xyz = task_pose(ref)[:3, 3]
                entry = dict(time_s=(now - rows[0]['sample']['sampled_ns']) / 1e9,
                    phase=row['phase'], sequence=event.get('sequence'), row=event.get('row'),
                    buffer_kind=event['kind'], effective_kind=proposal['source_kind'],
                    suppression=sample.get('source_suppression_reason'),
                    actual_task_xyz_m=actual_xyz.tolist(), reference_task_xyz_m=reference_xyz.tolist(),
                    actual_raw=state['qpos_rad'], reference_raw=sample['q'],
                    following_paused_axes=proposal['following_paused_axes'],
                    reference_velocity_deg_s=np.rad2deg(sample['velocity']).tolist(),
                    task_twist_projection_fraction=proposal['task_twist_projection_fraction'])
                if event['kind'] == 'action_shadow':
                    action = np.asarray(event['original_action'])
                    np.testing.assert_array_equal(action, responses[event['sequence']]['original_actions'][event['row']])
                    consumed.append(action)
                    entry['original_action'] = action.tolist()
                suppressions[str(sample.get('source_suppression_reason'))] += 1
                if proposal['source_kind'] == 'action_shadow':
                    d = task_rotation_from_policy @ np.asarray(proposal['native_delta'][:3])
                    desired_direction = bottle - actual_xyz
                    cosine = float(d @ desired_direction / (np.linalg.norm(d) * np.linalg.norm(desired_direction))) if np.linalg.norm(d) > 1e-12 else None
                    if cosine is not None:
                        cosines.append(cosine)
                    target_deltas.append(d)
                    projections.append(proposal['task_twist_projection_fraction'])
                    residuals.append(proposal['reference_target_position_residual_m'])
                    # Paired one-step comparison. Logged q/v/feedback are held
                    # identical. This disables only the following governor in
                    # CPU math; it is not a replay of hypothetical real motion.
                    engine = ContinuousReference(model, reg, scope.start, session=row['session'],
                        config=replace(baseline.planner.engine.config,
                            following_pause_rad=None, following_resume_rad=None, following_axes=(False,) * 7),
                        joint2_reference_origin=bundle['modules']['plan']['joint2_reference_anchor_raw'])
                    engine.reference = np.asarray(proposal['reference_start_raw'])
                    engine.velocity = np.asarray(proposal['reference_velocity_start_raw'])
                    engine.last_tick = now - round(proposal['elapsed_control_s'] * 1e9)
                    effective, reason = reserve_policy_headroom(event, 100_000_000, 600_000_000)
                    cf = engine.step(effective, state, now, forward_horizon_s=.1, require_braking_viability=True)
                    cf_projections.append(cf['task_twist_projection_fraction'])
                    entry.update(native_task_delta_m=d.tolist(), nominal_bottle_direction_cosine=cosine,
                                 one_step_no_governor_projection=cf['task_twist_projection_fraction'])
                trace.append(entry)
            assert replay_error < 1e-12, replay_error
            consumed = np.asarray(consumed)
            assert len(consumed) == completion['consumed_rows']
            actual = np.asarray([t['actual_task_xyz_m'] for t in trace])
            refs = np.asarray([t['reference_task_xyz_m'] for t in trace])
            grippers = [row['encoded']['persistent_gripper'] for row in rows]
            first_close = next((grip for grip in grippers if grip['intent'] == 'close'), None)
            distances = np.linalg.norm(actual - bottle, axis=1)
            reference_distances = np.linalg.norm(refs - bottle, axis=1)
            start_distance = float(np.linalg.norm(start_xyz - bottle))
            bound = chain_bound(g.xml, model, reg, scope)
            nominal_remaining = start_distance - bound['maximum_TCP_displacement_m']
            frames = []
            sequences = sorted(responses)
            for seq in (sequences[0], sequences[len(sequences)//2], sequences[-1]):
                ob = snapshots[seq]
                with np.load(ob.input_path, allow_pickle=False) as z:
                    for view in ('main_rgb', 'wrist_rgb'):
                        path = output / f'{view}_{seq}.png'
                        write_rgb_png(path, z[view])
                        frames.append(dict(sequence=seq, view=view, file=path.name, sha256=sha256(path),
                                           original_npz_sha256=ob.payload_sha256,
                                           source_time_ns=ob.observation_ns))
            def intent_counts(a):
                return dict(open=int(np.sum(a[:, 6] < -1e-6)), close=int(np.sum(a[:, 6] > 1e-6)),
                            hold=int(np.sum(abs(a[:, 6]) <= 1e-6)))
            result.update(passed=True, input_run=str(run), preparation_sha256=prep['preparation_sha256'],
                source_evidence_sha256=source_hashes, analyzer_sha256=sha256(__file__), hardware_io_attempts=attempts,
                source_observations=len(snapshots), real_responses=len(responses), original_rows=len(all_actions),
                buffer_rows_consumed=len(consumed), runtime_reference_ticks=len(rows),
                effective_arm_action_ticks=len(projections), exact_recorded_reference_replay_max_abs_error_rad=replay_error,
                prompt=prep['prompt'], all_action_axis_ranges=[statistics(all_actions[:, i]) for i in range(7)],
                all_gripper_intents=intent_counts(all_actions), consumed_gripper_intents=intent_counts(consumed),
                source_suppressions=dict(suppressions),
                native_translation_norm_mm=statistics(np.linalg.norm(np.clip(consumed[:, :3], -1, 1) * .05, axis=1) * 1000),
                native_rotation_norm_rad=statistics(np.linalg.norm(np.clip(consumed[:, 3:6], -1, 1) * .5, axis=1)),
                effective_task_delta_mean_m=np.mean(target_deltas, axis=0).tolist(),
                nominal_target_direction_cosine=statistics(cosines), nominal_target_positive_direction_ticks=int(np.sum(np.asarray(cosines) > 0)),
                logged_task_twist_projection_fraction=statistics(projections),
                paired_one_step_without_governor_projection_fraction=statistics(cf_projections),
                counterfactual_scope='paired instantaneous CPU solve only, using recorded state; NOT physical tracking, trajectory, or authorization',
                native_target_to_reference_residual_mm=statistics(np.asarray(residuals) * 1000),
                following_paused_tick_count_per_joint=pause_counts.tolist(),
                persistent_gripper=dict(
                    phase_tick_counts=dict(Counter(grip['phase'] for grip in grippers)),
                    intent_tick_counts=dict(Counter(grip['intent'] for grip in grippers)),
                    admitted_fresh_rows=int(grippers[-1]['fresh_rows']),
                    path_starts=int(grippers[-1]['path_starts']),
                    reference_min_rad=min(grip['reference_rad'] for grip in grippers),
                    reference_max_rad=max(grip['reference_rad'] for grip in grippers),
                    first_close_record=first_close,
                    last_record=grippers[-1]),
                near_reference_envelope_tick_count_per_joint=at_envelope.tolist(),
                nominal_start_TCP_task_m=start_xyz.tolist(), nominal_bottle_center_task_m=bottle.tolist(),
                nominal_TCP_to_bottle_m=goal_vector.tolist(), nominal_start_distance_m=start_distance,
                current_reference_workspace_bound=bound,
                nominal_minimum_remaining_center_distance_anywhere_in_reference_box_m=nominal_remaining,
                nominal_distance_change_actual_mm=dict(first_to_last=float((distances[0] - distances[-1]) * 1000),
                    best_from_first=float((distances[0] - distances.min()) * 1000),
                    scoped_start_to_best=float((start_distance - distances.min()) * 1000)),
                nominal_distance_change_reference_mm=dict(first_to_last=float((reference_distances[0] - reference_distances[-1]) * 1000),
                    best_from_first=float((reference_distances[0] - reference_distances.min()) * 1000)),
                maximum_actual_TCP_shift_from_first_mm=float(np.linalg.norm(actual - actual[0], axis=1).max() * 1000),
                maximum_reference_TCP_shift_from_first_mm=float(np.linalg.norm(refs - refs[0], axis=1).max() * 1000),
                exported_saved_frames=frames,
                metric_limitations=['FK and bottle location use the existing approximate manual registration, not hand-eye or visual pose estimation',
                    'encoder-derived TCP motion is not independent optical metrology',
                    'positive direction cosine is not a proof of image grounding or task success',
                    'native deltas are OSC targets and must not be summed as actual travelled distance',
                    'constant-frame counterfactuals do not model changing feedback after hypothetical commands'],
                contact_ready=False, larger_workspace_qualified=False)
            with (output / 'task_progress_trace.jsonl').open('x') as f:
                for entry in trace:
                    f.write(json.dumps(record_value(entry), allow_nan=False) + '\n')
            result['trace_sha256'] = sha256(output / 'task_progress_trace.jsonl')
    except Exception as exc:
        result.update(error=repr(exc), traceback=traceback.format_exc())
    with (output / 'summary.json').open('x') as f:
        json.dump(record_value(result), f, ensure_ascii=False, indent=2, allow_nan=False)
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--root', default='/home/timesame/openarm_reproduce_20261017/pi_left_continuous_policy')
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    result = analyze(Path(args.root), Path(args.output))
    compact = {k: v for k, v in result.items() if k != 'source_evidence_sha256'}
    print(json.dumps(compact, ensure_ascii=False))
    raise SystemExit(0 if result['passed'] else 1)
