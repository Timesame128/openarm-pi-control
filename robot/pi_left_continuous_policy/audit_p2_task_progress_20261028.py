"""Independent read-only audit of task-progress metrics and exported pixels."""
import os
for _name in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ[_name] = '1'
import argparse
import itertools
import json
from pathlib import Path
import struct
import traceback
import xml.etree.ElementTree as ET
import zlib
import numpy as np
from encode_only import forbid_hardware_io
from observations import sha256


def decode_exported_png(path):
    data = path.read_bytes(); assert data[:8] == b'\x89PNG\r\n\x1a\n'
    offset = 8; compressed = b''; width = height = None
    while offset < len(data):
        n = struct.unpack('>I', data[offset:offset + 4])[0]
        kind = data[offset + 4:offset + 8]; body = data[offset + 8:offset + 8 + n]
        crc = struct.unpack('>I', data[offset + 8 + n:offset + 12 + n])[0]
        assert crc == zlib.crc32(kind + body) & 0xffffffff
        if kind == b'IHDR':
            width, height, *format_ = struct.unpack('>IIBBBBB', body)
            assert format_ == [8, 2, 0, 0, 0]
        if kind == b'IDAT': compressed += body
        offset += n + 12
    scanlines = np.frombuffer(zlib.decompress(compressed), np.uint8).reshape(height, 1 + 3 * width)
    assert not scanlines[:, 0].any()
    return scanlines[:, 1:].reshape(height, width, 3)


def audit(analysis, output):
    output.mkdir(parents=True, exist_ok=False)
    result = dict(passed=False, error=None, hardware_control=False, new_inference_requests=0,
                  new_camera_frames=0, actions_executed=0, execution_eligible=False)
    try:
        with forbid_hardware_io() as attempts:
            from active_runtime import load_preparation
            a = json.loads((analysis / 'summary.json').read_text())
            assert a['passed'] and not a['hardware_io_attempts'] and not a['execution_eligible']
            for filename, digest in a['source_evidence_sha256'].items(): assert sha256(filename) == digest
            run = Path(a['input_run']); root = run.parents[1]
            p, bundle = load_preparation(root / 'runs/p1c_preparation_20261028_v11/preparation.json')
            scope, g, reg = bundle['scope'], bundle['g'], bundle['registration']
            config = json.loads((bundle['modules']['root'] / 'pi_left_libero_contract_20261020/task_tool_gripper_calibration.json').read_text())
            transform = np.asarray(config['frame_registration']['task_from_arm_base_matrix'])
            scene = g.task_scene_config
            # Independently reconstruct the fixed nominal tabletop target.
            target = np.array([scene['initial_tcp_base_m'][0] + .25 + transform[0, 3],
                               scene['initial_tcp_base_m'][1] + transform[1, 3], .125 + .20 / 2])
            np.testing.assert_allclose(target, a['nominal_bottle_center_task_m'], atol=1e-14, rtol=0)
            events = [json.loads(line) for line in (run / 'runtime_events.jsonl').read_text().splitlines()]
            rows = [e['data'] for e in events if e['kind'] == 'dispatch_prepared' and e['data']['sample']
                    and 'reference_proposal' in e['data']['sample']]
            trace_path = analysis / 'task_progress_trace.jsonl'; assert sha256(trace_path) == a['trace_sha256']
            trace = [json.loads(line) for line in trace_path.read_text().splitlines()]
            assert len(trace) == len(rows) == 117
            actual, reference, cosines = [], [], []
            consumed = []; paused = np.zeros(7, int)
            for d, t in zip(rows, trace):
                sample = d['sample']; event = sample['buffer_event']; proposal = sample['reference_proposal']
                def xyz(q): return (transform @ g.model.fk(reg.model_q(np.asarray(q)[:7])) @ reg.tcp_to_eef)[:3, 3]
                measured = xyz(d['feedback']['qpos_rad']); ref = xyz(sample['q'])
                np.testing.assert_allclose(measured, t['actual_task_xyz_m'], atol=1e-13, rtol=0)
                np.testing.assert_allclose(ref, t['reference_task_xyz_m'], atol=1e-13, rtol=0)
                actual.append(measured); reference.append(ref)
                paused += np.asarray(proposal['following_paused_axes'])
                if event['kind'] == 'action_shadow': consumed.append(event['original_action'])
                if sample['source_kind'] == 'action_shadow':
                    delta = np.clip(event['original_action'][:3], -1, 1) * .05
                    delta = transform[:3, :3] @ reg.world_from_base[:3, :3].T @ delta
                    direction = target - measured
                    c = float(delta @ direction / np.linalg.norm(delta) / np.linalg.norm(direction))
                    assert abs(c - t['nominal_bottle_direction_cosine']) < 1e-12
                    cosines.append(c)
            assert len(consumed) == 78 and len(cosines) == 37 and sum(c > 0 for c in cosines) == 4
            assert paused.tolist() == a['following_paused_tick_count_per_joint']
            # Independently obtain each hinge's downstream chain length.
            by_child = {j.find('child').get('link'): j for j in ET.fromstring(g.xml).findall('joint')}
            lever = np.zeros(7); cursor = 'openarm_left_grasp_frame'; accumulated = 0.
            while cursor != 'openarm_left_base_link':
                joint = by_child[cursor]; name = joint.get('name')
                if name in [f'openarm_left_joint{i}' for i in range(1, 8)]: lever[int(name[-1]) - 1] = accumulated
                origin = joint.find('origin')
                if origin is not None: accumulated += np.linalg.norm(np.fromstring(origin.get('xyz', '0 0 0'), sep=' '))
                cursor = joint.find('parent').get('link')
            delta = np.maximum(scope.start[:7] - scope.lower, scope.upper - scope.start[:7])
            bound = float(np.dot(2 * lever, np.sin(delta / 2)))
            assert abs(bound - a['current_reference_workspace_bound']['maximum_TCP_displacement_m']) < 1e-14
            rng = np.random.default_rng(20261028)
            corners = np.array(list(itertools.product(*zip(scope.lower, scope.upper))))
            samples = np.vstack([corners, rng.uniform(scope.lower, scope.upper, (1024, 7))])
            origin_xyz = xyz(scope.start); shifts = np.array([np.linalg.norm(xyz(q) - origin_xyz) for q in samples])
            assert shifts.max() <= bound + 1e-12
            assert np.linalg.norm(target - origin_xyz) - bound > .25
            for frame in a['exported_saved_frames']:
                path = analysis / frame['file']; assert sha256(path) == frame['sha256']
                npz = run / 'pipeline/observations' / f"request_{frame['sequence']}.npz"
                assert sha256(npz) == frame['original_npz_sha256']
                with np.load(npz, allow_pickle=False) as z:
                    np.testing.assert_array_equal(decode_exported_png(path), z[frame['view']])
            actual = np.asarray(actual); reference = np.asarray(reference)
            distance = np.linalg.norm(actual - target, axis=1)
            assert abs((distance[0] - distance[-1]) * 1000 - a['nominal_distance_change_actual_mm']['first_to_last']) < 1e-10
            assert a['contact_ready'] is False and a['larger_workspace_qualified'] is False
            result.update(passed=True, analysis_sha256=sha256(analysis / 'summary.json'),
                trace_sha256=sha256(trace_path), audited_source_files=len(a['source_evidence_sha256']),
                effective_action_ticks=37, nominal_target_toward_ticks=4, nominal_target_away_ticks=33,
                reference_workspace_bound_m=bound, independent_box_FK_samples=len(samples),
                sampled_maximum_TCP_displacement_m=float(shifts.max()),
                sampled_FK_is_sanity_check_not_the_analytic_proof=True,
                exported_images_pixel_exact=6, hardware_io_attempts=attempts,
                auditor_sha256=sha256(__file__), physical_or_contact_qualification_granted=False)
    except Exception as exc: result.update(error=repr(exc), traceback=traceback.format_exc())
    with (output / 'summary.json').open('x') as f: json.dump(result, f, ensure_ascii=False, indent=2)
    print(json.dumps(result, ensure_ascii=False))
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(); parser.add_argument('--analysis', required=True); parser.add_argument('--output', required=True)
    args = parser.parse_args(); result = audit(Path(args.analysis), Path(args.output))
    raise SystemExit(0 if result['passed'] else 1)
