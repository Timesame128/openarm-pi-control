"""Replay saved numeric policy actions on CPU. Does not read images or use CAN."""
import argparse
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import time
import uuid

import numpy as np
from scipy.spatial.transform import Rotation

from offline_adapter import Geometry, Limits, check_freshness, no_execution, plan_chunk


def save(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False), encoding='utf-8')


def virtual_actions(g, raw):
    """FK-defined, reachable round trip; a numeric fixture, never a motion order."""
    q0 = g.calibration.arm_q(raw)
    current = g.calibration.policy_from_base@g.model.fk(q0)@g.calibration.tcp_to_eef
    actions = []
    for i, increment in enumerate([1, 2, 3, 4, 5, 4, 3, 2, 1, 0]):
        q = q0.copy()
        q[3] += np.deg2rad(.1*increment)
        desired = g.calibration.policy_from_base@g.model.fk(q)@g.calibration.tcp_to_eef
        action = np.r_[(desired[:3, 3]-current[:3, 3])/.05,
                       Rotation.from_matrix(desired[:3, :3]@current[:3, :3].T).as_rotvec()/.5,
                       1. if i < 5 else -1.]
        if np.max(np.abs(action[:6])) >= 1:
            raise ValueError('Fixture exceeds native action range')
        actions.append(action)
        current = desired
    return np.asarray(actions)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root', type=Path, required=True)
    p.add_argument('--geometry', type=Path, required=True)
    p.add_argument('--source', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    a = p.parse_args()
    a.output.mkdir(parents=True, exist_ok=False)
    summary = dict(schema='openarm_left_offline_adapter_review_v1', **no_execution(),
                   scope='CPU replay, time-scaled trajectory previews and sampled geometry checks',
                   passed=False, error=None, source_run=str(a.source), images_read=0, network_requests=0)
    try:
        g = Geometry(a.root, a.geometry)
        limits = Limits()
        (a.output/'official_collision_scene.xml').write_text(g.mjcf, encoding='utf-8')
        source = json.loads((a.source/'summary.json').read_text(encoding='utf-8'))
        if not source['passed'] or source['actions_executed'] != 0 or source['execution_eligible'] is not False:
            raise ValueError('Expected successful read-only inference source')
        requests = json.loads((a.source/'requests.json').read_text(encoding='utf-8'))['requests']
        if len(requests) != 3:
            raise ValueError('Expected three source requests')
        raw0 = np.asarray(requests[0]['observation']['state'], float)
        summary['source_action_sha256'] = {f'actions_{i}.npy': hashlib.sha256((a.source/f'actions_{i}.npy').read_bytes()).hexdigest()
                                           for i in range(3)}
        summary['source_profile_files_verified'] = g.provenance['active_profile_hashes_verified']
        summary['limits_are_offline_design_values_not_hardware_authorization'] = asdict(limits)
        summary['initial_collision'] = g.collision(g.calibration.arm_q(raw0), raw0[7], limits)
        summary['initial_independent_fk_error'] = g.independent_fk_error(g.calibration.arm_q(raw0), raw0[7])
        summary['original_rejected_chunks'] = 3-source['kinematically_accepted_chunks']
        results = []
        for i, request in enumerate(requests):
            raw = np.asarray(request['observation']['state'], float)
            actions = np.load(a.source/f'actions_{i}.npy', allow_pickle=False)
            stamp = int(request['observation']['state_timestamp_ns'])
            freshness = check_freshness(stamp, stamp, time.time_ns())
            for label, scale in (('native', 1.), ('diagnostic_1pct', .01)):
                start = time.perf_counter()
                out = plan_chunk(g, raw, actions, limits, action_scale=scale)
                out['observation_freshness_for_hardware'] = freshness
                name = f'chunk_{i}_{label}.json'
                save(a.output/name, out)
                item = dict(index=i, mode=label, action_scale=scale, report=name,
                            all_targets_reached=out['all_targets_reached'], offline_checks_passed=out['offline_checks_passed'],
                            accepted_prefix_diagnostic_only=sum(s['accepted'] for s in out['steps']),
                            trajectory_preview_present=out['trajectory'] is not None,
                            rejection_reason=out['rejection_reason'],
                            duration_s=out['trajectory']['retimed_duration_s'] if out['trajectory'] else None,
                            first_step=out['steps'][0], elapsed_seconds=time.perf_counter()-start,
                            recorded_observation_fresh=bool(freshness['passed']))
                results.append(item)
                print(json.dumps(dict(event='chunk_checked', **{k:v for k,v in item.items() if k != 'first_step'})), flush=True)
        summary['model_chunks'] = results
        summary['native_model_trajectory_previews'] = sum(x['trajectory_preview_present'] for x in results if x['mode'] == 'native')
        summary['diagnostic_model_trajectory_previews'] = sum(x['trajectory_preview_present'] for x in results if x['mode'] == 'diagnostic_1pct')
        # Compare original 50ms bounds with a reachable local target on request 3.
        from offline_adapter import target_poses, solve_ik
        q0 = g.calibration.arm_q(raw0)
        act2 = np.load(a.source/'actions_2.npy', allow_pickle=False)
        target = target_poses(g, raw0, act2, .01)[0]
        old = g.model.ik(target, q0, limits.period_s*limits.arm_speed_rad_s)
        local = solve_ik(g, target, q0, np.maximum(g.model.lower, q0-limits.arm_envelope_rad),
                         np.minimum(g.model.upper, q0+limits.arm_envelope_rad), limits)
        summary['timing_vs_geometry_diagnostic'] = dict(original_single_step=old, local_without_50ms_deadline=local,
            max_local_joint_change_deg=float(np.max(np.abs(np.rad2deg(np.asarray(local['q'])-q0)))))
        fixtures = []
        for name, raw in [('current_pose_numeric_fixture', raw0.copy()),
                          ('bent_virtual_pose_numeric_fixture', np.r_[[0, -.35, 0, .7, 0, -.35, 0], raw0[7]])]:
            fixture = virtual_actions(g, raw)
            out = plan_chunk(g, raw, fixture, limits)
            save(a.output/(name+'.json'), out)
            fixtures.append(dict(name=name, virtual_fixture_only=True, passed=out['offline_checks_passed'],
                                 duration_s=out['trajectory']['retimed_duration_s'] if out['trajectory'] else None,
                                 validation=out.get('validation'), rejection_reason=out['rejection_reason']))
            print(json.dumps(dict(event='fixture_checked', name=name, passed=out['offline_checks_passed'],
                                 rejection=out['rejection_reason'])), flush=True)
        summary['positive_numeric_fixtures'] = fixtures
        summary['versions'] = dict(mujoco=__import__('mujoco').__version__, numpy=np.__version__,
                                   scipy=__import__('scipy').__version__)
        summary['original_policy_timing_preserved_by_retiming'] = False
        summary['collision_scope'] = 'sampled official left-arm hulls + registered table, official adjacent-pair exclusions'
        summary['collision_continuous_certified'] = False
        summary['physical_execution_ready'] = False
        summary['passed'] = (all(f['passed'] for f in fixtures)
                             and summary['initial_independent_fk_error']['position_m'] < 1e-8
                             and summary['initial_independent_fk_error']['rotation_rad'] < 1e-8
                             and all(not x['recorded_observation_fresh'] for x in results))
    except Exception as error:
        summary['error'] = repr(error)
    save(a.output/'summary.json', summary)
    # Share only aggregate statistics; raw actions, states, trajectory coordinates
    # and all camera files stay on Ubuntu.
    metrics = dict(schema='openarm_offline_aggregate_metrics_v1', passed=summary['passed'], error=summary['error'],
                   **no_execution(), source_run=str(a.source), report_directory=str(a.output),
                   native_model_trajectory_previews=summary.get('native_model_trajectory_previews'),
                   diagnostic_model_trajectory_previews=summary.get('diagnostic_model_trajectory_previews'),
                   source_profile_files_verified=summary.get('source_profile_files_verified'),
                   collision_continuous_certified=False, physical_execution_ready=False,
                   original_policy_timing_preserved_by_retiming=False,
                   initial_collision=summary.get('initial_collision'),
                   positive_numeric_fixtures=summary.get('positive_numeric_fixtures', []),
                   model_chunks=[dict(index=x['index'], mode=x['mode'], all_targets_reached=x['all_targets_reached'],
                       accepted_prefix_diagnostic_only=x['accepted_prefix_diagnostic_only'],
                       rejection_reason=x['rejection_reason'], first_target_reach=x['first_step'].get('reach'),
                       recorded_observation_fresh=x['recorded_observation_fresh']) for x in summary.get('model_chunks', [])],
                   max_local_joint_change_deg=summary.get('timing_vs_geometry_diagnostic', {}).get('max_local_joint_change_deg'))
    save(a.output/'aggregate_metrics.json', metrics)
    print(json.dumps(dict(passed=summary['passed'], summary=str(a.output/'summary.json'),
                          error=summary['error'], **no_execution())), flush=True)
    return 0 if summary['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
