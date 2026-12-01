"""Task-scale CPU planning from saved real policy events; no live entry point.

The wider scopes deliberately cannot be loaded by RuntimeScope or a native
permit. Ideal following below is a counterfactual, not new robot feedback.
Saved actions are used once at their original timestamps, never stretched to
manufacture a longer policy episode. The jaw is fixed for noncontact planning.
"""
import os
for _name in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ[_name] = '1'

import argparse
import copy
import json
from dataclasses import replace
from pathlib import Path

import numpy as np

from cartesian_reference import DEG, ReferenceConfig, native_targets
from control_clock import sample_reference
from encode_only import forbid_hardware_io
from execution_journal import verify_journal
from observations import sha256
from p1_reference import CausalReferenceCandidate
from runtime_model_guard import RuntimeModelGuard
from runtime_scope import RuntimeScope, canonical
from runtime_services import record_value
from scoped_references import ScopedReturn, quadratic
from verify_scoped_runtime import load_scoped_bundle


class OfflineTaskScope:
    """Data for offline guards only: no bind_plan/require_native_binding API."""
    def __init__(self, original, *, speed_deg_s, envelope_deg):
        if speed_deg_s not in (.25, .5, 1.) or envelope_deg not in (.5, 2., 5.):
            raise ValueError('Unknown offline candidate')
        self.start = np.asarray(original['start_raw'], float)
        self.speed = np.repeat(speed_deg_s * DEG, 7)
        self.speed[1] = .25 * DEG
        self.acceleration = np.repeat((1. if speed_deg_s == .25 else 2.) * DEG, 7)
        self.acceleration[1] = .25 * DEG
        self.wire_speed = np.asarray(original['wire_speed_rad_s'])
        if np.any(self.speed > self.wire_speed[:7]):
            raise ValueError('Reference exceeds existing SDK wire speed')
        self.lower = self.start[:7] - envelope_deg * DEG
        self.upper = self.start[:7] + envelope_deg * DEG
        # J2 keeps its original anchor, not the new pose +/-0.25 degrees.
        self.lower[1] = original['start_raw'][1]  # replaced with reviewed anchor below
        self.upper[1] = self.lower[1]
        self.value = copy.deepcopy(original)
        self.value.pop('scope_sha256')
        self.value.update(schema='pi05_task_scale_OFFLINE_ONLY_v1',
                          source_scope_sha256=original['scope_sha256'],
                          hardware_approved=False, native_loadable=False,
                          candidate_speed_deg_s=speed_deg_s,
                          candidate_envelope_deg=envelope_deg,
                          gripper_mode='fixed_measured_opening_no_object_contact')
        self.value['reference_speed_rad_s'] = self.speed.tolist()
        self.value['reference_acceleration_rad_s2'] = self.acceleration.tolist()
        self.value['reference_speed_choice_deg_s'] = speed_deg_s
        self.value['reference_envelope_rad'] = [envelope_deg * DEG if i != 1 else .25 * DEG for i in range(7)]
        self.sha256 = canonical(self.value)

    def anchor_j2(self, anchor):
        self.lower[1] = anchor - .25 * DEG
        self.upper[1] = anchor + .25 * DEG
        self.value['joint2_anchor_raw'] = float(anchor)
        self.sha256 = canonical(self.value)


def config_for(scope):
    follow = scope.value['following_governor']
    envelope = np.repeat(scope.value['candidate_envelope_deg'] * DEG, 7)
    envelope[1] = .25 * DEG
    return replace(ReferenceConfig(), speed_rad_s=tuple(scope.speed),
                   acceleration_rad_s2=tuple(scope.acceleration),
                   cumulative_rad=tuple(envelope), following_axes=tuple(follow['axes']),
                   following_pause_rad=(follow['pause_rad'],) * 7,
                   following_resume_rad=(follow['resume_rad'],) * 7,
                   following_hard_priority=True)


def raw_fk(model, registration, raw):
    return model.fk(registration.model_q(np.asarray(raw)[:7]))


def displacement_mm(poses):
    xyz = np.asarray([p[:3, 3] for p in poses])
    return dict(maximum_from_start_mm=float(1000 * np.linalg.norm(xyz - xyz[0], axis=1).max()),
                final_from_start_mm=(1000 * (xyz[-1] - xyz[0])).tolist(),
                path_length_mm=float(1000 * np.linalg.norm(np.diff(xyz, axis=0), axis=1).sum()))


def evaluate(bundle, original, rows, speed, envelope, output):
    modules = bundle['modules']; model = bundle['g'].model
    scope = OfflineTaskScope(original, speed_deg_s=speed, envelope_deg=envelope)
    anchor = modules['plan']['joint2_reference_anchor_raw']; scope.anchor_j2(anchor)
    if 'offline_scene_update' in bundle:
        scope.value['offline_scene_update'] = bundle['offline_scene_update']
        scope.value['scene_sha256'] = canonical(bundle['offline_scene_update'])
        scope.sha256 = canonical(scope.value)
    # Assert the unchanged live loader rejects this wider candidate outright.
    native_rejected = False
    try:
        RuntimeScope(dict(scope.value, scope_sha256=scope.sha256), modules)
    except (ValueError, KeyError):
        native_rejected = True
    assert native_rejected
    planner = CausalReferenceCandidate(model, bundle['registration'], scope.start,
                                      rows[0]['sample']['session'], anchor, config_for(scope))
    guard = RuntimeModelGuard(modules, bundle['g'], bundle['dynamics'], scope,
                              bundle['previous']['historical_support_residual']['maximum_abs_torque_residual_nm'])
    poses = [raw_fk(model, bundle['registration'], scope.start)]
    trace = []; failures = []; desired = scope.start.copy(); segment = None

    def review(sample, feedback, phase, tick):
        try:
            result = guard.review(sample, dict(feedback=feedback), desired)
            return dict(passed=True, **{k: v for k, v in result.items() if k != 'passed'})
        except ValueError as exc:
            failure = dict(phase=phase, tick=tick, error=str(exc))
            failures.append(failure)
            return dict(passed=False, error=str(exc))

    for i, d in enumerate(rows):
        event = copy.deepcopy(d['sample']['buffer_event'])
        now = event['tick_ns']; feedback = copy.deepcopy(d['feedback'])
        if segment is None:
            q = scope.start[:7].copy(); velocity = np.zeros(7)
        else:
            previous = sample_reference(segment, now)
            q = np.asarray(previous['q']); velocity = np.asarray(previous['velocity'])
        # Keep all original clocks/generation/action identities. Only the plant
        # state is ideal synthetic feedback, explicitly marked in every row.
        feedback.update(qpos_rad=np.r_[q, scope.start[7]].tolist(),
                        qvel_rad_s=np.r_[velocity, 0.].tolist(),
                        synthetic=True, provenance='OFFLINE_ideal_following_saved_clock')
        segment = planner.publish(event, feedback)
        sample = sample_reference(segment, now)
        acceleration = np.asarray(segment['reference']['reference_acceleration_raw'])
        sample.update(scope_sha256=scope.sha256,
                      polynomial_window=[dict(duration_s=.1,
                          coefficients=quadratic(sample['q'], sample['velocity'], acceleration).tolist())])
        certificate = review(sample, feedback, 'FORWARD', i)
        poses.append(raw_fk(model, bundle['registration'], sample['q']))
        trace.append(dict(phase='FORWARD', original_tick_ns=now,
                          original_buffer_event=event, synthetic_feedback=feedback,
                          sample=sample, model_review=certificate))
    now = rows[-1]['sample']['buffer_event']['tick_ns']
    seed = dict(sample_reference(segment, now), session=planner.engine.session)
    home = ScopedReturn(scope, seed, feedback, now)
    return_end = home.brake_s + home.duration_s + scope.value['return_settle_deadline_s']
    for i, t in enumerate(np.arange(0., return_end + .0001, .05)):
        stamp = now + round(float(t) * 1e9)
        sample = home.sample(stamp, stamp)
        f = dict(feedback, qpos_rad=np.r_[sample['q'], scope.start[7]].tolist(),
                 qvel_rad_s=np.r_[sample['velocity'], 0.].tolist(), timestamp_ns=stamp)
        certificate = review(sample, f, 'RETURN', i)
        trace.append(dict(phase='RETURN', synthetic_feedback=f, sample=sample, model_review=certificate))
    assert np.max(np.abs(np.asarray(trace[-1]['sample']['q']) - scope.start[:7])) < 1e-10
    f = output / ('candidate_%s_%s.jsonl' % (speed, envelope))
    with f.open('x') as stream:
        for row in trace:stream.write(json.dumps(record_value(row), allow_nan=False) + '\n')
    return dict(speed_deg_s=speed, envelope_deg=envelope, offline_only=True,
                native_loader_rejected=native_rejected, original_clock_policy_ticks=len(rows),
                forward_duration_s=(rows[-1]['sample']['buffer_event']['tick_ns'] - rows[0]['sample']['buffer_event']['tick_ns']) / 1e9,
                synthetic_ideal_following=True, physical_tracking_qualified=False,
                task_displacement=displacement_mm(poses),
                maximum_joint_excursion_deg=np.rad2deg(np.max(np.abs(np.asarray([x['sample']['q'] for x in trace]) - scope.start[:7]), axis=0)).tolist(),
                return_duration_s=home.brake_s + home.duration_s,
                return_with_settle_s=return_end,
                numerical_return_to_start=True, all_windows_model_passed=not failures,
                failed_windows=len(failures), first_failures=failures[:3],
                checked_future_windows=len(trace), minimum_passed_window_clearance_m=guard.minimum,
                peak_passed_window_model_load_nm=guard.peak_load.tolist(),
                full_trace_sha256=sha256(f), trace_file=f.name, scope=scope.value,
                task_contact_or_lift_authorized=False)


def plan(output):
    root = Path(__file__).resolve().parent; out = Path(output); out.mkdir(parents=True, exist_ok=False)
    run = root / 'runs/supply_scale_hardware_20261029_v1'
    prepfile = root / 'runs/supply_scale_hardware_preparation_20261029_v1/preparation.json'
    with forbid_hardware_io() as attempts:
        assert verify_journal(run / 'runtime_events.jsonl')['passed']
        assert verify_journal(run / 'pipeline/pipeline_events.jsonl')['passed']
        prep = json.loads(prepfile.read_text())
        for name, h in prep['source_sha256'].items():assert sha256(root / name) == h, name
        events = [json.loads(s) for s in (run / 'runtime_events.jsonl').read_text().splitlines()]
        rows = [e['data'] for e in events if e['kind'] == 'dispatch_prepared' and e['data'].get('phase') == 'RUNNING']
        bundle = load_scoped_bundle(prep['manifest'], prep['p1_review'])
        from task_scene_refresh_20261029 import apply_offline_refresh, FACTS
        apply_offline_refresh(bundle['g'])
        bundle['dynamics'] = bundle['modules']['deployment_geometry'].Dynamics(bundle['modules']['root'], bundle['g'])
        bundle['offline_scene_update'] = FACTS
        model = bundle['g'].model; registration = bundle['registration']
        policy = [d['sample']['buffer_event'] for d in rows if d['sample']['buffer_event']['kind'] == 'action_shadow']
        consumed = np.asarray([e['original_action'] for e in policy])
        all_actions = np.vstack([np.load(run / f'pipeline/actions_{i}.npy', allow_pickle=False) for i in range(1, 25)])
        actual = [raw_fk(model, registration, rows[0]['feedback']['qpos_rad'])]
        actual += [raw_fk(model, registration, d['feedback']['qpos_rad']) for d in rows]
        recorded_reference = [raw_fk(model, registration, prep['scope']['start_raw'])]
        recorded_reference += [raw_fk(model, registration, d['encoded']['sampled_reference_raw']) for d in rows]
        native_norm = np.linalg.norm(np.clip(all_actions[:, :3], -1., 1.) * 50., axis=1)
        candidates = [evaluate(bundle, prep['scope'], rows, speed, envelope, out)
                      for speed, envelope in [(.25, .5), (.25, 2.), (.5, 2.), (1., 2.)]]
        eligible = [c for c in candidates if c['all_windows_model_passed'] and c['task_displacement']['maximum_from_start_mm'] >= 10.]
        eligible.sort(key=lambda c: (c['speed_deg_s'], c['envelope_deg']))
        result = dict(planning_completed=True, actual_task_motion_executed=False,
            proposed_task_scale_minimum_mm=10., task_scale_threshold_is_not_grasp_success=True,
            native_action_scale=1., native_translation_norm_mm_percentiles=np.percentile(native_norm, [0, 50, 95, 100]).tolist(),
            all_saved_rows=len(all_actions), effective_saved_rows=len(policy),
            effective_native_translation_mean_mm=(np.mean(np.clip(consumed[:, :3], -1., 1.) * 50., axis=0)).tolist(),
            recorded_actual_nominal_fk_displacement=displacement_mm(actual),
            recorded_reference_nominal_fk_displacement=displacement_mm(recorded_reference),
            nominal_fk_is_not_independent_physical_measurement=True,
            candidates=candidates, selected_offline_candidate=eligible[0] if eligible else None,
            selected_candidate_is_not_native_authorization=True,
            saved_actions_used_once_at_original_timestamps=True, synthetic_longer_policy_rollout_generated=False,
            gripper_closed_in_planning=False, new_CAN_queries=0, new_control_frames=0, new_inference_requests=0,
            camera_opened=False, hardware_io_attempts=attempts,
            environment_model_current_pose_verified=False, camera_registration_validated=False,
            current_environment_geometry_pending=True,
            exploratory_scene_update=FACTS,
            scene_update_source_sha256=sha256(root/'task_scene_refresh_20261029.py'),
            provisional_next_episode=dict(offline_proposal_only=True, native_loader_supported=False,
                maximum_policy_s=15., maximum_requests=80, maximum_total_s=60.,
                non_j2_envelope_deg=2., reference_speed_deg_s=.25,
                j2_original_anchor_and_bounds_preserved=True, gripper_mode='hold_current_opening',
                minimum_nominal_task_displacement_mm=10., no_object_contact=True,
                original_output_and_hard_stops_preserved=True, original_tracking_requirement_deg=.25,
                worst_return_motion_s=15., worst_brake_s=1., return_settle_deadline_s=10.,
                time_upper_bound_s=12.+15.+1.+15.+10.,
                scene_release_pending=True, native_adapter_and_full_controller_fixture_pending=True),
            input_sha256={str(f):sha256(f) for f in [prepfile, run/'runtime_events.jsonl', run/'pipeline/pipeline_events.jsonl']},
            action_file_sha256={f'actions_{i}.npy':sha256(run/f'pipeline/actions_{i}.npy') for i in range(1,25)},
            preserved_runtime_source_sha256=prep['source_sha256'], planner_sha256=sha256(__file__))
    with (out / 'summary.json').open('x') as f:json.dump(record_value(result), f, indent=2, allow_nan=False)
    print(json.dumps({k:v for k,v in record_value(result).items() if k not in ('candidates','selected_offline_candidate','preserved_runtime_source_sha256','action_file_sha256','input_sha256')}))
    for c in candidates:print(json.dumps({k:c[k] for k in ('speed_deg_s','envelope_deg','task_displacement','all_windows_model_passed','first_failures','return_with_settle_s')}))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(); parser.add_argument('--output', required=True)
    plan(parser.parse_args().output)
