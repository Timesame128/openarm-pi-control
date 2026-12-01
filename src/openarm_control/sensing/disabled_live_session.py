"""Bounded disabled-owner + dual-camera + local keyboard diagnostic, no motion API."""
import argparse
from dataclasses import dataclass
import hashlib
import importlib
import importlib.metadata
import json
import math
from pathlib import Path
import sys
import threading
import time
import uuid

from openarm_control.sensing.disabled_keyboard import (
    diagnostic_profile, run_tk, validate_feedback, validate_observation,
    validate_saved_capture, ObservationStaleError)
from openarm_control.sensing.disabled_live_sources import LEGACY_SHA256, CAMERA_SHA256
from openarm_control.validation.baseline import contained, verify_manifest


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def write_json(path, value):
    with Path(path).open('x', encoding='utf-8') as stream:
        json.dump(value, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.flush()


def checked_files(root, expected):
    """Byte validation only; never execute a selected directory before validation."""
    root = Path(root).resolve(strict=True)
    records = {}
    for relative, wanted in expected.items():
        path = contained(root, relative)
        actual = digest(path)
        if actual != wanted:
            raise ValueError('Dependency identity changed: '+str(path))
        if path.suffix == '.py':
            cached = sys.modules.get(path.stem)
            if cached is not None and Path(getattr(cached, '__file__', '')).resolve() != path:
                raise ValueError('Foreign cached dependency: '+path.stem)
        records[relative] = dict(path=str(path), sha256=actual)
    return records


def prepare_sources(options):
    """Validate deployment bytes before importing legacy owner or opening resources."""
    legacy = Path(options.legacy_directory).resolve(strict=True)
    manifest = Path(options.manifest).resolve(strict=True)
    geometry = Path(options.geometry).resolve(strict=True)
    for path, expected in ((manifest, options.manifest_sha256), (geometry, options.geometry_sha256)):
        if not isinstance(expected, str) or len(expected) != 64 or digest(path) != expected:
            raise ValueError('Explicit input SHA256 mismatch: '+str(path))
    data = json.loads(manifest.read_text(encoding='utf-8'))
    root = Path(data['robot_root']).resolve(strict=True)
    if legacy != root/'pi_left_continuous_policy':
        raise ValueError('Legacy directory must be the manifest robot_root/pi_left_continuous_policy')
    legacy_files = checked_files(legacy, LEGACY_SHA256)
    camera_files = checked_files(root, CAMERA_SHA256)
    baseline = verify_manifest(manifest)
    if baseline.get('passed') is not True:
        raise ValueError('Frozen baseline failed: '+str(baseline))
    # QueryFrameAudit/SDK remain entirely inside the unchanged spawned owner.
    sys.path.insert(0, str(legacy))
    module = importlib.import_module('readonly_publisher')
    if Path(module.__file__).resolve() != legacy/'readonly_publisher.py':
        raise ValueError('Foreign readonly_publisher module')
    from openarm_control.sensing.camera_source import OwnerCameraSource
    versions = {}
    for name in ('numpy', 'scipy', 'opencv-python', 'mujoco'):
        try:
            versions[name] = importlib.metadata.version(name)
        except importlib.metadata.PackageNotFoundError:
            versions[name] = None  # Report missing/OS-installed metadata truthfully.
    evidence = dict(legacy=legacy_files, camera=camera_files,
                    manifest=dict(path=str(manifest), sha256=digest(manifest)),
                    geometry=dict(path=str(geometry), sha256=digest(geometry)), baseline=baseline,
                    python=sys.version, packages=versions,
                    launcher_sha256=digest(__file__),
                    camera_source_sha256=digest(sys.modules[OwnerCameraSource.__module__].__file__),
                    diagnostic_sha256=digest(sys.modules[run_tk.__module__].__file__))
    return dict(root=root, owner_factory=module.ReadonlyOwnerProcess,
                camera_factory=OwnerCameraSource, evidence=evidence)


def audit_owner(query, session):
    """No evidence means unknown, never an invented zero or disabled state."""
    if (query.get('schema') != 'pi05_readonly_publisher_v1' or query.get('session') != session
            or query.get('passed') is not True or query.get('error') is not None
            or query.get('close_errors') != [] or query.get('can_opened') is not True
            or query.get('hardware_control') is not False or query.get('execution_eligible') is not False):
        raise ValueError('Missing or failed owner evidence')
    audit = query.get('frame_audit', {})
    counts = audit.get('counts')
    if not isinstance(counts, dict) or any(type(v) is not int or v < 0 for v in counts.values()):
        raise ValueError('Missing or invalid owner frame audit')
    if audit.get('unexpected') != [] or audit.get('can_errors') != []:
        raise ValueError('Owner reported unexpected or CAN error frames')
    if any(v and k not in ('state_query', 'mode_query', 'remote_frames') for k, v in counts.items()):
        raise ValueError('Owner audit contains non-query frames')
    controls = sum(counts.get(k, 0) for k in ('mit', 'enable', 'disable'))
    if (type(query.get('control_frames_transmitted')) is not int
            or query['control_frames_transmitted'] != controls or controls
            or counts.get('state_query', 0) <= 0 or counts.get('mode_query', 0) <= 0):
        raise ValueError('Owner query/control audit disagrees')
    if type(query.get('distinct_snapshots')) is not int or query['distinct_snapshots'] < 10:
        raise ValueError('Insufficient owner snapshots')
    for key in ('initial', 'final'):
        state = query.get(key, {})
        profile = diagnostic_profile(session=session, translation_m=.01, yaw_deg=1.,
                                     deadman_key='space', input_timeout_ns=100_000_000)
        # Historical validation, not a claim that closed sources are still live.
        validate_feedback(state, profile, max(state.get('axis_timestamp_ns', [0])))
    return dict(source='owner/summary.json frame_audit.counts', counts=counts,
                control_frames_transmitted=controls,
                mit_frames=counts.get('mit', 0), enable_frames=counts.get('enable', 0),
                disable_frames=counts.get('disable', 0), owner_can_opened=query['can_opened'])


@dataclass
class Dependencies:
    """Offline tests replace all external boundaries and retain their fixture label."""
    prepare: object = prepare_sources
    gui: object = run_tk
    validate_capture: object = validate_saved_capture
    monotonic: object = time.monotonic
    wall_ns: object = time.time_ns
    sleep: object = time.sleep
    timer: object = threading.Timer


def run_session(options, *, dependencies=None):
    injected = dependencies is not None
    dep = dependencies or Dependencies()
    duration = options.duration_s
    if type(duration) not in (int, float) or not math.isfinite(duration) or not 1 <= duration <= 30:
        raise ValueError('Duration must be finite and within 1-30 seconds, including startup')
    if not isinstance(options.prompt, str) or not options.prompt.strip():
        raise ValueError('Explicit nonempty prompt required')
    if threading.current_thread() is not threading.main_thread():
        raise ValueError('Run the local Tk session on the main thread')
    session = 'disabled_keyboard_'+uuid.uuid4().hex
    profile = diagnostic_profile(session=session, translation_m=options.translation_m,
        yaw_deg=options.yaw_deg, deadman_key=options.deadman_key,
        input_timeout_ns=options.input_timeout_ns)
    output = Path(options.output).resolve()
    if output.exists():
        raise FileExistsError(output)
    prepared = dep.prepare(options)
    output.mkdir(parents=True, exist_ok=False)
    result = dict(schema='disabled_keyboard_live_session_v1', passed=False, complete=False,
                  session=session, collection_soft_deadline_s=duration,
                  owner_fixed_query_deadline_s=75., cleanup_outside_collection_budget=True,
                  training_ready=False,
                  execution_eligible=False, requested_scope='disabled_query_camera_keyboard_intent',
                  dependency_injected=injected, error=None, cleanup_errors=[],
                  audit=None, query_owner=None, keyboard=None,
                  new_inference_requests=0,
                  inference_evidence='launcher_has_no_policy_request_path',
                  camera_timestamp_provenance='host_time_after_cv2_read_not_hardware_exposure_timestamp',
                  model_state_mapping='RegisteredCalibration diagnostic; metric precision unverified')
    write_json(output/'dependencies.json', prepared['evidence'])
    write_json(output/'profile.json', profile)
    owner = camera = producer = timer = None
    feedback = output/'owner/feedback_latest.json'
    stop = threading.Event()
    camera_done = threading.Event()
    state = dict(error=None, observation=None, snapshots=0, stale_publications=0)
    began = dep.monotonic()
    deadline = began+duration

    def stop_sources():
        stop.set()
        if owner is not None:
            owner.stop.set()  # Query stop only; never a robot disable/enable call.

    def check_feedback(path):
        value = json.loads(Path(path).read_text(encoding='utf-8'))
        validate_feedback(value, profile, dep.wall_ns())
        return value

    def fault():
        if state['error']:
            return state['error']
        if owner is None:
            return 'Keyboard ended before source startup'
        if dep.monotonic() >= deadline:
            return None  # Independent timer requests clean query stop; GUI time limit closes.
        problem = owner.fault()
        if problem:
            return str(problem)
        if camera_done.is_set():
            return 'Camera producer exited before session deadline'
        if state['observation'] is not None:
            try:
                validate_observation(dict(observation=state['observation']), profile, dep.wall_ns())
            except ObservationStaleError:
                # Readiness is owned by the GUI's unchanged 150 ms gate.
                # A late frame never becomes a nonzero keyboard intent.
                pass
            except Exception as exc:
                return 'Camera snapshot invalid: '+repr(exc)
        return None

    def produce():
        try:
            check_feedback(feedback)
            camera.start()
            while not stop.is_set() and dep.monotonic() < deadline:
                problem = owner.fault()
                if problem:
                    raise RuntimeError(str(problem))
                check_feedback(feedback)
                observation = camera.publish_once()
                if observation is not None:
                    try:
                        validate_observation(dict(observation=observation), profile, dep.wall_ns())
                    except ObservationStaleError:
                        # Persisted evidence remains unchanged, but startup and
                        # keyboard readiness cannot use an already stale sample.
                        state['stale_publications'] += 1
                    else:
                        state['observation'] = observation
                    state['snapshots'] += 1
                stop.wait(.02)
        except BaseException as exc:
            state['error'] = repr(exc)
            stop_sources()
        finally:
            try:
                camera.close()
            except BaseException as exc:
                result['cleanup_errors'].append('camera: '+repr(exc))
                state['error'] = state['error'] or 'Camera cleanup failed'
            camera_done.set()

    def start_sources():
        nonlocal owner, camera, producer, timer
        # Tk construction/rendering precedes all live resources and still counts
        # against the same collection deadline. Never start after that budget.
        if dep.monotonic() >= deadline:
            raise TimeoutError('Session deadline reached during GUI startup')
        owner = prepared['owner_factory'](options.manifest, output/'owner', session)
        timer = dep.timer(max(0., deadline-dep.monotonic()), stop_sources)
        timer.daemon = True
        timer.start()
        ready = owner.start()
        if (ready.get('ready') is not True or ready.get('session') != session
                or Path(ready['feedback_file']).resolve() != feedback or not feedback.is_file()):
            raise ValueError('Owner readiness source identity mismatch')
        check_feedback(feedback)
        if dep.monotonic() >= deadline:
            raise TimeoutError('Session deadline reached during owner startup')
        camera = prepared['camera_factory'](root=prepared['root'], geometry=options.geometry,
            feedback_file=feedback, directory=output/'pipeline/observations', session=session,
            prompt=options.prompt, feedback_reader=lambda:check_feedback(feedback),
            active_owner=False, source_mode='owner_frame_snapshot', record_main_video=False)
        producer = threading.Thread(target=produce, daemon=True, name='disabled-keyboard-cameras')
        producer.start()
        startup_deadline = min(deadline, dep.monotonic()+5.)
        while state['observation'] is None:
            problem = fault()
            if problem:
                raise RuntimeError(problem)
            if dep.monotonic() >= startup_deadline:
                raise TimeoutError('No fresh camera snapshot before startup/session deadline')
            dep.sleep(.01)
        if dep.monotonic() >= deadline:
            raise TimeoutError('Session deadline reached before keyboard readiness')

    try:
        result['keyboard'] = dep.gui(profile, output/'pipeline/observations', feedback,
                                    output/'keyboard', duration_s=deadline-dep.monotonic(),
                                    source_fault=fault, start_sources=start_sources)
        if result['keyboard'].get('complete') is not True:
            raise ValueError('Keyboard session did not complete')
        problem = fault()
        if problem:
            raise RuntimeError(problem)
    except BaseException as exc:
        result['error'] = repr(exc)
    finally:
        stop_sources()
        if timer is not None:
            try:
                timer.cancel()
                timer.join(timeout=1.)
            except BaseException as exc:
                result['cleanup_errors'].append('deadline timer: '+repr(exc))
        if producer is not None:
            # Existing RGBStream.close has a three-second bound per camera.
            producer.join(timeout=7.)
            if producer.is_alive():
                result['cleanup_errors'].append('Camera producer did not close within seven seconds')
        elif camera is not None:
            try:
                camera.close()
            except BaseException as exc:
                result['cleanup_errors'].append('camera: '+repr(exc))
        if owner is not None:
            try:
                result['query_owner'] = owner.close()
            except BaseException as exc:
                result['cleanup_errors'].append('owner: '+repr(exc))
        result['producer_snapshots'] = state['snapshots']
        result['producer_error'] = state['error']
        result['stale_publications'] = state['stale_publications']
        if result['keyboard'] is not None:
            result['observation_readiness'] = {key: result['keyboard'].get(key) for key in (
                'observation_pause_count', 'observation_recovery_count', 'observation_paused_ns',
                'ended_observation_paused', 'observation_freshness')}
        result['elapsed_including_cleanup_s'] = dep.monotonic()-began
    try:
        if result['query_owner'] is not None:
            result['audit'] = audit_owner(result['query_owner'], session)
        else:
            raise ValueError('Owner audit unavailable; control frame count unknown')
        if result['error'] or result['cleanup_errors'] or state['error']:
            raise ValueError('Session or cleanup did not complete cleanly')
        if not state['snapshots']:
            raise ValueError('No snapshots captured')
        result['capture_validation'] = dep.validate_capture(output, output/'saved_validation')
        if result['capture_validation'].get('passed') is not True:
            raise ValueError('Saved observation/original-owner-state join failed')
        result['passed'] = result['complete'] = True
    except BaseException as exc:
        result['validation_error'] = repr(exc)
    result['termination'] = ('cleanup_failed' if result['cleanup_errors'] else
                             'failed' if not result['passed'] else result['keyboard'].get('termination'))
    # A successful GUI file alone is never the combined run's success marker.
    result['evidence_sha256'] = {}
    try:
        result['evidence_sha256'] = {p.relative_to(output).as_posix():digest(p) for p in output.rglob('*') if p.is_file()}
    except Exception as exc:
        result['passed'] = result['complete'] = False
        result['evidence_error'] = repr(exc)
    write_json(output/'summary.json', result)
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('legacy-directory', 'manifest', 'geometry', 'output'):
        parser.add_argument('--'+name, type=Path, required=True)
    for name in ('manifest-sha256', 'geometry-sha256', 'deadman-key', 'prompt'):
        parser.add_argument('--'+name, required=True)
    for name in ('duration-s', 'translation-m', 'yaw-deg'):
        parser.add_argument('--'+name, type=float, required=True)
    parser.add_argument('--input-timeout-ms', type=int, required=True)
    parser.add_argument('--verify-only', action='store_true',
                        help='Check pinned files/dependencies only; no owner, camera or GUI is started')
    options = parser.parse_args(argv)
    options.input_timeout_ns = options.input_timeout_ms*1_000_000
    try:
        if options.verify_only:
            prepared = prepare_sources(options)
            result = dict(passed=True, scope='dependency_identity_only_not_live_readiness',
                          hardware_access=False, dependencies=prepared['evidence'])
        else:
            result = run_session(options)
    except Exception as exc:
        result = dict(passed=False, complete=False, error=repr(exc))
    print(json.dumps(result, ensure_ascii=False, allow_nan=False))
    return 0 if result.get('passed') else 2


if __name__ == '__main__':
    raise SystemExit(main())
