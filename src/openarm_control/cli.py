"""OpenArm control: baseline review, preparation, one authorized run and video export."""
import argparse
import json
import os
from pathlib import Path

from openarm_control.paths import CONFIG_ROOT
from openarm_control.validation.baseline import verify_manifest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    baseline = commands.add_parser('verify-baseline', help='Check frozen dependency hashes without hardware I/O')
    baseline.add_argument('--robot-root', type=Path, help='Optional relocated frozen dependency root')
    query = commands.add_parser('preflight-can-readonly', help='Query CAN state without enabling motors')
    query.add_argument('--output', type=Path, required=True)
    query.add_argument('--duration-s', type=float, default=3.)
    prepare = commands.add_parser('prepare-task-runtime', help='Bind reviewed task inputs; no hardware I/O')
    for name in ('p1-review', 'pose-state', 'output', 'task'):
        prepare.add_argument('--'+name, type=Path, required=True)
    prepare.add_argument('--scene-context', type=Path)
    run = commands.add_parser('run-task-runtime', help='Run one prepared task with its explicit authorization')
    for name in ('preparation', 'output', 'authorization'):
        run.add_argument('--'+name, type=Path, required=True)
    run.add_argument('--endpoint', default='ws://127.0.0.1:18901')
    run.add_argument('--record-main-video', action='store_true', default=True)
    save = commands.add_parser('save-videos', help='Preserve the latest video in a separate directory')
    save.add_argument('--output', type=Path, required=True)
    for command in (baseline, query, prepare, run):
        command.add_argument('--manifest', type=Path, default=CONFIG_ROOT/'baseline_manifest.json')
    args = parser.parse_args()
    if args.command == 'save-videos':
        from openarm_control.recording.video_recording import save_latest_videos
        print(json.dumps(save_latest_videos(args.output), ensure_ascii=False))
        return 0
    for name in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):
        os.environ[name] = '1'
    try:
        override = {'robot_root': args.robot_root} if args.command == 'verify-baseline' else {}
        result = verify_manifest(args.manifest, **override)
        if result['passed'] and args.command == 'prepare-task-runtime':
            from openarm_control.runtime.active_runtime import prepare_active_runtime
            result = prepare_active_runtime(args.manifest, args.p1_review, args.pose_state, args.output,
                task_configuration=args.task, scene_context=args.scene_context)
        elif result['passed'] and args.command == 'preflight-can-readonly':
            from openarm_control.hardware.can_preflight import preflight_can_readonly
            result = preflight_can_readonly(manifest=args.manifest, output=args.output, duration_s=args.duration_s)
        elif result['passed'] and args.command == 'run-task-runtime':
            from openarm_control.runtime.active_runtime import run_active_runtime
            from openarm_control.recording.video_recording import finish_latest_comparison
            result = run_active_runtime(preparation=args.preparation, output=args.output,
                authorization=args.authorization, endpoint=args.endpoint,
                expected_kind='task', record_main_video=args.record_main_video)
            try:
                result['video_comparison'] = finish_latest_comparison(
                    preparation=args.preparation, runtime=args.output, result=result)
            except (OSError, ValueError, RuntimeError) as exc:
                result['video_comparison'] = dict(passed=False, error=repr(exc))
            (args.output/'summary.json').write_text(json.dumps(result, indent=2, ensure_ascii=False))
    except Exception as exc:
        result = dict(passed=False, error=repr(exc))
    print(json.dumps(result, indent=2, ensure_ascii=False))
    return 0 if result['passed'] else 2
