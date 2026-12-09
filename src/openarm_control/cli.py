"""OpenArm control: baseline review, preparation, one authorized run and video export."""
import argparse
import json
import os
import sys
from pathlib import Path

from openarm_control.validation.baseline import verify_manifest
from openarm_control.runtime.review_inputs import FIELD_REVIEW
from openarm_control.validation.field_diagnostics import FIELD_COMMANDS, default_policy_manifest, field_manifest, run_field_command


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    baseline = commands.add_parser('verify-baseline', help='Check frozen dependency hashes without hardware I/O')
    baseline.add_argument('--robot-root', type=Path, help='Optional relocated frozen dependency root')
    query = commands.add_parser('preflight-can-readonly', help='Query CAN state without enabling motors')
    query.add_argument('--output', type=Path, required=True)
    query.add_argument('--duration-s', type=float, default=3.)
    prepare = commands.add_parser('prepare-task-runtime', help='Bind reviewed task inputs; no hardware I/O')
    prepare.add_argument('--p1-review', type=Path, default=FIELD_REVIEW, help='P1 model review directory (default: installed field qualification)')
    for name in ('pose-state', 'output', 'task'):
        prepare.add_argument('--'+name, type=Path, required=True)
    prepare.add_argument('--scene-context', type=Path)
    run = commands.add_parser('run-task-runtime', help='Run one prepared task with its explicit authorization')
    for name in ('preparation', 'output', 'authorization'):
        run.add_argument('--'+name, type=Path, required=True)
    run.add_argument('--endpoint', default='ws://127.0.0.1:18901')
    run.add_argument('--record-main-video', action='store_true', default=True)
    save = commands.add_parser('save-videos', help='Preserve the latest video in a separate directory')
    save.add_argument('--output', type=Path, required=True)
    pack = commands.add_parser('pack-episode', help='Archive declared teacher commands and saved observations; no devices')
    for name in ('observations', 'actions', 'output'):
        pack.add_argument('--'+name, type=Path, required=True)
    pack.add_argument('--episode-id', required=True)
    pack.add_argument('--task', required=True)
    pack.add_argument('--outcome', choices=('success', 'failure', 'aborted', 'unknown'), default='unknown')
    check_episode = commands.add_parser('verify-episode', help='Verify an offline demonstration archive')
    check_episode.add_argument('--episode', type=Path, required=True)
    replay = commands.add_parser('replay-episode', help='Render a read-only dual-camera HTML viewer, not robot playback')
    replay.add_argument('--episode', type=Path, required=True)
    replay.add_argument('--output', type=Path, required=True)
    replay.add_argument('--max-frames', type=int, default=200)
    keyboard = commands.add_parser('replay-keyboard', help='Replay saved keyboard events into an offline episode; no live controls')
    for name in ('observations', 'events', 'samples', 'profile', 'output'):
        keyboard.add_argument('--'+name, type=Path, required=True)
    keyboard.add_argument('--episode-id', required=True)
    keyboard.add_argument('--task', required=True)
    keyboard.add_argument('--outcome', choices=('success', 'failure', 'aborted', 'unknown'), default='unknown')
    dora_replay = commands.add_parser('replay-dora-collection', help='Replay saved Dora-compatible collection commands; no devices')
    for name in ('observations', 'events', 'profile', 'output'):
        dora_replay.add_argument('--'+name, type=Path, required=True)
    dora_replay.add_argument('--episode-id', required=True)
    dora_replay.add_argument('--task', required=True)
    for name, description in FIELD_COMMANDS.items():
        commands.add_parser(name, help=description, add_help=False)
    if len(sys.argv) > 1 and sys.argv[1] in FIELD_COMMANDS:
        return run_field_command(sys.argv[1])
    for command in (baseline, query, prepare, run):
        command.add_argument('--manifest', type=field_manifest, default=default_policy_manifest())
    args = parser.parse_args()
    if args.command == 'save-videos':
        from openarm_control.recording.video_recording import save_latest_videos
        print(json.dumps(save_latest_videos(args.output), ensure_ascii=False))
        return 0
    if args.command in ('pack-episode', 'verify-episode', 'replay-episode', 'replay-keyboard', 'replay-dora-collection'):
        from openarm_control.recording.demonstrations import pack_episode, validate_episode, render_replay
        try:
            if args.command == 'replay-dora-collection':
                from openarm_control.sensing.dora_collection import replay_dora_collection
                result = replay_dora_collection(args.observations, args.events, args.profile,
                    args.output, episode_id=args.episode_id, task=args.task)
            elif args.command == 'replay-keyboard':
                from openarm_control.sensing.keyboard_teacher import replay_keyboard_events
                result = replay_keyboard_events(args.observations, args.events, args.samples, args.profile,
                    args.output, episode_id=args.episode_id, task=args.task, outcome=args.outcome)
            elif args.command == 'pack-episode':
                result = pack_episode(args.observations, args.actions, args.output,
                    episode_id=args.episode_id, task=args.task, outcome=args.outcome)
            elif args.command == 'verify-episode':
                result = validate_episode(args.episode)
            else:
                result = render_replay(args.episode, args.output, max_frames=args.max_frames)
        except Exception as exc:
            result = dict(passed=False, error=repr(exc), hardware_access=False)
        print(json.dumps(result, indent=2, ensure_ascii=False))
        return 0 if result['passed'] else 2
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
