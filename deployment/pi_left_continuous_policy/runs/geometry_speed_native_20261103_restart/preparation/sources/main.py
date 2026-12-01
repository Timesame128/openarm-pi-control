"""连续策略任务入口、只读检查与离线记录工具。"""
import argparse
import json
import os
from pathlib import Path

from baseline import verify_manifest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    # 带电入口仅使用已绑定任务配置及授权的run-task-runtime。
    commands = parser.add_subparsers(dest='command', required=True)
    save_videos=commands.add_parser('save-videos',help='单独保存当前视频，后续运行不覆盖此副本')
    save_videos.add_argument('--output',type=Path,required=True)
    verify = commands.add_parser('verify-baseline', help='只读检查冻结源码与历史验收证据')
    verify.add_argument('--manifest', type=Path,
                        default=Path(__file__).with_name('baseline_manifest.json'))
    replay = commands.add_parser('replay-ingress', help='真实历史观测/响应按原时间轴接入滚动缓冲')
    stream = commands.add_parser('shadow-stream', help='已发布观测→冻结异步工作进程→滚动缓冲，无电机')
    cameras = commands.add_parser('shadow-cameras', help='真实双相机+已有唯一所有者反馈→异步推理→缓冲，无电机')
    reference = commands.add_parser('replay-reference', help='缓冲事件+历史实测反馈→连续关节参考，无电机')
    controller = commands.add_parser('replay-controller', help='因果参考→冻结控制组件→SDK字节，无CAN')
    controller.add_argument('--persistent-gripper',action='store_true',
                            help='将持续空载夹爪意图接入相同SDK审计链；不打开CAN')
    records=commands.add_parser('build-execution-records',help='贯通已有观测/预测/缓冲/参考/编码/反馈，不重跑控制')
    query=commands.add_parser('trace-action',help='按会话/序号/行查询模型动作去向，只读离线记录')
    for command in (records,query):
        command.add_argument('--manifest',type=Path,default=Path(__file__).with_name('baseline_manifest.json'))
    for name in ('recording','ingress-trace','controller-run','feedback-log','output'):
        records.add_argument('--'+name,type=Path,required=True)
    query.add_argument('--records',type=Path,required=True)
    query.add_argument('--session',required=True)
    query.add_argument('--sequence',type=int,required=True)
    query.add_argument('--row',type=int,required=True)
    query.add_argument('--output',type=Path)
    runtime=commands.add_parser('verify-runtime-offline',help='仅假设备验证启动/唯一所有者/停用/回程/记录生命周期，无CAN')
    runtime.add_argument('--manifest',type=Path,default=Path(__file__).with_name('baseline_manifest.json'))
    runtime.add_argument('--output',type=Path,required=True)
    native=commands.add_parser('preflight-can-readonly',help='真实can1只读模式/状态查询和帧审计，不使能或发送MIT')
    native.add_argument('--manifest',type=Path,default=Path(__file__).with_name('baseline_manifest.json'))
    native.add_argument('--output',type=Path,required=True)
    native.add_argument('--duration-s',type=float,default=3.)
    native_tests=commands.add_parser('verify-native-software',help='真实适配的替身I/O/字节一致性验收，不打开CAN')
    native_tests.add_argument('--manifest',type=Path,default=Path(__file__).with_name('baseline_manifest.json'))
    native_tests.add_argument('--output',type=Path,required=True)
    for prepare_name in ('prepare-task-runtime',):
        active_prepare=commands.add_parser(prepare_name,help='绑定任务配置、当前姿态和同一执行器，不打开设备')
        active_prepare.add_argument('--manifest',type=Path,default=Path(__file__).with_name('baseline_manifest.json'))
        for name in ('p1-review','pose-state','output'):active_prepare.add_argument('--'+name,type=Path,required=True)
        active_prepare.add_argument('--task',type=Path,required=True)
        active_prepare.add_argument('--scene-context',type=Path)
    for name in ('verify-task-runtime-offline','run-task-runtime'):
        cmd=commands.add_parser(name,help='任务假设备联调' if name.startswith('verify') else '仅凭已审批具体范围/现场授权运行一次，不自动重试')
        cmd.add_argument('--preparation',type=Path,required=True);cmd.add_argument('--output',type=Path,required=True)
        cmd.add_argument('--manifest',type=Path,default=Path(__file__).with_name('baseline_manifest.json'))
        if name=='run-task-runtime':
            cmd.add_argument('--authorization',type=Path,required=True);cmd.add_argument('--endpoint',default='ws://127.0.0.1:18901')
            cmd.add_argument('--record-main-video',action='store_true',default=True,help='默认记录并覆盖videos/latest中的上一轮视频')
    p1b=commands.add_parser('verify-scoped-runtime-offline',help='P1b实际控制器计算/当前姿态/回程离线整合，假设备且禁止硬件I/O')
    p1b.add_argument('--manifest',type=Path,default=Path(__file__).with_name('baseline_manifest.json'))
    p1b.add_argument('--p1-review',type=Path,required=True)
    p1b.add_argument('--output',type=Path,required=True)
    p1=commands.add_parser('review-p1-offline',help='只用既有P0.4c记录检查连续参考/模型负载/扫掠碰撞，不访问设备或模型')
    p1.add_argument('--manifest',type=Path,default=Path(__file__).with_name('baseline_manifest.json'))
    p1.add_argument('--recording',type=Path,required=True)
    p1.add_argument('--scene',type=Path,required=True)
    p1.add_argument('--output',type=Path,required=True)
    live_shadow=commands.add_parser('shadow-native-cameras',help='唯一can1查询发布者+实时双相机→真实模型→滚动shadow，无电机控制')
    live_shadow.add_argument('--manifest',type=Path,default=Path(__file__).with_name('baseline_manifest.json'))
    live_shadow.add_argument('--geometry',type=Path,required=True)
    live_shadow.add_argument('--prompt',required=True)
    live_shadow.add_argument('--endpoint',default='ws://127.0.0.1:18901')
    live_shadow.add_argument('--output',type=Path,required=True)
    live_shadow.add_argument('--duration-s',type=float,default=12.)
    live_shadow.add_argument('--max-requests',type=int,default=5)
    live_shadow.add_argument('--diagnostic-max-age-ms',type=int,required=True)
    live_shadow.add_argument('--capture-only',action='store_true',help='最多5秒只核对实时相机/状态，不连接模型，不能标记P0.4c完成')
    for command in (reference,controller):
        command.add_argument('--manifest', type=Path,
                             default=Path(__file__).with_name('baseline_manifest.json'))
        for name in ('ingress-trace','feedback-log','geometry','calibration','output'):
            command.add_argument('--'+name,type=Path,required=True)
    for command in (replay, stream, cameras):
        command.add_argument('--manifest', type=Path,
                             default=Path(__file__).with_name('baseline_manifest.json'))
        command.add_argument('--output', type=Path, required=True)
        command.add_argument('--diagnostic-max-age-ms', type=int, required=True,
                             help='显式软件诊断年龄阈值，不是原生动作硬件授权')
    replay.add_argument('--recording', type=Path, required=True)
    stream.add_argument('--observations', type=Path, required=True)
    for command in (stream, cameras):
        command.add_argument('--session', required=True)
        command.add_argument('--endpoint', default='ws://127.0.0.1:18901')
        command.add_argument('--duration-s', type=float, default=12.)
        command.add_argument('--max-requests', type=int, default=3)
    cameras.add_argument('--feedback-file', type=Path, required=True)
    cameras.add_argument('--geometry', type=Path, required=True)
    cameras.add_argument('--prompt', required=True)
    args = parser.parse_args()
    if args.command=='save-videos':
        from video_recording import save_latest_videos
        print(json.dumps(save_latest_videos(args.output),ensure_ascii=False));return 0
    if args.command in ('prepare-task-runtime','verify-task-runtime-offline','run-task-runtime'):
        # Tiny IK matrices must not compete with camera/record threads through
        # a multi-thread BLAS pool. Set before importing NumPy/SciPy locally.
        for name in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):
            os.environ[name]='1'
    try:
        result = verify_manifest(args.manifest)
        if result['passed'] and args.command=='prepare-task-runtime':
            from active_runtime import prepare_active_runtime
            result=prepare_active_runtime(args.manifest,args.p1_review,args.pose_state,args.output,
                task_configuration=args.task,scene_context=args.scene_context)
        elif result['passed'] and args.command=='verify-task-runtime-offline':
            from verify_task_runtime import verify_task_runtime
            result=verify_task_runtime(args.preparation,args.output)
        elif result['passed'] and args.command=='run-task-runtime':
            from active_runtime import run_active_runtime
            result=run_active_runtime(preparation=args.preparation,output=args.output,authorization=args.authorization,endpoint=args.endpoint,expected_kind='task',record_main_video=args.record_main_video)
            from video_recording import finish_latest_comparison
            try:
                result['video_comparison']=finish_latest_comparison(preparation=args.preparation,runtime=args.output,result=result)
            except (OSError,ValueError,RuntimeError) as exc:
                result['video_comparison']=dict(passed=False,error=repr(exc))
            (args.output/'summary.json').write_text(json.dumps(result,indent=2,ensure_ascii=False))
        elif result['passed'] and args.command=='verify-scoped-runtime-offline':
            from verify_scoped_runtime import verify_scoped_runtime
            result=verify_scoped_runtime(args.manifest,args.p1_review,args.output)
        elif result['passed'] and args.command=='review-p1-offline':
            from p1_review import review_p1
            result=review_p1(manifest=args.manifest,recording=args.recording,scene=args.scene,output=args.output)
        elif result['passed'] and args.command=='shadow-native-cameras':
            from native_camera_shadow import native_camera_shadow
            result=native_camera_shadow(manifest=args.manifest,geometry=args.geometry,prompt=args.prompt,
                endpoint=args.endpoint,output=args.output,duration_s=args.duration_s,max_requests=args.max_requests,
                diagnostic_max_age_ns=args.diagnostic_max_age_ms*1_000_000,capture_only=args.capture_only)
        elif result['passed'] and args.command=='verify-native-software':
            from verify_native_software import verify_native_software
            result=verify_native_software(manifest=args.manifest,output=args.output)
        elif result['passed'] and args.command=='preflight-can-readonly':
            from can_preflight import preflight_can_readonly
            result=preflight_can_readonly(manifest=args.manifest,output=args.output,duration_s=args.duration_s)
        elif result['passed'] and args.command=='verify-runtime-offline':
            from verify_runtime import verify_runtime
            result=verify_runtime(args.output,args.manifest)
        elif result['passed'] and args.command=='build-execution-records':
            from execution_records import build_execution_records
            result=build_execution_records(recording=args.recording,ingress_trace=args.ingress_trace,
                controller_run=args.controller_run,feedback_log=args.feedback_log,output=args.output)
        elif result['passed'] and args.command=='trace-action':
            from execution_records import trace_action
            result=trace_action(args.records,session=args.session,sequence=args.sequence,row=args.row,output=args.output)
        elif result['passed'] and args.command in ('replay-reference','replay-controller'):
            if args.command=='replay-reference':
                from reference_replay import replay_reference as replay_function
            else:
                from controller_replay import replay_controller as replay_function
            extra={'persistent_gripper':args.persistent_gripper} if args.command=='replay-controller' else {}
            result = replay_function(manifest=args.manifest, ingress_trace=args.ingress_trace,
                feedback_log=args.feedback_log, geometry=args.geometry,
                calibration=args.calibration, output=args.output,**extra)
        elif result['passed'] and args.command != 'verify-baseline':
            if not 50 <= args.diagnostic_max_age_ms <= 2000:
                raise ValueError('Diagnostic age must be explicitly bounded to 50–2000ms')
            # 通过原始组件身份检查后才加载软件接入层；仍不导入 SDK/执行器。
            from shadow_pipeline import replay_recording, stream_observations
            age = args.diagnostic_max_age_ms*1_000_000
            if args.command == 'replay-ingress':
                result = replay_recording(args.recording, args.output, age)
            elif args.command == 'shadow-stream':
                result = stream_observations(manifest=args.manifest,
                    observations=args.observations, session=args.session,
                    endpoint=args.endpoint, output=args.output,
                    duration_s=args.duration_s, max_requests=args.max_requests,
                    diagnostic_max_age_ns=age)
            else:
                from camera_source import camera_shadow
                result = camera_shadow(manifest=args.manifest, geometry=args.geometry,
                    feedback_file=args.feedback_file, session=args.session, prompt=args.prompt,
                    endpoint=args.endpoint, output=args.output, duration_s=args.duration_s,
                    max_requests=args.max_requests, diagnostic_max_age_ns=age)
    except (OSError, ValueError, KeyError, TypeError, RuntimeError, ImportError) as exc:
        result = dict(passed=False, error=str(exc), hardware_control=False,
                      execution_eligible=False, actions_executed=0, can_opened=False)
    print(json.dumps(result, ensure_ascii=False))
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
