"""无电机接入运行器：历史原时间轴回放，或已发布观测的在线异步消费。"""
from collections import Counter
from dataclasses import replace
import json
from pathlib import Path
import shutil
import time

from openarm_control.policy.async_worker import AsyncWorker
from openarm_control.policy.ingress import PolicyIngress
from openarm_control.sensing.observations import Observation, read_published, sha256, validate_payload

PERIOD_NS = 50_000_000


def _shadow_buffer_drained(pipeline):
    # 旧active可能刚过期而新pending尚待下一个tick切入；这时绝不能结束。
    buffer=pipeline.buffer
    return buffer.pending is None and (buffer.active is None or buffer.row==10)


class Trace:
    def __init__(self, output):
        self.output = Path(output)
        self.output.mkdir(parents=True, exist_ok=False)
        self.file = (self.output/'ingress_trace.jsonl').open('x', encoding='utf-8')
        self.counts = Counter()
        self.action_rows = []

    def write(self, value):
        self.file.write(json.dumps(value, ensure_ascii=False, allow_nan=False)+'\n')
        self.counts[value['kind']] += 1
        if value['kind'] == 'action_shadow':
            self.action_rows.append((value['sequence'], value['row']))

    def finish(self, summary):
        self.file.close()
        summary.update(events=dict(self.counts), shadow_action_rows=len(self.action_rows),
                       shadow_actions_are_unique=len(self.action_rows)==len(set(self.action_rows)),
                       hardware_control=False, execution_eligible=False, actions_executed=0,
                       can_opened=False, current_motor_status_read=False,
                       native_actuator_integrated=False)
        with (self.output/'summary.json').open('x', encoding='utf-8') as f:
            json.dump(summary, f, ensure_ascii=False, indent=2, allow_nan=False)
        return summary


def replay_recording(recording, output, diagnostic_max_age_ns):
    """复用真实观测、世代与响应，不重新推理，也不把历史时间改成现在。"""
    import numpy as np
    recording = Path(recording)
    original = json.loads((recording/'summary.json').read_text())
    receipts = original['policy_responses']
    if not receipts or any('error' in r for r in receipts):
        raise ValueError('Expected archived successful protocol responses')
    sessions = {r['session'] for r in receipts}
    if len(sessions) != 1 or None in sessions:
        raise ValueError('Replay requires real recorded session identity')
    events = {r['sequence']:r for r in
              map(json.loads, (recording/'observation_events.jsonl').read_text().splitlines())
              if r.get('event') == 'observation'}
    pipeline = PolicyIngress(sessions.pop(), diagnostic_max_age_ns=diagnostic_max_age_ns)
    trace = Trace(output)
    summary = dict(passed=False, mode='archived_real_observation_and_stdio_replay',
                   clock_mode='original_archived_timestamps_virtual_clock',
                   recording=str(recording), original_summary_sha256=sha256(recording/'summary.json'),
                   source_chunks=0, original_rows_loaded=0, new_inference_requests=0,
                   live_images_captured=0, error=None)
    cursor = None
    admissions = []

    def tick_before(limit):
        nonlocal cursor
        while cursor < limit:
            trace.write(pipeline.tick(cursor))
            cursor += PERIOD_NS

    try:
        for receipt in receipts:
            seq = receipt['sequence']
            event = events[seq]
            if event['oldest_source_ns'] != receipt['observation_ns']:
                raise ValueError('Archived observation/response timestamp mismatch')
            payload = recording/f'request_{seq}.npz'
            validate_payload(payload)
            obs = Observation(receipt['session'], seq, receipt['generation'],
                receipt['observation_ns'], event['created_ns'], payload.resolve(),
                sha256(payload), '[archived response: prompt not reissued]', 'archived_real_observation')
            # 原记录保留了 producer_to_worker 时长，恢复当时排队时间。
            # 这是历史时间轴重建，不是一次新请求，也不改观测或返回时间。
            queued = receipt['worker_read_ns']-round(receipt['producer_to_worker_ms']*1e6)
            if cursor is None:
                cursor = queued
            tick_before(queued)
            request = pipeline.register(obs, queued)
            trace.write(dict(kind='request_registered', **request,
                             queued_time_provenance='recorded_worker_read_minus_recorded_queue_delay',
                             hardware_control=False, execution_eligible=False, actions_executed=0))
            tick_before(receipt['received_ns'])
            actions = np.load(recording/f'actions_{seq}.npy', allow_pickle=False)
            admission = pipeline.accept(receipt, actions.tolist(), receipt['received_ns'])
            trace.write(admission)
            admissions.append(admission)
            summary['source_chunks'] += 1
            summary['original_rows_loaded'] += len(actions)
        tick_before(receipts[-1]['received_ns']+diagnostic_max_age_ns+PERIOD_NS)
        summary.update(passed=pipeline.accepted > 0 and pipeline.pending is None and bool(trace.action_rows),
                       admitted_chunks=pipeline.accepted, rejected_chunks=pipeline.rejected,
                       admissions=admissions, generation_ids=sorted({r['generation'] for r in receipts}),
                       diagnostic_max_source_age_ns=diagnostic_max_age_ns,
                       scope='identity_and_buffer_only_no_ik_collision_load_or_actuator_admission')
    except Exception as exc:
        summary['error'] = repr(exc)
    return trace.finish(summary)


def stream_observations(*, manifest, observations, session, endpoint, output,
                        duration_s, max_requests, diagnostic_max_age_ns,
                        command_factory=None, producer_fault=None):
    """在线入口：上游发布快照，此处只启动冻结模型客户端，不读取 CAN。

    command_factory 仅供进程协议测试注入假工作进程；CLI 固定使用冻结的
    policy_worker.py。相机/唯一反馈所有者通过 publish_snapshot 供给观测。
    """
    if not 1 <= duration_s <= 30 or not 1 <= max_requests <= 20:
        raise ValueError('Bounded software run required')
    manifest = Path(manifest)
    config = json.loads(manifest.read_text())
    observations = Path(observations).resolve()
    if not observations.is_dir():
        raise FileNotFoundError('Missing producer snapshot directory')
    trace = Trace(output)
    pipeline = PolicyIngress(session, diagnostic_max_age_ns=diagnostic_max_age_ns)
    root = Path(config['robot_root'])
    command = [str(root/'pi_checkpoint_bridge_20261019/.venv/bin/python'), '-u',
               str(root/config['accepted_control']['source_directory']/'policy_worker.py'),
               '--endpoint', endpoint, '--run', str(trace.output.resolve()), '--compression', 'none']
    if command_factory is not None:
        command = command_factory(trace.output.resolve())
    worker = None
    summary = dict(passed=False, mode='published_observation_async_worker_shadow',
                   clock_mode='current_host_clock_no_timestamp_rewrite',
                   source_observations=str(observations), endpoint=endpoint,
                   new_inference_requests=0, responses=0, live_capture_by_runner=False,
                   observed_sequence_ids=[], rejected_observations=[], error=None)
    last_seen = -1
    started = time.monotonic()
    next_tick = started
    last_tick_ns = None
    gaps = []
    handshake_recorded=False
    try:
        worker = AsyncWorker(command, trace.output/'policy_worker.stderr.log')
        while time.monotonic()-started < duration_s:
            if producer_fault is not None and producer_fault():
                raise RuntimeError('Observation producer failed: '+str(producer_fault()))
            response = worker.poll()
            if worker.ready.is_set() and not handshake_recorded:
                trace.write(dict(kind='worker_handshake',metadata=worker.metadata,received_ns=time.time_ns()))
                handshake_recorded=True
            if response is not None:
                seq = response['sequence']
                import numpy as np
                actions = np.load(trace.output/f'actions_{seq}.npy', allow_pickle=False)
                # 保存完整协议回执和原动作块，后续可以逐行独立核对缓冲而不重新推理。
                trace.write(dict(kind='response_received',receipt=response,original_actions=actions.tolist(),
                    actions_sha256=sha256(trace.output/f'actions_{seq}.npy'),handled_ns=time.time_ns()))
                admission = pipeline.accept(response, actions.tolist(), time.time_ns())
                trace.write(admission)
                summary['responses'] += 1
            if worker.ready.is_set() and pipeline.pending is None and summary['new_inference_requests'] < max_requests:
                candidates = []
                for path in observations.glob('observation_*.json'):
                    number = path.stem[len('observation_'):]
                    if number.isdigit() and int(number) > last_seen:
                        candidates.append((int(number), path))
                if candidates:
                    # 有新帧时取最新的一份，不把网络等待期间积压的旧观测排队发送。
                    number, path = max(candidates)
                    last_seen = number
                    obs = read_published(path)
                    destination = trace.output/f'worker_request_{obs.sequence}.npz'
                    with obs.input_path.open('rb') as src, destination.open('xb') as dst:
                        shutil.copyfileobj(src, dst)
                    obs = replace(obs, input_path=destination.resolve())
                    try:
                        request = pipeline.register(obs, time.time_ns())
                    except ValueError as exc:
                        summary['rejected_observations'].append(dict(sequence=number, reason=str(exc)))
                    else:
                        worker.send(request)
                        trace.write(dict(kind='request_registered', **request,
                                         payload_sha256=obs.payload_sha256,
                                         hardware_control=False, execution_eligible=False, actions_executed=0))
                        summary['new_inference_requests'] += 1
                        summary['observed_sequence_ids'].append(obs.sequence)
            mono = time.monotonic()
            now = time.time_ns()
            if mono >= next_tick and (last_tick_ns is None or now-last_tick_ns >= PERIOD_NS):
                trace.write(dict(pipeline.tick(now),request_inflight=pipeline.pending is not None))
                if last_tick_ns is not None:
                    gaps.append(now-last_tick_ns)
                last_tick_ns = now
                # 漏周期不补发。网络读取在后台线程；此循环不等待模型返回。
                next_tick = mono+.05
            if (summary['new_inference_requests'] >= max_requests and pipeline.pending is None
                    and _shadow_buffer_drained(pipeline)):
                break
            time.sleep(.002)
        summary.update(passed=summary['responses'] == summary['new_inference_requests'] > 0
                       and pipeline.accepted > 0 and pipeline.pending is None and bool(trace.action_rows),
                       admitted_chunks=pipeline.accepted, rejected_chunks=pipeline.rejected,
                       pending_request_at_end=pipeline.pending is not None,
                       maximum_shadow_tick_gap_ms=max(gaps)/1e6 if gaps else None,
                       diagnostic_max_source_age_ns=diagnostic_max_age_ns,
                       scope='software_stdio_and_buffer_only_not_realtime_actuator_validation')
    except Exception as exc:
        summary['error'] = repr(exc)
    finally:
        # 即使到达时长上限/失败，也显式保存未消费尾段；入队不等于已经消费。
        b=pipeline.buffer
        terminal=dict(kind='shadow_run_end',event_time_ns=time.time_ns(),
            pending_request=pipeline.pending is not None,
            pending_prediction_sequence=b.pending.sequence if b.pending is not None else None,
            active_sequence=b.active.sequence if b.active is not None else None,
            active_next_row=b.row,buffer_drained=_shadow_buffer_drained(pipeline))
        trace.write(terminal)
        summary['buffer_terminal_state']=terminal
        if worker is not None:
            worker.close()
            summary['worker_returncode_after_close'] = worker.process.returncode
            summary['worker_alive_after_close'] = worker.process.poll() is None
    return trace.finish(summary)
