"""观测快照生产者：绑定图像、状态与原始身份；不含 CAN 或电机 API。"""
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path
import time


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def integer(value, name):
    if type(value) is not int or value < 0:
        raise ValueError(name + ' must be a nonnegative integer')
    return value


@dataclass(frozen=True)
class Observation:
    session: str
    sequence: int
    generation: int
    observation_ns: int
    created_ns: int
    input_path: Path
    payload_sha256: str
    prompt: str
    source_mode: str

    def __post_init__(self):
        if not isinstance(self.session, str) or not self.session:
            raise ValueError('Missing producer session')
        for key in ('sequence', 'generation', 'observation_ns', 'created_ns'):
            integer(getattr(self, key), key)
        if self.created_ns < self.observation_ns:
            raise ValueError('Snapshot predates its source')
        if not isinstance(self.prompt, str) or not self.prompt.strip():
            raise ValueError('Missing task prompt')
        if len(self.payload_sha256) != 64:
            raise ValueError('Missing immutable payload hash')

    def identity(self):
        return {k:getattr(self, k) for k in
                ('session', 'sequence', 'generation', 'observation_ns')}

    def request(self, queued_ns):
        return self.identity() | dict(input_path=str(self.input_path),
                                     prompt=self.prompt, queued_ns=queued_ns)


def validate_payload(path):
    """沿用既有 policy_worker 的 NPZ 格式，禁止 pickle 和非有限状态。"""
    import numpy as np
    with np.load(path, allow_pickle=False) as z:
        for key in ('main_rgb', 'wrist_rgb'):
            image = z[key]
            if (image.dtype != np.uint8 or image.ndim != 3 or image.shape[2] != 3
                    or not all(16 <= x <= 2048 for x in image.shape[:2])):
                raise ValueError('Expected bounded HWC uint8 RGB: ' + key)
        for key in ('model_state', 'raw_motor_rad'):
            state = z[key]
            if state.shape != (8,) or not np.isfinite(state).all():
                raise ValueError('Expected eight finite state values: ' + key)


def publish_snapshot(directory, *, session, sequence, generation, prompt,
                     main_frame, wrist_frame, state_timestamp_ns,
                     model_state, raw_motor_rad, created_ns=None,
                     source_mode='owner_frame_snapshot'):
    """上游相机/唯一反馈所有者调用此函数，不创建第二个 CAN 读取者。

    frame 是 (原始时间戳, RGB数组)。两图和状态中最早的时间戳成为
    observation_ns，绝不能用打包、发请求或模型返回时间来替代。
    """
    import numpy as np
    if source_mode not in ('owner_frame_snapshot', 'synthetic_protocol_fixture'):
        raise ValueError('Unknown observation provenance')
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    stamps = []
    for value in (main_frame[0], wrist_frame[0], state_timestamp_ns):
        if isinstance(value, np.integer):
            value = int(value)
        stamps.append(integer(value, 'source_timestamp'))
    created_ns = time.time_ns() if created_ns is None else created_ns
    integer(created_ns, 'created_ns')
    if max(stamps) > created_ns:
        raise ValueError('Future source frame')
    if max(stamps)-min(stamps) > 150_000_000:
        raise ValueError('Sensor spread exceeds diagnostic 150ms snapshot envelope')
    path = directory/f'request_{integer(sequence, "sequence")}.npz'
    # 每个观测文件只创建一次；后台推理读取期间不能覆盖它。
    with path.open('xb') as f:
        np.savez(f, main_rgb=main_frame[1], wrist_rgb=wrist_frame[1],
                 model_state=np.asarray(model_state), raw_motor_rad=np.asarray(raw_motor_rad))
    validate_payload(path)
    obs = Observation(session, sequence, generation, min(stamps), created_ns,
                      path.resolve(), sha256(path), prompt, source_mode)
    value = obs.identity() | dict(created_ns=obs.created_ns,
        input_file=path.name, payload_sha256=obs.payload_sha256, prompt=prompt,
        source_mode=obs.source_mode, source_timestamps_ns=stamps)
    temporary = directory/f'observation_{sequence}.pending'
    with temporary.open('x', encoding='utf-8') as f:
        json.dump(value, f, ensure_ascii=False)
    destination = directory/f'observation_{sequence}.json'
    # 发布完整元数据前已写完并校验 NPZ；读者只扫描最终 .json 文件。
    if destination.exists():
        raise FileExistsError(destination)
    temporary.rename(destination)
    return obs


def read_published(path):
    path = Path(path)
    d = json.loads(path.read_text(encoding='utf-8'))
    if path.name != f'observation_{integer(d["sequence"], "sequence")}.json':
        raise ValueError('Snapshot filename and sequence disagree')
    name = d['input_file']
    if name != f'request_{integer(d["sequence"], "sequence")}.npz':
        raise ValueError('Unexpected snapshot payload path')
    source = (path.parent/name).resolve()
    if source.parent != path.parent.resolve():
        raise ValueError('Snapshot escaped producer directory')
    if sha256(source) != d['payload_sha256']:
        raise ValueError('Published observation payload changed')
    validate_payload(source)
    stamps = d['source_timestamps_ns']
    if (len(stamps) != 3 or any(type(x) is not int or x < 0 for x in stamps)
            or min(stamps) != d['observation_ns']
            or max(stamps) > d['created_ns']
            or max(stamps)-min(stamps) > 150_000_000):
        raise ValueError('Snapshot source timestamps changed')
    return Observation(d['session'], d['sequence'], d['generation'], d['observation_ns'],
                       d['created_ns'], source, d['payload_sha256'], d['prompt'], d['source_mode'])
