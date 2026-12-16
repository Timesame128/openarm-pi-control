"""异步响应到滚动缓冲的身份/时序接入口；只产生 shadow 事件。"""
from dataclasses import dataclass
from openarm_control.sensing.observations import Observation, integer, sha256
from openarm_control.policy.buffer_binding import load_buffer

CHECKPOINT = '/root/autodl-tmp/openpi/checkpoints/fullft-seed42/299999'


def verify_model(metadata):
    if (not isinstance(metadata, dict) or metadata.get('checkpoint') != CHECKPOINT
            or metadata.get('num_steps') != 10):
        raise ValueError('Unexpected checkpoint or inference configuration')


@dataclass(frozen=True)
class Pending:
    observation: Observation
    queued_ns: int


class PolicyIngress:
    def __init__(self, session, *, diagnostic_max_age_ns,
                 diagnostic_dispatch_age_ns=150_000_000,on_admitted=None):
        frozen = load_buffer()
        self.chunk_type = frozen.Chunk
        self.buffer = frozen.RollingShadow(session, diagnostic_max_age_ns=diagnostic_max_age_ns)
        self.session = session
        self.max_age = diagnostic_max_age_ns
        self.dispatch_age = diagnostic_dispatch_age_ns
        self.pending = None
        self.last_sequence = self.last_source = self.last_generation = -1
        self.identities = {}
        self.accepted = self.rejected = 0
        self.on_admitted=on_admitted

    def register(self, observation, queued_ns):
        """先登记真实请求，再允许响应；禁止响应自己声明一个新身份。"""
        integer(queued_ns, 'queued_ns')
        if self.pending is not None:
            raise ValueError('Only one policy request may be in flight')
        if (observation.session != self.session or observation.sequence <= self.last_sequence
                or observation.observation_ns <= self.last_source
                or observation.generation < self.last_generation):
            raise ValueError('Old session/sequence/source/generation')
        if (not observation.created_ns <= queued_ns
                or not 0 <= queued_ns-observation.observation_ns <= self.dispatch_age):
            raise ValueError('Observation stale or source clock invalid before dispatch')
        if sha256(observation.input_path) != observation.payload_sha256:
            raise ValueError('Observation bytes changed before dispatch')
        self.pending = Pending(observation, queued_ns)
        self.last_sequence = observation.sequence
        self.last_source = observation.observation_ns
        self.last_generation = observation.generation
        self.identities[observation.sequence] = observation
        return observation.request(queued_ns)

    def accept(self, receipt, actions, now_ns):
        integer(now_ns, 'now_ns')
        if self.pending is None:
            raise ValueError('Unrequested or duplicate policy response')
        p = self.pending
        o = p.observation
        for key, expected in o.identity().items():
            if type(receipt.get(key)) is not type(expected) or receipt.get(key) != expected:
                raise ValueError('Policy response identity mismatch: ' + key)
        verify_model(receipt.get('model_metadata'))
        times = [o.observation_ns, o.created_ns, p.queued_ns]
        for key in ('worker_read_ns', 'before_send_ns', 'received_ns'):
            times.append(integer(receipt.get(key), key))
        times.append(now_ns)
        if times != sorted(times):
            raise ValueError('Policy response timestamp ordering invalid')
        if sha256(o.input_path) != o.payload_sha256:
            raise ValueError('Observation bytes changed during inference')
        chunk = self.chunk_type.from_response(self.session, receipt, actions)
        self.pending = None
        # 原始源时间一直参与门控；历史输入即使重新推理也不会变得新鲜。
        age = now_ns-o.observation_ns
        accepted = age <= self.max_age
        if accepted:
            if self.on_admitted is None:self.buffer.offer(chunk,now_ns)
            else:self.on_admitted(chunk,o,now_ns)
            self.accepted += 1
        else:
            self.rejected += 1
        return dict(kind='response_admission', **o.identity(),
                    accepted_to_buffer=accepted, source_age_ns=age,
                    received_ns=receipt['received_ns'], accepted_ns=now_ns,
                    reason=None if accepted else 'source_age_exceeds_diagnostic_limit',
                    payload_sha256=o.payload_sha256, original_rows=len(chunk.actions),
                    source_mode=o.source_mode,
                    hardware_control=False, execution_eligible=False, actions_executed=0)

    def tick(self, now_ns):
        result = self.buffer.tick(now_ns)
        result.update(session=self.session, tick_ns=now_ns)
        if result['kind'] == 'action_shadow':
            observation = self.identities[result['sequence']]
            result.update(session=self.session, generation=observation.generation,
                          payload_sha256=observation.payload_sha256,
                          source_mode=observation.source_mode)
        # 只保留正在使用/候选/在途身份，长时间运行不累计整个请求字典。
        keep = {c.sequence for c in (self.buffer.active, self.buffer.pending) if c is not None}
        if self.pending is not None:
            keep.add(self.pending.observation.sequence)
        self.identities = {k:v for k,v in self.identities.items() if k in keep}
        return result
