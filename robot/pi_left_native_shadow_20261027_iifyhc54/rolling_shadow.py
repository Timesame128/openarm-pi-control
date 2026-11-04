"""20 Hz, whole-action shadow buffer. No motor, ROS, socket or inference API.

This is a software scheduler, not an authorized actuator. Source timestamps and
all seven action values survive buffering. A new prediction may replace the
unconsumed tail after five rows; if it is late, the remaining ten-row horizon is
used once and then an explicit hold is returned. No skipped cycles are caught up.
Starting row zero on receipt is a candidate timing convention; its observation
delay is reported, not claimed to be compensated or validated on this robot.
"""
from dataclasses import dataclass
import math

PERIOD_NS = 50_000_000
HORIZON = 10
REPLAN_ROWS = 5


@dataclass(frozen=True)
class Chunk:
    session: str
    sequence: int
    observation_ns: int
    received_ns: int
    actions: tuple

    @classmethod
    def from_response(cls, session, receipt, actions):
        if not isinstance(session, str) or not session:
            raise ValueError('A session identity is required')
        seq, obs, received = (receipt[k] for k in
                              ('sequence', 'observation_ns', 'received_ns'))
        if any(type(v) is not int for v in (seq, obs, received)):
            raise ValueError('Sequence and timestamps must be integers')
        if seq < 0 or obs < 0 or received < obs:
            raise ValueError('Invalid sequence or source/receipt ordering')
        if len(actions) != HORIZON or any(len(row) != 7 for row in actions):
            raise ValueError('Expected the complete 10 by 7 action chunk')
        values = tuple(tuple(float(v) for v in row) for row in actions)
        if not all(math.isfinite(v) for row in values for v in row):
            raise ValueError('Nonfinite action')
        return cls(session, seq, obs, received, values)


def decode(row):
    """Native robosuite 1.4.1 OSC_POSE scaling; no extra attenuation.

    Rotation is a left-multiplied rotation vector, not Euler increments. These
    are target deltas, not achieved displacement or joint actuator commands.
    """
    clipped = [max(-1., min(1., v)) for v in row[:6]]
    return dict(translation_m=[v * .05 for v in clipped[:3]],
                left_rotation_vector_rad=[v * .5 for v in clipped[3:]],
                gripper_action=row[6],
                gripper_intent='close' if row[6] > 0 else
                               'open' if row[6] < 0 else 'hold')


class RollingShadow:
    def __init__(self, session, *, diagnostic_max_age_ns):
        if not session or type(diagnostic_max_age_ns) is not int or diagnostic_max_age_ns <= 0:
            raise ValueError('Explicit diagnostic source-age ceiling required')
        self.session = session
        self.max_age = diagnostic_max_age_ns
        self.active = self.pending = None
        self.row = 0
        self.last_tick = None
        self.highest_sequence = -1
        self.newest_source = -1
        self.superseded = []

    def offer(self, chunk, now_ns):
        if chunk.session != self.session:
            raise ValueError('Different session')
        if chunk.sequence <= self.highest_sequence or chunk.observation_ns <= self.newest_source:
            raise ValueError('Duplicate or out-of-order prediction')
        if now_ns < chunk.received_ns:
            raise ValueError('Prediction has not arrived')
        self.highest_sequence = chunk.sequence
        self.newest_source = chunk.observation_ns
        if self.pending is not None:
            self.superseded.append((self.pending.sequence, list(range(HORIZON))))
        self.pending = chunk

    def tick(self, now_ns):
        if self.last_tick is not None and now_ns - self.last_tick < PERIOD_NS:
            raise ValueError('No bursts or catch-up of missed control cycles')
        self.last_tick = now_ns
        # These immutable flags apply to both action and hold records.
        base = dict(hardware_control=False, execution_eligible=False,
                    actions_executed=0, native_action_scale=1.,
                    timing_convention='row_zero_on_receipt_no_delay_compensation',
                    diagnostic_age_limit_ns=self.max_age)
        if self.pending is not None and (self.active is None or self.row >= REPLAN_ROWS):
            if self.active is not None and self.row < HORIZON:
                self.superseded.append((self.active.sequence, list(range(self.row, HORIZON))))
            self.active, self.pending = self.pending, None
            self.row = 0
        if self.active is None or self.row == HORIZON:
            return base | dict(kind='hold', reason='no_unused_prediction')
        age = now_ns - self.active.observation_ns
        if age < 0:
            raise ValueError('Future observation')
        if age > self.max_age:
            self.superseded.append((self.active.sequence, list(range(self.row, HORIZON))))
            self.active = None
            return base | dict(kind='hold', reason='source_age_exceeds_diagnostic_limit',
                               source_age_ns=age)
        i = self.row
        self.row += 1
        action = self.active.actions[i]
        return base | dict(kind='action_shadow', sequence=self.active.sequence,
                           row=i, observation_ns=self.active.observation_ns,
                           received_ns=self.active.received_ns, source_age_ns=age,
                           original_action=list(action), native_target_delta=decode(action),
                           request_next_prediction=(self.row == 1))
