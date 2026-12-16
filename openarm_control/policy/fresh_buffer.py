"""Newest ready prediction wins; immutable sources and 100ms age reservation.

Keep the frozen chunk type/offer validation. Cancel unused tails explicitly;
Never restart or retimestamp a chunk or catch up a missed tick.
"""
from openarm_control.policy.buffer_binding import load_buffer
from openarm_control.policy.limits import POLICY_MAX_AGE_NS

_frozen=load_buffer()
FORWARD_NS=100_000_000


class FreshRollingShadow(_frozen.RollingShadow):
    def __init__(self,session,*,diagnostic_max_age_ns=POLICY_MAX_AGE_NS):
        if type(diagnostic_max_age_ns) is not int or not FORWARD_NS<=diagnostic_max_age_ns<=POLICY_MAX_AGE_NS:
            raise ValueError('Fresh buffer exceeds the configured source ceiling')
        super().__init__(session,diagnostic_max_age_ns=diagnostic_max_age_ns)

    def tick(self,now_ns):
        if type(now_ns) is not int or (self.last_tick is not None and now_ns-self.last_tick<_frozen.PERIOD_NS):
            raise ValueError('No bursts or catch-up of missed control cycles')
        reason=None
        if self.pending is not None:
            age=now_ns-self.pending.observation_ns
            if age<0:raise ValueError('Future pending source')
            if age+FORWARD_NS>self.max_age:
                self.superseded.append((self.pending.sequence,list(range(_frozen.HORIZON))))
                self.pending=None
            else:
                # A newer ready prediction need not wait for five OLD rows.
                # The controller still joins its existing q/v curve causally.
                if self.active is not None and self.row<_frozen.HORIZON:
                    self.superseded.append((self.active.sequence,list(range(self.row,_frozen.HORIZON))))
                self.active,self.pending=self.pending,None;self.row=0
        if self.active is not None and self.row<_frozen.HORIZON:
            age=now_ns-self.active.observation_ns
            if age<0:raise ValueError('Future active source')
            if age+FORWARD_NS>self.max_age:
                self.superseded.append((self.active.sequence,list(range(self.row,_frozen.HORIZON))))
                self.active=None;reason='source_cannot_cover_original_forward_window'
        event=super().tick(now_ns)
        if reason:event['reason']=reason
        event.update(timing_convention='newest_ready_chunk_cancels_unused_tail_no_retimestamp',
            required_forward_window_ns=FORWARD_NS)
        return event
