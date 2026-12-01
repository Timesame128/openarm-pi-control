"""Four-axis query bursts; admit the next only after fresh prior replies.

Queries use the official SDK and unchanged state command. No motor is enabled
or controlled by this module. Kernel receive timestamps remain authoritative.
"""
import time
import openarm_can as oa
from execution_core import TYPES
from native_feedback import NativeFeedback as BaseFeedback
from can_health import require_healthy,bus_status


def query_group(indices):
    ids=[i+1 for i in indices]
    arm=oa.OpenArm('can1',True);arm.init_arm_motors([TYPES[i] for i in indices],ids,[i+17 for i in indices],[])
    arm.set_callback_mode_all(oa.CallbackMode.STATE)
    return arm


class J2Feedback(BaseFeedback):
    def __init__(self,reader,clock_ns=time.time_ns,monotonic=time.monotonic,query_factory=query_group):
        super().__init__(reader,clock_ns,monotonic)
        self.groups=((0,1,2,3),(4,5,6,7));self.queries=[query_factory(g) for g in self.groups]
        self.group_index=0;self.pending=None;self.period_s=.01
        self.metrics.update(query_group_size=4,maximum_unanswered_query_groups=1,
            minimum_request_period_s=self.period_s,state_query_frames=0,query_backpressure_deferrals=0,
            query_max_sdk_receive_ms=0.)

    def begin_handshake(self):
        if self.last_control_end is not None:raise ValueError('Cannot reset pending queries during control')
        self.samples.clear();self.pending=None

    def previous_replies_arrived(self):
        if self.pending is None:return True
        indices,submitted_ns=self.pending
        if all(i in self.samples and self.samples[i][0]>=submitted_ns for i in indices):
            self.pending=None;return True
        self.metrics['query_backpressure_deferrals']+=1;return False

    def request(self):
        if not self.previous_replies_arrived():return False
        require_healthy(self.arm,'decoder_before_partial_query');sender=self.queries[self.group_index]
        require_healthy(sender,'before_partial_query');started=self.monotonic();submitted_ns=self.clock_ns()
        sender.refresh_all();now=self.monotonic();require_healthy(sender,'four_axis_query_burst')
        if self.last_control_end is not None:self._minimum_gap('minimum_control_to_query_gap_ms',started-self.last_control_end)
        if self.last_request is not None:self.metrics['max_request_gap_ms']=max(self.metrics['max_request_gap_ms'],(now-self.last_request)*1000)
        self.last_request=now;self.metrics['state_requests']+=1;self.metrics['state_query_frames']+=4
        self.pending=(self.groups[self.group_index],submitted_ns);self.group_index=1-self.group_index
        return True

    def request_if_due(self,next_control_at=None):
        now=self.monotonic()
        if self.last_control_end is not None and now-self.last_control_end<self.burst_guard_s:return False
        if next_control_at is not None and next_control_at-now<=self.burst_guard_s:return False
        if self.last_request is None or now-self.last_request>=self.period_s:return self.request()
        return False

    def latest(self):
        began=time.monotonic()
        for sender in self.queries:sender.recv_all(0)
        self.metrics['query_max_sdk_receive_ms']=max(self.metrics['query_max_sdk_receive_ms'],(time.monotonic()-began)*1000)
        return super().latest()

    def query_health(self):return [bus_status(q) for q in self.queries]
