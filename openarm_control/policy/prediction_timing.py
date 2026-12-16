"""Observed prediction latency and finite-source approach time scaling."""
import numpy as np
from openarm_control.policy.limits import POLICY_MAX_AGE_NS


def receipt_timing(observation,queued_ns,receipt,admitted_ns):
    stamps=dict(source_ns=observation.observation_ns,created_ns=observation.created_ns,
        queued_ns=queued_ns,worker_read_ns=receipt['worker_read_ns'],
        before_send_ns=receipt['before_send_ns'],received_ns=receipt['received_ns'],admitted_ns=admitted_ns)
    values=list(stamps.values())
    if values!=sorted(values):raise ValueError('Prediction timing order invalid')
    return stamps|dict(source_to_created_ns=stamps['created_ns']-stamps['source_ns'],
        input_queue_ns=queued_ns-stamps['created_ns'],worker_queue_ns=stamps['worker_read_ns']-queued_ns,
        input_preparation_ns=stamps['before_send_ns']-stamps['worker_read_ns'],
        inference_and_transport_ns=stamps['received_ns']-stamps['before_send_ns'],
        response_queue_ns=admitted_ns-stamps['received_ns'],
        source_to_admitted_ns=admitted_ns-stamps['source_ns'],
        dispatch_to_admitted_ns=admitted_ns-queued_ns)


class RenewalMonitor:
    """Network thread writes immutable snapshots read by the control owner."""
    def __init__(self):
        self.last_dispatch=None;self.pending=None;self.rpc_max=0;self.period_max=0
        self.maximums={};self.responses=0;self.snapshot={}
    def dispatched(self,sequence,queued_ns):
        if self.last_dispatch is not None:self.period_max=max(self.period_max,queued_ns-self.last_dispatch)
        self.last_dispatch=queued_ns;self.pending=(sequence,queued_ns);self._publish()
    def received(self,sequence,timing):
        if self.pending is None or self.pending[0]!=sequence:raise ValueError('Prediction timing identity mismatch')
        self.rpc_max=max(self.rpc_max,timing['dispatch_to_admitted_ns'])
        self.responses+=1;self.pending=None
        for key,value in timing.items():
            if key.endswith('_ns') and key not in ('source_ns','created_ns','queued_ns','worker_read_ns','before_send_ns','received_ns','admitted_ns'):
                self.maximums[key]=max(self.maximums.get(key,0),value)
        self._publish()
    def _publish(self):
        expected=None
        if self.rpc_max:
            expected=(self.pending[1]+self.rpc_max if self.pending is not None else
                self.last_dispatch+max(self.period_max,self.rpc_max)+self.rpc_max)
        self.snapshot=dict(expected_ready_ns=expected,observed_dispatch_period_max_ns=self.period_max,
            pending_queued_ns=self.pending[1] if self.pending is not None else None,
            observed_dispatch_to_admitted_max_ns=self.rpc_max,responses=self.responses,
            maximums_ns=dict(self.maximums),forecast_kind='observed_maximum_not_a_guaranteed_deadline')


def approach_renewal(event,now_ns,horizon_ns,velocity,acceleration):
    """Slow before the configured source expiry, reserving the forward block."""
    if event['kind']!='action_shadow':
        return dict(phase='WAIT_RENEWAL',speed_scale=0.,terminal_velocity_cap=None)
    expires=event['observation_ns']+POLICY_MAX_AGE_NS
    remaining=max(0,expires-now_ns-horizon_ns)
    forecast=event.get('renewal_forecast') or {}
    expected=forecast.get('expected_ready_ns')
    wait=max(0,expected-now_ns) if expected is not None else 0
    overdue=bool(forecast.get('pending_queued_ns') is not None and expected is not None and now_ns>expected)
    if overdue:wait=max(horizon_ns,now_ns-expected+horizon_ns)
    coverage=max(horizon_ns,wait+horizon_ns)
    scale=min(1.,remaining/coverage)
    cap=np.asarray(acceleration)*(remaining/1e9)
    can_brake=bool(np.all(np.abs(velocity)<=cap+np.asarray(acceleration)*(horizon_ns/1e9)+1e-12))
    return dict(phase='ADVANCE' if scale==1. else 'SLOW_FOR_RENEWAL',speed_scale=scale,
        terminal_velocity_cap=cap,source_expires_ns=expires,remaining_after_block_ns=remaining,
        expected_ready_ns=expected,prediction_overdue=overdue,can_brake_in_source_window=can_brake)
