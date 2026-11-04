"""Active owner mailbox -> cameras -> async policy -> SINGLE owner buffer.

Only the control thread mutates/consumes its RollingShadow. Background I/O
hands over an immutable, identity-checked chunk through a bounded queue. It
never reads a CAN device or advances the control buffer itself.
"""
from dataclasses import dataclass
import json
from pathlib import Path
import queue
import threading
import time

import numpy as np

from openarm_control.policy.async_worker import AsyncWorker
from openarm_control.policy.buffer_binding import load_buffer
from openarm_control.policy.fresh_buffer import FreshRollingShadow
from openarm_control.sensing.camera_source import OwnerCameraSource
from openarm_control.policy.ingress import PolicyIngress
from openarm_control.sensing.observations import sha256
from openarm_control.runtime.runtime_services import BoundedRecorder
from openarm_control.policy.prediction_timing import RenewalMonitor,receipt_timing
from openarm_control.policy.limits import POLICY_MAX_AGE_NS


@dataclass(frozen=True)
class AdmittedPrediction:
    chunk: object
    observation: object
    admitted_ns: int
    timing: object=None


class SuspendedDelivery(RuntimeError):pass


class ActiveRowBuffer:
    def __init__(self,session,inbox,recorder,*,fault=lambda:None,clock_ns=None):
        self.session=session;self.inbox=inbox;self.recorder=recorder;self.fault=fault
        self.buffer=FreshRollingShadow(session,diagnostic_max_age_ns=POLICY_MAX_AGE_NS)
        self.identities={};self.rows=[];self.inflight=lambda:False
        self.timings={};self.consumption_maximums={};self.renewal_forecast=lambda:{}
        self.clock_ns=clock_ns
    def __call__(self,now,state):
        if state.get('session')!=self.session or state.get('generation',0)<1 or state.get('motor_status_codes')!=[1]*8:
            raise ValueError('Active row consumer requires its real active owner epoch')
        if self.fault():
            # Input failure requests a healthy controlled return in the runner;
            # do not dispatch an old row while that request is being latched.
            event=dict(kind='hold',reason='active_input_fault',session=self.session,tick_ns=now,
                hardware_control=False,execution_eligible=False,native_action_scale=1.)
        else:
            try:item=self.inbox.get_nowait()
            except queue.Empty:item=None
            if item is not None:
                o=item.observation
                if o.session!=self.session or o.generation!=state['generation']:raise ValueError('Admitted prediction epoch differs from owner')
                self.identities[o.sequence]=o;self.buffer.offer(item.chunk,now)
                self.timings[o.sequence]=item.timing
            event=self.buffer.tick(now);event.update(session=self.session,tick_ns=now)
            if event['kind']=='action_shadow':
                o=self.identities[event['sequence']]
                if o.generation!=state['generation']:raise ValueError('Buffered epoch differs from active owner')
                event.update(generation=o.generation,payload_sha256=o.payload_sha256,source_mode=o.source_mode)
                timing=self.timings.get(o.sequence)
                if timing is not None:
                    consumed_ns=self.clock_ns() if self.clock_ns is not None else now
                    consumed=timing|dict(consumed_ns=consumed_ns,control_tick_ns=now,
                        handoff_queue_ns=consumed_ns-timing['admitted_ns'],
                        source_to_consumed_ns=consumed_ns-o.observation_ns,received_to_consumed_ns=consumed_ns-timing['received_ns'])
                    event['prediction_timing']=consumed
                    for key in ('handoff_queue_ns','source_to_consumed_ns','received_to_consumed_ns'):
                        self.consumption_maximums[key]=max(self.consumption_maximums.get(key,0),consumed[key])
                self.rows.append((o.sequence,event['row']))
            keep={c.sequence for c in (self.buffer.active,self.buffer.pending) if c is not None}
            self.identities={k:v for k,v in self.identities.items() if k in keep}
            self.timings={k:v for k,v in self.timings.items() if k in keep}
        event['renewal_forecast']=self.renewal_forecast()
        event['request_inflight']=self.inflight()
        self.recorder.emit('active_buffer_tick',now,dict(event=event));return event
    def terminal(self):
        b=self.buffer
        with self.inbox.mutex:
            queued=[dict(sequence=x.chunk.sequence,generation=x.observation.generation,unused_rows=list(range(10))) for x in self.inbox.queue]
        return dict(active_sequence=b.active.sequence if b.active else None,active_next_row=b.row,
            pending_sequence=b.pending.sequence if b.pending else None,unconsumed_handoff=self.inbox.qsize(),
            pending_handoff=queued,unused_active_rows=list(range(b.row,10)) if b.active else [],
            unused_pending_rows=list(range(10)) if b.pending else [],
            discarded_rows=list(b.superseded),consumed_rows=[list(r) for r in self.rows])


class ActivePolicyPipeline:
    def __init__(self,*,modules,owner,geometry,output,prompt,endpoint,max_requests,
                 stream_factory=None,encoder=None,synthetic=False,worker_factory=None,defer_requests=False,record_main_video=False):
        self.modules=modules;self.owner=owner;self.output=Path(output);self.output.mkdir(parents=True,exist_ok=False)
        self.stop=threading.Event();self.run_gate=threading.Event();self.thread_ready=[]
        self.capture_requested=threading.Event()
        self.request_gate=threading.Event()
        if not defer_requests:self.request_gate.set()
        self.error=None;self.worker=None;self.threads=[];self.prepared=False
        self.observations=queue.Queue(maxsize=1);self.handoff=queue.Queue(maxsize=1)
        self.recorder=BoundedRecorder(self.output/'pipeline_events.jsonl',capacity=128)
        self.row_source=ActiveRowBuffer(owner.session,self.handoff,self.recorder,fault=self.fault,clock_ns=time.time_ns)
        self.row_source.inflight=lambda:bool(self.worker and self.worker.inflight)
        self.max_requests=max_requests;self.requests=0;self.responses=0;self.accepted=0;self.published=0
        self.endpoint=endpoint;self.worker_factory=worker_factory;self.synthetic=synthetic
        self.renewal=RenewalMonitor();self.response_timing=None
        self.row_source.renewal_forecast=lambda:self.renewal.snapshot
        def feedback():return owner.mailbox.snapshot(session=owner.session,now_ns=time.time_ns())
        self.source=OwnerCameraSource(root=modules['root'],geometry=geometry,feedback_file=self.output/'unused',
            directory=self.output/'observations',session=owner.session,prompt=prompt,
            feedback_reader=feedback,active_owner=True,allow_disabled_start=True,
            stream_factory=stream_factory,encoder=encoder,
            source_mode='synthetic_protocol_fixture' if synthetic else 'owner_frame_snapshot',record_main_video=record_main_video)
        def deliver(chunk,observation,now):
            if self.stop.is_set():
                self._record('active_response_discarded_at_suspend',dict(identity=observation.identity(),unused_rows=list(range(10))))
                raise SuspendedDelivery('Input suspension prevents new handoff')
            receipt,queued_ns=self.response_timing
            timing=receipt_timing(observation,queued_ns,receipt,now)
            self.renewal.received(observation.sequence,timing)
            self._record('active_prediction_latency',dict(sequence=observation.sequence,timing=timing,
                renewal=self.renewal.snapshot))
            self.handoff.put_nowait(AdmittedPrediction(chunk,observation,now,timing))
        self.ingress=PolicyIngress(owner.session,diagnostic_max_age_ns=POLICY_MAX_AGE_NS,on_admitted=deliver)
    def fault(self):return self.error or (self.worker.error if self.worker else None)
    def _record(self,kind,data):self.recorder.emit(kind,time.time_ns(),data)
    def prepare(self,refresh_owner,timeout=8.):
        # Runs under the sole owner BEFORE preload/enable. Camera startup and
        # model handshake cannot stall a live control loop.
        self.source.start();deadline=time.monotonic()+timeout
        frames_ready=False
        command=[str(self.modules['root']/'pi_checkpoint_bridge_20261019/.venv/bin/python'),'-u',
            str(self.modules['source']/'policy_worker.py'),'--endpoint',self.endpoint,'--run',str(self.output),
            '--compression','deflate']
        self.worker=self.worker_factory() if self.worker_factory else AsyncWorker(command,self.output/'policy_worker.stderr.log')
        while time.monotonic()<deadline:
            state=refresh_owner()
            if state['motor_status_codes']!=[0]*8:raise ValueError('Camera preparation cannot take over enabled motors')
            stamps=[s.read() for s in self.source.streams.values()]
            frames_ready=all(f is not None and 0<=time.time_ns()-f[0]<=150_000_000 for f in stamps)
            if self.fault():raise RuntimeError(self.fault())
            if frames_ready and self.worker.ready.is_set():break
            time.sleep(.02)
        if not frames_ready or not self.worker.ready.is_set():raise ValueError('Camera/model preparation timed out BEFORE enable')
        self._record('active_worker_handshake',dict(metadata=self.worker.metadata,cameras_ready=True,completed_before_enable=True,synthetic=self.synthetic))
        self._prepare_threads()
        self.prepared=True
    def _prepare_threads(self):
        # OS thread creation belongs to disabled preparation, not the first
        # live control deadline. Park both threads until the READY gate opens.
        for name,target in [('active-camera',self._produce),('active-policy-io',self._network)]:
            ready=threading.Event();self.thread_ready.append(ready)
            t=threading.Thread(target=self._parked,args=(target,ready),name=name,daemon=True)
            t.start();self.threads.append(t)
        if not all(e.wait(1.) for e in self.thread_ready):raise RuntimeError('Input threads did not park before enable')
    def _parked(self,target,ready):
        ready.set()
        while not self.run_gate.wait(.02):
            if self.stop.is_set():return
        if not self.stop.is_set():self._guard(target)
    def start(self):
        if not self.prepared:raise ValueError('Prepare cameras/model before enabling')
        state=self.owner.mailbox.snapshot(session=self.owner.session,now_ns=time.time_ns())
        if state['phase']!='READY' or state['generation']<1:raise ValueError('Active pipeline starts only after stable startup')
        if len(self.thread_ready)!=2 or not all(e.is_set() for e in self.thread_ready):raise RuntimeError('Input threads were not prepared')
        self.run_gate.set()
    def _guard(self,fn):
        try:fn()
        except Exception as exc:
            if not self.stop.is_set():self.error=repr(exc)
    def _produce(self):
        while not self.stop.is_set():
            # Keep the demand set until publication completes. A busy model
            # does not need20 complete NPZ writes per second; the next
            # request must use a newly captured latest snapshot, not a queued
            # observation whose timestamp is refreshed to hide the wait.
            if not self.capture_requested.wait(.02):continue
            if self.stop.is_set():break
            o=self.source.publish_once()
            if o is not None:
                self.published+=1
                self._record('active_observation',dict(identity=o.identity(),payload_sha256=o.payload_sha256,
                    input_path=str(o.input_path),created_ns=o.created_ns,source_mode=o.source_mode))
                try:self.observations.get_nowait()
                except queue.Empty:pass
                self.observations.put_nowait(o)
                self.capture_requested.clear()
            else:self.stop.wait(.02)
    def _network(self):
        while not self.stop.is_set():
            if not self.request_gate.wait(.02):continue
            response=self.worker.poll()
            if response is not None:
                path=self.output/f"actions_{response['sequence']}.npy"
                actions=np.load(path,allow_pickle=False)
                self._record('active_response',dict(receipt=response,original_actions=actions.tolist(),actions_sha256=sha256(path)))
                self.responses+=1
                self.response_observation=self.ingress.pending.observation
                self.response_timing=(response,self.ingress.pending.queued_ns)
                try:admission=self.ingress.accept(response,actions.tolist(),time.time_ns())
                except SuspendedDelivery:break
                if not admission['accepted_to_buffer']:
                    timing=receipt_timing(self.response_observation,self.response_timing[1],response,admission['accepted_ns'])
                    self.renewal.received(response['sequence'],timing)
                    self._record('active_prediction_latency',dict(sequence=response['sequence'],timing=timing,
                        renewal=self.renewal.snapshot,disposition='rejected_source_age'))
                self.accepted+=int(admission['accepted_to_buffer']);self._record('active_admission',dict(admission=admission))
            if self.ingress.pending is None and self.requests<self.max_requests:
                try:o=self.observations.get_nowait()
                except queue.Empty:
                    o=None;self.capture_requested.set()
                if o is not None:
                    state=self.owner.mailbox.snapshot(session=self.owner.session,now_ns=time.time_ns())
                    if state['phase'] not in ('READY','RUNNING') or o.generation!=state['generation']:raise ValueError('Observation generation changed before request')
                    try:request=self.ingress.register(o,time.time_ns())
                    except ValueError as exc:self._record('active_observation_rejected',dict(identity=o.identity(),error=repr(exc)))
                    else:
                        self.worker.send(request);self.requests+=1
                        self.renewal.dispatched(o.sequence,request['queued_ns'])
                        self._record('active_request',dict(request=request,payload_sha256=o.payload_sha256))
            self.stop.wait(.002)
    def suspend(self):self.stop.set()
    def close(self):
        self.suspend();errors=[]
        for t in self.threads:
            t.join(2.)
            if t.is_alive():errors.append('Thread did not stop: '+t.name)
        try:self.source.close()
        except Exception as exc:errors.append(repr(exc))
        if self.worker is not None:
            try:self.worker.close()
            except Exception as exc:errors.append(repr(exc))
            try:
                late=self.worker.poll()
                if late is not None:
                    path=self.output/f"actions_{late['sequence']}.npy"
                    self._record('active_response_after_suspend',dict(receipt=late,original_actions=np.load(path,allow_pickle=False).tolist(),
                        actions_sha256=sha256(path),disposition='all_rows_discarded_after_input_suspension'))
                    self.responses+=1
            except Exception as exc:errors.append('Late receipt: '+repr(exc))
        summary=dict(published=self.published,requests=self.requests,responses=self.responses,accepted=self.accepted,
            prediction_latency=self.renewal.snapshot,prediction_consumption_maximums_ns=self.row_source.consumption_maximums,
            capture_mode='worker_demand_latest_snapshot',transport_compression='deflate',
            fault=self.fault(),close_errors=errors,terminal=self.row_source.terminal(),
            pending_request_sequence=self.ingress.pending.observation.sequence if self.ingress.pending else None,
            source_is_synthetic=self.synthetic,ordinary_CAN_readers_opened_by_pipeline=0,
            main_video=self.source.video_summary,
            camera_streams={v:s.summary() for v,s in self.source.streams.items() if hasattr(s,'summary')})
        self._record('active_pipeline_terminal',summary);self.recorder.close()
        (self.output/'summary.json').write_text(json.dumps(summary,indent=2));return summary
