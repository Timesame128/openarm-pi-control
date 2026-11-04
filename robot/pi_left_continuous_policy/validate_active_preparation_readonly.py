"""Diagnose P1c camera/model/setup handoff with query-only capability.

No RuntimeOwner.start, preload, watchdog, MIT, enable or disable call exists.
"""
import argparse,json,time,uuid
from pathlib import Path
from types import SimpleNamespace
from active_runtime import load_preparation
from active_policy import ActivePolicyPipeline
from native_can import NativeLeftDevice,NativePermit,native_modules
from runtime_services import FeedbackMailbox,OwnerLease
from execution_journal import ExecutionJournal,verify_journal


def validate(preparation,output):
 p,b=load_preparation(preparation);output=Path(output);output.mkdir(exist_ok=False)
 m=b['modules'];d=NativeLeftDevice(native_modules(p['manifest']),NativePermit(p['plan']['plan_sha256']))
 owner=SimpleNamespace(session='runtime_disabled_preparation_'+uuid.uuid4().hex,mailbox=FeedbackMailbox())
 epoch=uuid.uuid4().hex;lease=OwnerLease(m['root']/'left_arm_commissioning/can1-control.lock');pipeline=None
 journal=ExecutionJournal(output/'readonly_events.jsonl');result=dict(passed=False,error=None,hardware_control=False)
 def refresh(reset=False):
  if reset:d.begin_disabled_handshake(epoch)
  s=d.snapshot(epoch)
  if s['motor_status_codes']!=[0]*8:raise ValueError('Require disabled motors; no takeover')
  s.update(owner='openarm_left_runtime',session=owner.session,generation=0,phase='PREFLIGHT')
  owner.mailbox.publish(s);journal.append('disabled_preparation_feedback',time.time_ns(),dict(feedback=s));return s
 try:
  lease.acquire();d.attach(epoch,lease);refresh()
  geometry=Path(p['p1_review']).parents[2]/'pi_left_bottle_task_v2_20261027_cj31od5n/approach_preparation/scene/geometry/geometry.urdf'
  pipeline=ActivePolicyPipeline(modules=m,owner=owner,geometry=geometry,output=output/'pipeline',prompt=p['prompt'],endpoint='ws://127.0.0.1:18901',max_requests=24)
  first=True
  def callback():
   nonlocal first
   s=refresh(first);first=False;return s
  pipeline.prepare(callback);result.update(passed=True,final=refresh(),model_metadata=pipeline.worker.metadata)
 except Exception as exc:result['error']=repr(exc)
 finally:
  if pipeline is not None:
   try:result['pipeline']=pipeline.close()
   except Exception as exc:result['cleanup_error']=repr(exc)
  d.close(epoch);lease.release();journal.close()
  result.update(actual_can_frames=d.actual_frames,enable_calls=d.enable_calls,disable_calls=d.disable_calls,
   audit=dict(counts=dict(d.audit.counts),unexpected=d.audit.unexpected,errors=d.audit.can_errors),feedback_metrics=d.final_feedback_metrics,
   native_bus=d.final_bus_status,journal=verify_journal(output/'readonly_events.jsonl'))
  result['passed']=bool(result['passed'] and d.actual_frames==d.enable_calls==d.disable_calls==0 and not result.get('cleanup_error'))
  (output/'summary.json').write_text(json.dumps(result,indent=2));return result


if __name__=='__main__':
 a=argparse.ArgumentParser();a.add_argument('--preparation',required=True);a.add_argument('--output',required=True);args=a.parse_args()
 r=validate(args.preparation,args.output);print(json.dumps(r));raise SystemExit(0 if r['passed'] else 1)
