"""Fresh protocol handshakes only. No cameras, CAN or model inference request."""
import argparse,json,time
from pathlib import Path
from async_worker import AsyncWorker
from encode_only import frozen_components,forbid_hardware_io

def main():
 a=argparse.ArgumentParser();a.add_argument('--output',required=True);x=a.parse_args();out=Path(x.output);out.mkdir(exist_ok=False)
 result=dict(passed=False,handshakes=[],new_inference_requests=0,actual_can_frames=0,error=None)
 with forbid_hardware_io() as attempts:
  m=frozen_components(Path(__file__).with_name('baseline_manifest.json'))
  try:
   for i in range(3):
    directory=out/str(i);directory.mkdir();began=time.monotonic()
    worker=AsyncWorker([str(m['root']/'pi_checkpoint_bridge_20261019/.venv/bin/python'),'-u',str(m['source']/'policy_worker.py'),
      '--endpoint','ws://127.0.0.1:18901','--run',str(directory),'--compression','none'],directory/'stderr.log')
    try:
     while not worker.ready.is_set() and time.monotonic()-began<5.:
      if worker.error:raise RuntimeError(worker.error)
      time.sleep(.02)
     if not worker.ready.is_set():raise RuntimeError('Handshake timeout')
     result['handshakes'].append(dict(metadata=worker.metadata,elapsed_s=time.monotonic()-began))
    finally:worker.close()
    time.sleep(1.)
   result['passed']=len(result['handshakes'])==3
  except Exception as exc:result['error']=repr(exc)
  result['hardware_io_attempts']=attempts
 (out/'summary.json').write_text(json.dumps(result,indent=2));print(json.dumps(result));return 0 if result['passed'] else 1

if __name__=='__main__':raise SystemExit(main())
