"""Bounded asynchronous telemetry; file I/O never runs in the control thread."""
import json,queue,threading
from pathlib import Path

def atomic(path,value):
    path=Path(path);tmp=path.with_suffix('.tmp')
    tmp.write_text(json.dumps(value,allow_nan=False));tmp.replace(path)

class TelemetryWriter:
    def __init__(self,output,capacity=64,sink=None):
        self.output=Path(output);self.queue=queue.Queue(maxsize=capacity)
        self.error=None;self.closed=False;self.sink=sink
        self.thread=threading.Thread(target=self._run,name='telemetry',daemon=True)
        self.thread.start()

    def submit(self,record):
        if self.closed:raise RuntimeError('Telemetry writer closed')
        if self.error:raise RuntimeError('Telemetry writer failed: '+self.error)
        try:self.queue.put_nowait(record)
        except queue.Full:raise RuntimeError('Bounded telemetry queue full')

    def publish_feedback(self,state):
        self.submit(dict(feedback=state,feedback_only=True))

    def _run(self):
        try:
            if self.sink:
                self._consume(self.sink)
            else:
                with (self.output/'feedback_and_commands.jsonl').open('x',buffering=1) as log:
                    def write(record):
                        atomic(self.output/'feedback_latest.json',record['feedback'])
                        if not record.get('feedback_only'):
                            log.write(json.dumps(record,allow_nan=False)+'\n')
                    self._consume(write)
        except Exception as exc:self.error=repr(exc)

    def _consume(self,write):
        while True:
            try:record=self.queue.get(timeout=.1)
            except queue.Empty:
                if self.closed:return
                continue
            write(record)

    def close(self,timeout=5.):
        self.closed=True;self.thread.join(timeout)
        if self.thread.is_alive():raise RuntimeError('Telemetry writer did not drain')
        if self.error:raise RuntimeError('Telemetry writer failed: '+self.error)
