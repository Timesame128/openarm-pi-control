"""Full-resolution camera recording in a separate, device-free encoder process."""
import json
import multiprocessing as mp
from pathlib import Path
import queue


def encode_video(directory,width,height,fps,frames,ready):
    import os
    import cv2
    cv2.setNumThreads(1)
    # Encoding must yield CPU time to the existing control/capture threads.
    if hasattr(os,'nice'):os.nice(5)
    directory=Path(directory);writer=None;count=0;error=None;announced=False
    try:
        writer=cv2.VideoWriter(str(directory/'realsense_main.mp4'),
            cv2.VideoWriter_fourcc(*'mp4v'),fps,(width,height))
        if not writer.isOpened():raise RuntimeError('Main video encoder could not open')
        ready.put(dict(ready=True));announced=True
        with (directory/'frames.jsonl').open('x') as index:
            while True:
                item=frames.get()
                if item is None:break
                stamp,bgr=item
                if bgr.shape!=(height,width,3):raise ValueError('Main video frame dimensions changed')
                writer.write(bgr)
                index.write(json.dumps(dict(frame=count,timestamp_ns=stamp))+'\n')
                count+=1
    except Exception as exc:
        error=repr(exc)
        if not announced:ready.put(dict(ready=False,error=error))
    finally:
        if writer is not None:writer.release()
        (directory/'encoder_summary.json').write_text(json.dumps(dict(
            frames=count,width=width,height=height,fps=fps,error=error,
            timestamp_source='host_time_after_original_cv2_read',
            codec='mp4v',color='original_BGR_capture',can_access=False),indent=2))


class MainVideoRecorder:
    def __init__(self,directory,*,width,height,fps):
        self.directory=Path(directory);self.directory.mkdir(parents=True,exist_ok=False)
        context=mp.get_context('spawn')
        self.frames=context.Queue(maxsize=16);self.ready=context.Queue(maxsize=1)
        self.process=context.Process(target=encode_video,
            args=(str(self.directory),width,height,fps,self.frames,self.ready),daemon=True)
        self.accepted=0;self.dropped=0;self.error=None;self.closed=False;self.result=None
        self.process.start()
        try:status=self.ready.get(timeout=8.)
        except queue.Empty:
            self.process.terminate();self.process.join(2.)
            raise RuntimeError('Main video encoder preparation timed out')
        if not status['ready']:
            self.process.join(2.);raise RuntimeError(status['error'])

    def submit(self,stamp,bgr):
        # Capture publishes to the policy normally even if recording is slow.
        if self.closed or not self.process.is_alive():
            self.error='Main video encoder not running';self.dropped+=1;return False
        try:self.frames.put_nowait((stamp,bgr))
        except queue.Full:self.dropped+=1;return False
        self.accepted+=1;return True

    def close(self):
        if self.closed:return self.result
        self.closed=True
        if self.process.is_alive():
            try:self.frames.put(None,timeout=2.)
            except queue.Full:self.error='Main video encoder could not drain input'
            self.process.join(8.)
        if self.process.is_alive():
            self.process.terminate();self.process.join(2.);self.error='Main video encoder did not finish'
        path=self.directory/'encoder_summary.json'
        report=json.loads(path.read_text()) if path.exists() else dict(frames=0,error='Encoder summary missing')
        report.update(accepted=self.accepted,dropped=self.dropped,
            passed=not self.error and not report['error'] and self.dropped==0 and report['frames']==self.accepted,
            recorder_error=self.error,video=str(self.directory/'realsense_main.mp4'),
            timestamps=str(self.directory/'frames.jsonl'))
        self.result=report
        (self.directory/'summary.json').write_text(json.dumps(report,indent=2))
        self.frames.cancel_join_thread();self.frames.close();self.ready.close()
        return report
