"""Recording transport/codec and original camera-frame preservation; no devices."""
import json
from pathlib import Path
import queue
import sys
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from openarm_control.recording.video_recording import MainVideoRecorder,prepare_latest_video_directory,save_latest_videos,finish_latest_comparison


class VideoCases(unittest.TestCase):
    def test_next_run_replaces_video_and_index_without_changing_saved_copy(self):
        with tempfile.TemporaryDirectory() as temp:
            latest=Path(temp)/'latest'
            with patch('openarm_control.recording.video_recording.latest_video_directory',return_value=latest):
                for count,value in ((5,30),(2,180)):
                    directory=prepare_latest_video_directory()
                    recorder=MainVideoRecorder(directory/'main_video',width=64,height=48,fps=15)
                    for i in range(count):
                        self.assertTrue(recorder.submit(value+i,np.full((48,64,3),value,np.uint8)))
                    self.assertTrue(recorder.close()['passed'])
                    if count==5:
                        (latest/'mujoco_reference.mp4').write_bytes(b'old model')
                        (latest/'synchronized_comparison.mp4').write_bytes(b'old comparison')
                        archive=Path(temp)/'saved';save_latest_videos(archive)
                        saved_video=(archive/'main_video/realsense_main.mp4').read_bytes()
                rows=[json.loads(s) for s in (latest/'main_video/frames.jsonl').read_text().splitlines()]
                self.assertEqual([x['timestamp_ns'] for x in rows],[180,181])
                cap=cv2.VideoCapture(str(latest/'main_video/realsense_main.mp4'));decoded=[]
                try:
                    while True:
                        ok,frame=cap.read()
                        if not ok:break
                        decoded.append(float(frame.mean()))
                finally:cap.release()
                self.assertEqual(len(decoded),2);self.assertGreater(decoded[0],170)
                self.assertFalse((latest/'mujoco_reference.mp4').exists())
                self.assertFalse((latest/'synchronized_comparison.mp4').exists())
                self.assertEqual((archive/'main_video/realsense_main.mp4').read_bytes(),saved_video)
                self.assertEqual((archive/'mujoco_reference.mp4').read_bytes(),b'old model')

    def test_comparison_waits_for_disabled_motors(self):
        with patch('openarm_control.recording.video_recording.subprocess.run') as render:
            result=finish_latest_comparison(preparation=Path('p'),runtime=Path('r'),
                result=dict(pipeline=dict(main_video=dict(frames=2)),owner=dict(disabled_confirmed=False)))
            self.assertFalse(result['passed']);render.assert_not_called()

    def test_process_encodes_all_frames_with_original_timestamps(self):
        with tempfile.TemporaryDirectory() as temp:
            out=Path(temp)/'video';recorder=MainVideoRecorder(out,width=64,height=48,fps=15)
            stamps=[1_000_000_000+i*66_666_667 for i in range(8)]
            for i,stamp in enumerate(stamps):
                self.assertTrue(recorder.submit(stamp,np.full((48,64,3),i*20,np.uint8)))
            result=recorder.close();self.assertTrue(result['passed']);self.assertEqual(result['frames'],8)
            rows=[json.loads(s) for s in (out/'frames.jsonl').read_text().splitlines()]
            self.assertEqual([x['timestamp_ns'] for x in rows],stamps)
            cap=cv2.VideoCapture(str(out/'realsense_main.mp4'));decoded=[]
            try:
                while True:
                    ok,frame=cap.read()
                    if not ok:break
                    self.assertEqual(frame.shape,(48,64,3));decoded.append(float(frame.mean()))
            finally:cap.release()
            self.assertEqual(len(decoded),8);self.assertGreater(decoded[-1],decoded[0]+100)

    def test_full_record_queue_does_not_block_capture_or_change_frame(self):
        recorder=MainVideoRecorder.__new__(MainVideoRecorder)
        recorder.closed=False;recorder.process=SimpleNamespace(is_alive=lambda:True)
        recorder.frames=queue.Queue(maxsize=1);recorder.frames.put(object())
        recorder.accepted=recorder.dropped=0;recorder.error=None
        frame=np.full((12,16,3),77,np.uint8)
        self.assertFalse(recorder.submit(100,frame));self.assertEqual(recorder.dropped,1)
        self.assertEqual(recorder.accepted,0);self.assertTrue(np.all(frame==77))

    def test_full_resolution_sink_preserves_original_policy_rgb(self):
        sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'ros2_multicam_20261019'))
        import camera_io
        with tempfile.TemporaryDirectory() as temp:
            frame=np.arange(12*16*3,dtype=np.uint8).reshape(12,16,3)
            class Capture:
                def __init__(self):self.values={};self.released=False
                def isOpened(self):return True
                def set(self,key,value):self.values[key]=value
                def get(self,key):return self.values[key]
                def read(self):return True,frame.copy()
                def release(self):self.released=True
            cap=Capture();stream=camera_io.RGBStream.__new__(camera_io.RGBStream)
            stream.view='main';stream.config=dict(device='fixture',fourcc='YUYV',width=16,height=12,fps=15)
            stream.run_dir=Path(temp);stream.stop=threading.Event();stream.timestamps=[]
            stream.latest=None;stream.error=None;saved=[]
            def sink(stamp,bgr):saved.append((stamp,bgr.copy()));stream.stop.set()
            stream.full_frame_sink=sink
            with patch.object(camera_io.cv2,'VideoCapture',return_value=cap),patch.object(camera_io.time,'time_ns',return_value=123456789):
                stream.capture()
            self.assertIsNone(stream.error);self.assertTrue(cap.released)
            self.assertEqual(saved[0][0],123456789);np.testing.assert_array_equal(saved[0][1],frame)
            np.testing.assert_array_equal(stream.latest[1],camera_io.letterbox_rgb(frame))


if __name__=='__main__':unittest.main()
