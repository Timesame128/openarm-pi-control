"""相机生产者的所有者门控测试，使用内存图像，不访问真实相机或 CAN。"""
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np
from openarm_control.sensing.camera_source import OwnerCameraSource


class Stream:
    def __init__(self,stamp):
        self.stamp=stamp;self.closed=False
    def read(self):return self.stamp,np.zeros((16,20,3),np.uint8),(16,20)
    def close(self):self.closed=True


class CameraSourceCases(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup)
        self.root=Path(self.temp.name);self.feedback=self.root/'feedback.json'
        self.state=dict(owner='openarm_left_runtime',interface='can1',session='test',
                        generation=7,timestamp_ns=990_000_000,qpos_rad=[0.]*8)
        self.streams={'main':Stream(980_000_000),'left_wrist':Stream(985_000_000)}
        self.opens=0
        def factory():self.opens+=1;return self.streams
        self.source=OwnerCameraSource(root=self.root,geometry=self.root/'unused.urdf',
            feedback_file=self.feedback,directory=self.root/'source',session='test',prompt='bottle',
            stream_factory=factory,encoder=lambda raw:np.r_[.123,np.zeros(7)],clock_ns=lambda:1_000_000_000)

    def write(self):self.feedback.write_text(json.dumps(self.state))

    def test_owner_snapshot_carries_original_camera_time_and_generation(self):
        self.write();self.source.start();o=self.source.publish_once()
        self.assertEqual(o.observation_ns,980_000_000)
        self.assertEqual(o.generation,7)
        self.assertEqual(o.session,'test')
        self.assertIsNone(self.source.publish_once())
        self.source.close();self.assertTrue(all(s.closed for s in self.streams.values()))

    def test_missing_or_stale_owner_does_not_open_cameras(self):
        with self.assertRaises(FileNotFoundError):self.source.start()
        self.state['timestamp_ns']=0;self.write()
        with self.assertRaises(ValueError):self.source.start()
        self.assertEqual(self.opens,0)

    def test_wrong_owner_session_or_interface_does_not_open_cameras(self):
        for key,value in [('owner','other'),('session','old'),('interface','can0')]:
            previous=self.state[key];self.state[key]=value;self.write()
            with self.assertRaises(ValueError):self.source.start()
            self.state[key]=previous
        self.assertEqual(self.opens,0)

    def test_stale_frame_does_not_become_fresh_due_to_packaging(self):
        self.write();self.source.start();self.streams['main'].stamp=100
        self.assertIsNone(self.source.publish_once())
        self.assertFalse(list((self.root/'source').glob('*.npz')))
        self.source.close()

    def test_owner_failure_after_start_is_not_silently_ignored(self):
        self.write();self.source.start();self.state['session']='new-owner';self.write()
        with self.assertRaises(ValueError):self.source.publish_once()
        self.source.close()


if __name__=='__main__':unittest.main()
