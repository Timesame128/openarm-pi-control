"""P0.4c故障/生命周期验证：替身查询设备与相机，不访问CAN、摄像头或模型。"""
from collections import Counter
import json
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch

from native_camera_shadow import native_camera_shadow
from readonly_publisher import run_query_owner
from runtime_services import OwnerLease


class StopAfter:
    def __init__(self,n=30):self.n=n
    def is_set(self):return self.n<=0
    def wait(self,delay):self.n-=1;time.sleep(delay)


class Ready:
    def __init__(self):self.messages=[];self.closed=False
    def send(self,message):
        if message.get('ready'):
            assert Path(message['feedback_file']).is_file()
        self.messages.append(message)
    def close(self):self.closed=True


class Device:
    enabled=False;stale=False;created=[]
    def __init__(self,modules,permit):
        assert permit.read_only
        self.__class__.created.append(self);self.can_opened=False;self.closed=False
        self.audit=type('Audit',(),dict(counts=Counter(mode_query=8),unexpected=[]))()
        self.feedback=type('Feedback',(),dict(metrics={'source':'stub-kernel'}))()
    def attach(self,epoch,lease):
        assert lease.file is not None
        self.epoch=epoch;self.can_opened=True;self.modes=[1]*8
    def snapshot(self,epoch):
        stamp=time.time_ns()-(200_000_000 if self.stale else 1_000_000)
        self.audit.counts['state_query']+=8
        return dict(timestamp_ns=stamp,axis_timestamp_ns=[stamp]*8,interface='can1',
            qpos_rad=[0.]*8,qvel_rad_s=[0.]*8,qtorque_nm=[0.]*8,motor_status_codes=[1 if self.enabled else 0]*8)
    def bus_status(self):return dict(healthy=True,writes_ok=sum(self.audit.counts.values()))
    def close(self,epoch):self.closed=True
    def enable(self,*a):raise AssertionError('No query publisher may enable')
    def disable(self,*a):raise AssertionError('No query publisher may disable')
    def send(self,*a):raise AssertionError('No query publisher may send MIT')


class QueryPublisherCases(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup)
        self.root=Path(self.temp.name);Device.created=[];Device.enabled=False;Device.stale=False
        self.modules=dict(root=self.root,plan={'plan_sha256':'a'*64})
        self.ready=Ready()
    def run_owner(self,**kw):
        return run_query_owner('unused',self.root/'run','session',StopAfter(),self.ready,
            modules_factory=lambda _:self.modules,device_factory=Device,
            link_reader=kw.pop('link_reader',lambda:{'flags':['UP'],'linkinfo':{'info_data':{'state':'ERROR-ACTIVE'}}}),**kw)
    def test_fresh_file_ready_preserves_source_time_and_closes_without_actuation(self):
        result=self.run_owner()
        self.assertTrue(result['passed'],result);self.assertEqual(result['distinct_snapshots'],30)
        self.assertEqual(result['control_frames_transmitted'],0);self.assertTrue(Device.created[0].closed)
        state=json.loads((self.root/'run/feedback_latest.json').read_text())
        self.assertEqual(state['timestamp_ns'],min(state['axis_timestamp_ns']))
        self.assertEqual(state['session'],'session');self.assertEqual(state['generation'],0)
        self.assertEqual(len(self.ready.messages),1);self.assertTrue(self.ready.messages[0]['ready'])
    def test_enabled_motor_is_reported_without_takeover_or_disable(self):
        Device.enabled=True;result=self.run_owner()
        self.assertFalse(result['passed']);self.assertIn('no takeover',result['error'])
        self.assertTrue(Device.created[0].closed);self.assertFalse(self.ready.messages[0]['ready'])
    def test_stale_source_cannot_be_published_with_new_timestamp(self):
        Device.stale=True;result=self.run_owner()
        self.assertFalse(result['passed']);self.assertIn('expired',result['error'])
        self.assertFalse((self.root/'run/feedback_latest.json').exists())
    def test_existing_canonical_owner_is_not_opened_a_second_time(self):
        lease=OwnerLease(self.root/'left_arm_commissioning/can1-control.lock');lease.acquire()
        try:result=self.run_owner()
        finally:lease.release()
        self.assertFalse(result['passed']);self.assertEqual(Device.created,[])
    def test_record_failure_ends_query_owner_and_closes_device(self):
        class BrokenRecords:
            def __init__(self,*a):pass
            def health(self):raise OSError('injected disk failure')
            def close(self):pass
        with patch('runtime_services.BoundedRecorder',BrokenRecords):result=self.run_owner()
        self.assertFalse(result['passed']);self.assertIn('disk failure',result['error'])
        self.assertTrue(Device.created[0].closed)
    def test_unbounded_lifetime_is_rejected_before_device_attach(self):
        result=self.run_owner(maximum_s=100.)
        self.assertFalse(result['passed']);self.assertEqual(Device.created,[])
    def test_kernel_error_passive_is_rejected_before_any_device_open(self):
        result=self.run_owner(link_reader=lambda:{'flags':['UP'],'linkinfo':{'info_data':{'state':'ERROR-PASSIVE'}}})
        self.assertFalse(result['passed']);self.assertEqual(Device.created,[])
        self.assertIn('ERROR-ACTIVE',result['error'])
    def test_link_failure_during_run_cannot_be_qualified_by_clean_sdk_counters(self):
        calls=[]
        def link():
            calls.append(1)
            return {'flags':['UP'],'linkinfo':{'info_data':{'state':'ERROR-ACTIVE' if len(calls)==1 else 'ERROR-PASSIVE'}}}
        result=self.run_owner(link_reader=link)
        self.assertFalse(result['passed']);self.assertTrue(Device.created[0].closed)


class ShadowLifecycleCases(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup)
        self.root=Path(self.temp.name)
    def run_shadow(self,owner,runner):
        return native_camera_shadow(manifest='unused',geometry='unused',prompt='bottle',endpoint='unused',
            output=self.root/'shadow',owner_factory=owner,camera_runner=runner)
    def test_startup_failure_closes_owner_and_never_opens_camera(self):
        seen=[]
        class Owner:
            def __init__(self,*a):pass
            def start(self):raise RuntimeError('query unavailable')
            def close(self):seen.append('closed');return {'passed':False}
        result=self.run_shadow(Owner,lambda **kw:seen.append('camera'))
        self.assertFalse(result['passed']);self.assertEqual(seen,['closed'])
    def test_camera_exception_always_stops_query_publisher(self):
        seen=[]
        class Owner:
            def __init__(self,*a):pass
            def start(self):return dict(feedback_file='stub')
            def fault(self):return None
            def close(self):seen.append('closed');return {'passed':True}
        def camera(**kw):raise ValueError('camera disconnected')
        result=self.run_shadow(Owner,camera)
        self.assertFalse(result['passed']);self.assertEqual(seen,['closed'])
    def test_same_session_is_used_by_owner_and_camera_and_no_execution_is_eligible(self):
        sessions=[]
        class Owner:
            def __init__(self,manifest,output,session):sessions.append(session)
            def start(self):return dict(feedback_file='stub')
            def fault(self):return None
            def close(self):return dict(passed=True,can_opened=True,control_frames_transmitted=0)
        def camera(**kw):
            sessions.append(kw['session']);self.assertIsNone(kw['owner_fault']());return {'passed':True}
        result=self.run_shadow(Owner,camera)
        self.assertTrue(result['passed']);self.assertEqual(sessions[0],sessions[1])
        self.assertFalse(result['execution_eligible']);self.assertEqual(result['actions_executed'],0)
    def test_owner_close_failure_cannot_be_relabelled_success(self):
        class Owner:
            def __init__(self,*a):pass
            def start(self):return dict(feedback_file='stub')
            def fault(self):return None
            def close(self):raise RuntimeError('query cleanup failed')
        result=self.run_shadow(Owner,lambda **kw:{'passed':True})
        self.assertFalse(result['passed']);self.assertTrue(result['close_errors'])
    def test_capture_only_never_invokes_policy_runner_or_claims_policy_validation(self):
        class Owner:
            def __init__(self,*a):pass
            def start(self):return dict(feedback_file='stub')
            def fault(self):return None
            def close(self):return {'passed':True}
        with patch('native_camera_shadow.capture_probe',return_value={'passed':True,'new_inference_requests':0}) as probe:
            result=native_camera_shadow(manifest='unused',geometry='unused',prompt='bottle',endpoint='unused',
                output=self.root/'shadow',owner_factory=Owner,camera_runner=lambda **kw:self.fail('policy runner called'),capture_only=True)
        self.assertTrue(probe.called);self.assertTrue(result['passed'])
        self.assertEqual(result['scope'],'capture_only_preparation_no_policy_inference')


if __name__=='__main__':unittest.main()
