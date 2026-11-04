import tempfile,unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock,patch
import numpy as np
from mission_executor import Mission

class StopConfirmationTests(unittest.TestCase):
    def exercise(self,final_status):
        with tempfile.TemporaryDirectory() as d:
            m=Mission.__new__(Mission);m.enabled=True;m.reader=(Mock(),Mock());m.pipe=None
            m.watch=Mock();m.recorder=None;m.lock=None;m.feedback=None;m.timing=Mock();m.observer=None
            m.session='test';m.generation=0;m.desired=np.zeros(8);m.a=SimpleNamespace(output=Path(d))
            m.plan=dict(maximum_policy_steps=3)
            m.stats=dict(initialization_qualified=False,checkpoint_actions_executed=0,checkpoint_steps_dispatched=0,
                return_completed=False,error='original ENOBUFS')
            m.guard=SimpleNamespace(peak_nominal=np.zeros(8),limited=0)
            events=[]
            def read(*_):
                events.append('read')
                return dict(motor_status_codes=[1 if len(events)==1 else final_status]*8)
            m.read_snapshot=read
            m.watch.wait.side_effect=lambda **_:events.append('watchdog_finished')
            with patch('mission_executor.time.sleep'),patch('mission_executor.bus_status',return_value=dict(healthy=False,last_write_errno=105)):
                m.close()
            self.assertEqual(events,['read','watchdog_finished','read'])
            self.assertEqual(m.reader[0].disable_all.call_count,3)
            self.assertEqual(m.stats['initial_stop_feedback']['motor_status_codes'],[1]*8)
            self.assertEqual(m.stats['error'],'original ENOBUFS');self.assertFalse(m.stats['passed'])
            return m.stats
    def test_rechecks_after_watchdog_and_preserves_original_fault(self):
        s=self.exercise(0);self.assertTrue(s['all_left_motors_disabled_after'])
    def test_missing_final_disable_confirmation_never_passes(self):
        s=self.exercise(1);self.assertFalse(s['all_left_motors_disabled_after'])

if __name__=='__main__':unittest.main()
