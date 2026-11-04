import gc,unittest
from unittest.mock import patch
from control_timing import Timing

class ControlTimingTests(unittest.TestCase):
    def test_control_excludes_automatic_gc_and_restores_prior_state(self):
        old=gc.isenabled()
        try:
            gc.enable();t=Timing();t.begin_control();self.assertFalse(gc.isenabled())
            t.end_control();self.assertTrue(gc.isenabled())
            gc.disable();t=Timing();t.begin_control();t.end_control();self.assertFalse(gc.isenabled())
        finally:
            if old:gc.enable()
            else:gc.disable()
    def test_wall_gap_and_cpu_work_are_recorded_separately_without_relaxing_guards(self):
        t=Timing()
        with patch('control_timing.time.monotonic',side_effect=[1.,1.004,1.15]),patch('control_timing.time.process_time',side_effect=[.1,.105]):
            t.begin();t.mark('feedback');first=t.record();t.begin();second=t.record()
        self.assertAlmostEqual(first['stages_ms']['feedback'],4.)
        self.assertAlmostEqual(second['interval_wall_s'],.15);self.assertAlmostEqual(second['interval_cpu_s'],.005)
        from execution_core import PhysicalBridge
        import numpy as np
        b=PhysicalBridge(np.zeros(8),np.zeros(8),np.zeros(8),np.zeros(8),1.)
        with self.assertRaisesRegex(ValueError,'Bridge cycle timeout'):b.update(np.zeros(8),np.zeros(8),1.10001)
    def test_diagnostic_gc_history_is_bounded(self):
        t=Timing()
        for _ in range(100):t.gc_event('start',{'generation':2});t.gc_event('stop',{'generation':2})
        self.assertEqual(len(t.events),32)

if __name__=='__main__':unittest.main()
