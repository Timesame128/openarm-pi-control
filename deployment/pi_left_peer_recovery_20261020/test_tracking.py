import json
from pathlib import Path
import subprocess
import sys
import unittest
from types import SimpleNamespace
import numpy as np
from plan import make_plan, roundtrip_ok, LeftArmModel
import test_audit as passive
from run_check import Supervisor

class TrackingChecks(unittest.TestCase):
    def test_unexpected_hardware_disable_stops_supervisor_immediately(self):
        monitor=object.__new__(Supervisor)
        monitor.error=None;monitor.q=None;monitor.require_enabled=True
        monitor.audit=SimpleNamespace(all_status=lambda *args: False)
        with self.assertRaisesRegex(RuntimeError,'Hardware disabled early'):
            monitor.wait(lambda:False,1,SimpleNamespace(poll=lambda:None))

    def test_plans_preserve_envelopes_and_speed(self):
        model=LeftArmModel.load()
        for a in (.5,1.,3.):
            p=make_plan(model,np.zeros(8),4,a)
            rows=np.array(p['positions_rad'])
            np.testing.assert_array_equal(rows[-1],np.zeros(7))
            np.testing.assert_array_equal(rows[:,[0,1,2,4,5,6]],np.zeros((5,6)))
            self.assertAlmostEqual(rows[:,3].max(),np.deg2rad(a))
            self.assertLessEqual(p['maximum_command_speed_deg_s'],.25+1e-9)
            self.assertLess(p['times_s'][-1]+10,65 if a==3 else 40)
            self.assertAlmostEqual(p['times_s'][-1]-p['times_s'][-2],8.)
            self.assertAlmostEqual(p['times_s'][2]-p['times_s'][1],8.)
        self.assertFalse(roundtrip_ok(np.deg2rad(.30),0,.5))
        self.assertFalse(roundtrip_ok(np.deg2rad(.49),np.deg2rad(.2),.5))
        self.assertTrue(roundtrip_ok(np.deg2rad(.46),np.deg2rad(.04),.5))

    def test_failed_prior_stage_rejected_before_hardware(self):
        r=subprocess.run([sys.executable,str(Path(__file__).with_name('run_check.py')),
                          '--excursion-deg','3','--execute','--reference','missing.json'],capture_output=True,text=True)
        self.assertNotEqual(r.returncode,0)
        self.assertIn('successful smaller stage',r.stderr)

    def test_peer_audit_accepts_configured_gravity_and_rejects_excess(self):
        helper=passive.PassiveAuditTests()
        def mit(kp,kd,ff):
            r=passive.frame(4,0,1.);b=bytearray.fromhex(r['data_hex'])
            p=int(kp*4095/500);d=int(kd*4095/5);f=int((ff+28)*4095/56)
            b[3]=(b[3]&240)|(p>>8);b[4]=p&255;b[5]=d>>4;b[6]=((d&15)<<4)|(f>>8);b[7]=f&255
            r['data_hex']=b.hex();return r
        key='peer_gains_and_gravity_envelope_valid'
        self.assertTrue(helper.close_synthetic([mit(190,2.2,.3)],execute=False)[key])
        self.assertFalse(helper.close_synthetic([mit(190,0,.3)],execute=False)[key])
        self.assertFalse(helper.close_synthetic([mit(190,2.2,3.2)],execute=False)[key])

if __name__=='__main__':unittest.main()
