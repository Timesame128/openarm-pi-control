import unittest
from types import SimpleNamespace
from can_health import FIELDS,CANBusFault,bus_status,require_healthy

class Arm:
    def __init__(self,healthy):self.healthy=healthy;self.cleared=0
    def is_bus_healthy(self):return self.healthy
    def clear_bus_status(self):self.cleared+=1
    def get_bus_status(self):
        v={k:0 for k in FIELDS};v.update(write_no_buffer=SimpleNamespace(count=2),last_write_errno=105)
        return SimpleNamespace(**v)

class CANHealthTests(unittest.TestCase):
    def test_preserves_exact_errno_and_typed_counter_without_reset(self):
        a=Arm(False)
        with self.assertRaises(CANBusFault) as fault:require_healthy(a,'state_query_burst')
        self.assertEqual(fault.exception.status['last_write_errno'],105)
        self.assertEqual(fault.exception.status['write_no_buffer'],dict(count=2))
        self.assertEqual(fault.exception.phase,'state_query_burst');self.assertEqual(a.cleared,0)

    def test_healthy_path_does_not_clear_history(self):
        a=Arm(True);require_healthy(a,'control_burst');self.assertEqual(a.cleared,0)

if __name__=='__main__':unittest.main()
