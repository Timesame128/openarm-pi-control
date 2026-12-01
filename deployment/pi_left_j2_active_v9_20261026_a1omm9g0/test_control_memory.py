import unittest
from unittest.mock import patch
from control_memory import memory_window


class MemoryTests(unittest.TestCase):
    def test_collection_precedes_bounded_window_and_restore_follows_cleanup(self):
        calls=[]
        with patch('control_memory.gc.isenabled',return_value=True),patch('control_memory.gc.collect',side_effect=lambda:calls.append('collect')),patch('control_memory.gc.disable',side_effect=lambda:calls.append('disable')),patch('control_memory.gc.enable',side_effect=lambda:calls.append('enable')):
            with memory_window():
                calls.append('control');calls.append('disable_and_verify_motors')
        self.assertEqual(calls,['collect','disable','control','disable_and_verify_motors','enable'])

    def test_exception_restores_callers_gc_state(self):
        with patch('control_memory.gc.isenabled',return_value=True),patch('control_memory.gc.collect'),patch('control_memory.gc.disable'),patch('control_memory.gc.enable') as restore:
            with self.assertRaises(RuntimeError):
                with memory_window():raise RuntimeError('control fault already handled by owner')
        restore.assert_called_once_with()

    def test_previously_disabled_gc_remains_disabled(self):
        with patch('control_memory.gc.isenabled',return_value=False),patch('control_memory.gc.collect') as collect,patch('control_memory.gc.disable') as disable,patch('control_memory.gc.enable') as enable:
            with memory_window():pass
        collect.assert_not_called();disable.assert_not_called();enable.assert_not_called()
