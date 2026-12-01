"""Exercise passive CAN decoding and rejection with synthetic frames; no socket."""
from collections import Counter
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import struct
import threading
import time
import unittest

import numpy as np
from audit import DirectionAudit


def frame(i, q, seconds):
    encoded = round((q + 12.5) * 65535 / 25)
    data = struct.pack('>H', encoded) + bytes.fromhex('800000000800')
    return {'timestamp_ns': round(seconds * 1e9), 'can_id': i, 'local': True, 'data_hex': data.hex()}


class PassiveAuditTests(unittest.TestCase):
    def close_synthetic(self, frames, execute=True):
        with TemporaryDirectory() as directory:
            audit = object.__new__(DirectionAudit)
            audit.run_dir = Path(directory); audit.frames = frames; audit.errors = []
            audit.stopping = threading.Event()
            audit.worker = SimpleNamespace(join=lambda timeout: None, is_alive=lambda: False)
            audit.channel = SimpleNamespace(close=lambda: None)
            audit.status_counts = {i: Counter({0: 30}) for i in range(1, 9)}
            audit.latest_status = {i: (0, time.time_ns()) for i in range(1, 9)}
            return audit.close(execute, np.zeros(8), 4)

    def motion_frames(self, duration, changed=4, excursion=np.deg2rad(1.)):
        return ([frame(i, 0, 1 + i * .001) for i in range(1, 9)] +
                [frame(i, excursion if i == changed else 0, 1 + duration + i * .001)
                 for i in range(1, 9)])

    def test_allowed_single_axis_and_quantized_speed_accepted(self):
        result = self.close_synthetic(self.motion_frames(4))
        self.assertTrue(result['targets_within_single_joint_envelope'])
        self.assertTrue(result['encoded_targets_obey_speed_cap_with_quantization'])
        self.assertEqual(result['unexpected_frames'], [])

    def test_nonselected_axis_and_excessive_speed_rejected(self):
        wrong_axis = self.close_synthetic(self.motion_frames(4, changed=2, excursion=.01))
        self.assertFalse(wrong_axis['targets_within_single_joint_envelope'])
        too_fast = self.close_synthetic(self.motion_frames(.25))
        self.assertFalse(too_fast['encoded_targets_obey_speed_cap_with_quantization'])
        too_large = self.close_synthetic(self.motion_frames(8, excursion=np.deg2rad(1.4)))
        self.assertFalse(too_large['targets_within_single_joint_envelope'])

    def test_zero_writes_and_any_readonly_motion_are_unexpected(self):
        zero = {'timestamp_ns': 10**9, 'can_id': 4, 'local': True,
                'data_hex': (bytes([255] * 7 + [0xFE])).hex()}
        self.assertEqual(len(self.close_synthetic([zero])['unexpected_frames']), 1)
        readonly = self.close_synthetic([frame(4, 0, 1)], execute=False)
        self.assertFalse(readonly['targets_within_single_joint_envelope'])
        self.assertEqual(len(readonly['unexpected_frames']), 1)


if __name__ == '__main__':
    unittest.main()
