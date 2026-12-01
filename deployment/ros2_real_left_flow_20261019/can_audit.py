"""Passive socket audit, independent of the SDK and ROS2 state publisher."""
import json
import socket
import struct
import threading
import time
from collections import Counter


class CANAudit:
    def __init__(self, run_dir):
        self.run_dir, self.frames, self.errors = run_dir, [], []
        self.latest_status = {}
        self.status_counts = {i: Counter() for i in range(1, 9)}
        self.stopping = threading.Event()
        self.channel = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        self.channel.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
        self.channel.bind(('can1',))
        self.channel.settimeout(0.1)
        self.worker = threading.Thread(target=self.capture, daemon=True)
        self.worker.start()

    def capture(self):
        try:
            while not self.stopping.is_set():
                try: frame, _, flags, _ = self.channel.recvmsg(72)
                except socket.timeout: continue
                can_id, size = struct.unpack_from('=IB', frame)
                data = frame[8:8 + size]
                stamp = time.time_ns()
                local = bool(flags & socket.MSG_DONTROUTE)
                self.frames.append({'timestamp_ns': stamp, 'can_id': can_id,
                                    'local': local, 'data_hex': data.hex()})
                i = can_id - 16
                if not local and i in self.latest_motor_ids and len(data) == 8:
                    if data[:4] == bytes([i, 0, 0x33, 10]): continue
                    if data[0] & 15 != i: raise RuntimeError('Raw response ID mismatch')
                    status = data[0] >> 4
                    self.latest_status[i] = (status, stamp)
                    self.status_counts[i][status] += 1
        except Exception as error:
            self.errors.append(repr(error))

    @property
    def latest_motor_ids(self): return range(1, 9)

    def all_status(self, status, since_ns=0):
        snapshot = self.latest_status.copy()
        return len(snapshot) == 8 and all(s == status and t > since_ns for s, t in snapshot.values())

    def close(self, execute, anchor):
        self.stopping.set(); self.worker.join(timeout=1); self.channel.close()
        (self.run_dir / 'can_frames.jsonl').write_text(''.join(json.dumps(f) + '\n' for f in self.frames))
        counts = Counter(); unexpected = []; targets = {i: [] for i in range(1, 9)}
        for frame in self.frames:
            if not frame['local']: continue
            i, data = frame['can_id'], bytes.fromhex(frame['data_hex'])
            if i == 0x7FF and len(data) == 8 and data[0] in range(1, 9) and data[1] == 0:
                if data[2:] == bytes([0xCC, 0, 0, 0, 0, 0]): counts['state_queries'] += 1; continue
                if data[2:] == bytes([0x33, 10, 0, 0, 0, 0]): counts['mode_reads'] += 1; continue
            if execute and i in range(1, 9) and len(data) == 8:
                if data == bytes([255] * 7 + [0xFC]): counts[f'enable_{i}'] += 1; continue
                if data == bytes([255] * 7 + [0xFD]): counts[f'disable_{i}'] += 1; continue
                if data != bytes([255] * 7 + [0xFE]):
                    counts[f'mit_{i}'] += 1
                    targets[i].append(((data[0] << 8) | data[1]) * 25 / 65535 - 12.5)
                    continue
            unexpected.append(frame)
        narrow = True
        if execute:
            for i, values in targets.items():
                if not values or anchor is None: narrow = False; continue
                delta = [q - anchor[i - 1] for q in values]
                low, high = ((-0.015, 0.11) if i == 8 else
                             (-0.0035, 0.0035) if i < 7 else (-0.021, 0.021))
                narrow &= min(delta) >= low and max(delta) <= high
        return {'counts': dict(counts), 'unexpected_frames': unexpected, 'errors': self.errors,
                'worker_closed': not self.worker.is_alive(), 'targets_within_test_envelope': bool(narrow),
                'raw_status_counts': {i: dict(c) for i, c in self.status_counts.items()},
                'all_eight_enabled_observed': all(c[1] >= 20 for c in self.status_counts.values()),
                'no_motor_faults': all(set(c).issubset({0, 1}) for c in self.status_counts.values()),
                'all_disabled_at_end': self.all_status(0)}
