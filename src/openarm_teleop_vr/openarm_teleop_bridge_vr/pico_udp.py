"""Receive OpenArmX PICO 6.x OpenXR samples in the existing relative clutch."""
import socket
import struct
import threading
import time

from openarm_teleop_vr.openarm_teleop_bridge_vr.vr_link import Link
from openarm_teleop_vr.openarm_teleop_vr.vr_pose import FRAME_NS, Sample

PORT = 5100
HANDS = {b"LEFT": "left", b"L": "left", b"RIGHT": "right", b"R": "right",
         b"LEFT_ABS": "left", b"RIGHT_ABS": "right"}
# Linux x86-64 uses the native timespec ABI. Python 3.12 omits this constant.
TIMESTAMPNS = getattr(socket, "SO_TIMESTAMPNS", 35)
TIMESPEC = struct.Struct("@ll")


def parse_hand(fields, side):
    # OpenArmX parseHandPayload: xyz, xyzw, trigger, grip, A B X Y, [rate], ns.
    if len(fields) not in (15, 16) or any(v not in (b"0", b"1") for v in fields[10:14]):
        raise ValueError("Incomplete controller packet")
    stamp = int(fields[-1])
    grip = float(fields[9])
    if not (0 < stamp < 2**63 and 0 <= grip <= 1):
        raise ValueError("Invalid timestamp or grip")
    left = side == "left"
    item = dict(hand=side, tracked=True, p=list(map(float, fields[1:4])),
                q=list(map(float, fields[4:8])), trigger=float(fields[8]), grip=grip > .5,
                record=left and fields[12] == b"1", fail=left and fields[13] == b"1")
    # The A edge is authoritative. Do not apply the APK's optional rate a second time.
    return item, fields[10] == b"1", stamp


def local_address(peer):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as route:
        route.connect((peer, PORT))
        return route.getsockname()[0]


class PicoLink(Link):
    def __init__(self, hand, source, preview=False):
        super().__init__(hand, preview)
        self.source = source
        self.instructions = f"官方 PICO APK · UDP {PORT} · 来源 {source}"
        self.should_exit = False
        self.stream = {}
        self.stamps = {}
        self.offset = {}
        self.modes = {}

    def expire(self, now):
        for side, (_, sent) in list(self.stream.items()):
            if now - sent > FRAME_NS:
                self.drop(side)

    def drop(self, side):
        self.samples.pop(side, None)
        self.stream.pop(side, None)
        if side == "right" or not self.preview:
            self.speed_button(None)

    def packet(self, data, peer, received_ns):
        now = time.monotonic_ns()
        self.expire(now)
        if peer != self.source or not 0 <= now - received_ns <= FRAME_NS:
            return
        fields = data.rstrip(b"\0").split()
        if not fields:
            return
        tag = fields[0].upper()
        if tag == b"CALIBRATE_DONE" or tag == b"MODE" or fields[:2] == [b"CFG", b"POSE_MODE"]:
            # Changing the pose origin or AIM/GRIP invalidates both anchors.
            value = fields[2:3] if tag == b"CFG" else fields[1:2]
            if tag == b"CALIBRATE_DONE" or self.modes.get(tag) != value:
                self.lost()
                self.stream.clear()
                self.modes[tag] = value
            return
        side = HANDS.get(tag)
        if not side:
            return
        # Some builds send both streams. Do not alternate frames of reference mid-grip.
        absolute = tag.endswith(b"_ABS")
        if side in self.stream and self.stream[side][0] != absolute:
            return
        try:
            item, a, stamp = parse_hand(fields, side)
            key = (side, absolute)
            if stamp <= self.stamps.get(key, 0):
                return
            # Sender and receiver clocks need not share an epoch. Extra transit delay
            # consumes the same 150 ms budget as time spent in the kernel socket queue.
            delta = received_ns - stamp
            offset = min(delta, self.offset.get(key, delta))
            sent = stamp + offset
            if now - sent > FRAME_NS:
                return
            if side in self.sides:
                sample = self.parse_sample(side, item, sent)
            else:
                sample = Sample.parse(item, sent, 0)
        except (ValueError, OverflowError):
            self.drop(side)
            return
        self.offset[key], self.stamps[key] = offset, stamp
        self.stream[side] = absolute, sent
        if side in self.sides:
            self.samples[side] = sample
        if side == "right":
            self.speed_button(a if self.preview or self.read("left") is not None else None)

    def receive(self, sock):
        try:
            with sock:
                while not self.should_exit:
                    try:
                        data, ancillary, flags, peer = sock.recvmsg(512, socket.CMSG_SPACE(TIMESPEC.size))
                    except socket.timeout:
                        self.expire(time.monotonic_ns())
                        continue
                    if flags & (socket.MSG_TRUNC | socket.MSG_CTRUNC):
                        continue
                    for level, kind, buf in ancillary:
                        if level == socket.SOL_SOCKET and kind == TIMESTAMPNS:
                            sec, ns = TIMESPEC.unpack(buf)
                            age = time.time_ns() - (sec * 1_000_000_000 + ns)
                            self.packet(data, peer[0], time.monotonic_ns() - max(0, age))
                            break
        finally:
            self.lost()
            self.should_exit = True

    def start(self):
        address = local_address(self.source)
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            sock.setsockopt(socket.SOL_SOCKET, TIMESTAMPNS, 1)
            sock.settimeout(.02)
            sock.bind((address, PORT))
            self.endpoint = sock.getsockname()
        except OSError:
            sock.close()
            raise
        self.thread = threading.Thread(target=self.receive, args=(sock,), daemon=True)
        self.thread.start()
        return self
