"""Strict receive audit for the native left profile; no CAN opens on import.

Uses the classmate SDK encoder/decoder and a *receive-only* second SocketCAN
socket. The native SingleArmDriver remains the only command sender. Linux
SCM_TIMESTAMPNS is mandatory: Python read time is never substituted.
"""
from dataclasses import dataclass
import select
import socket
import struct
import time


class SafetyFault(RuntimeError):
    """A latched safety prerequisite or feedback failure."""

    def __init__(self, *args, code=None, joint=None, joints=()):
        super().__init__(*args)
        self.code = code
        self.joints = tuple(joints) if joint is None else tuple(dict.fromkeys((joint, *joints)))
        self.joint = self.joints[0] if self.joints else None


class UnsentCommandExpired(Exception):
    """Only the producer command expired, before any part of its packet was sent."""


@dataclass(frozen=True)
class AxisState:
    # error_code is deliberately parsed from wire D[0]. The bundled native
    # Python MotorStateResult does not expose its C++ error_code member.
    position: float
    velocity: float
    torque: float
    t_mos: int
    t_rotor: int
    error_code: int


@dataclass(frozen=True)
class Sample:
    """One verified eight-axis STATE or RID10 response batch."""
    values: tuple
    receipt_ns: tuple

    @property
    def sample_time_ns(self):
        return min(self.receipt_ns)


class NativeReplyAudit:
    """Bounded raw reply audit using the existing openarm_can decoder."""

    expected_modes = (1,) * 8
    MAX_AGE_NS = 100_000_000
    WINDOW_S = 0.08
    # Linux SO_TIMESTAMPNS. The receive path also checks the returned cmsg.
    SO_TIMESTAMPNS = getattr(socket, "SO_TIMESTAMPNS", 35)

    def __init__(self, sdk, motor_types, *, socket_factory=None,
                 clock_ns=time.time_ns, monotonic=time.monotonic):
        self.sdk = sdk
        self.clock_ns = clock_ns
        self.monotonic = monotonic
        self.motors = tuple(sdk.Motor(getattr(sdk.MotorType, name), i + 1, i + 17)
                            for i, name in enumerate(motor_types))
        factory = socket_factory or socket.socket
        self.sock = factory(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        try:
            # Other sockets' local TX loopback is on by default. Filter exact
            # standard reply IDs; do not treat SDK query/command TX as replies.
            filters = b"".join(struct.pack("=II", rid, 0xC00007FF)
                               for rid in range(0x11, 0x19))
            self.sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, filters)
            self.sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
            self.sock.setsockopt(socket.SOL_SOCKET, self.SO_TIMESTAMPNS, 1)
            # Include CAN error frames; an error must not masquerade as silence.
            self.sock.setsockopt(socket.SOL_CAN_RAW, 2, struct.pack("=I", 0x1FFFFFFF))
            self.sock.setblocking(False)
            self.sock.bind(("can1",))
        except BaseException:
            self.sock.close()
            raise

    def close(self):
        """Close only this passive receiver, never disable a motor."""
        self.sock.close()

    def _receive(self):
        try:
            raw, ancillary, flags, _address = self.sock.recvmsg(72, 128)
        except BlockingIOError:
            return None
        if flags & (socket.MSG_TRUNC | socket.MSG_CTRUNC):
            raise SafetyFault("Truncated CAN frame or kernel timestamp", code="can")
        stamp = None
        for level, kind, data in ancillary:
            if level == socket.SOL_SOCKET and kind == self.SO_TIMESTAMPNS:
                if len(data) != struct.calcsize("@ll"):
                    raise SafetyFault("Unsupported kernel timespec representation", code="can")
                seconds, ns = struct.unpack("@ll", data)
                if not 0 <= ns < 1_000_000_000:
                    raise SafetyFault("Invalid kernel timestamp", code="can")
                stamp = seconds * 1_000_000_000 + ns
        if stamp is None:
            raise SafetyFault("Missing kernel reception timestamp", code="can")
        if len(raw) != 72:
            raise SafetyFault("Expected native CAN-FD frame, not classical CAN", code="can")
        can_id, length, _fd_flags, _r0, _r1 = struct.unpack_from("=IBBBB", raw)
        if can_id & 0xE0000000:
            raise SafetyFault("CAN error, extended ID, or remote frame", code="can")
        if not 0x11 <= can_id <= 0x18 or length != 8:
            raise SafetyFault("Unexpected response ID or payload length", code="can",
                              joint=can_id - 0x10 if 0x11 <= can_id <= 0x18 else None)
        return can_id - 0x11, bytes(raw[8:16]), stamp

    def _decode(self, axis, data, kind):
        # The PARAM header starts with the full motor ID. In a STATE reply
        # byte 0 includes status, and bytes 1 and 2 are the encoder position.
        param_header = int.from_bytes(data[:2], "little") == axis + 1 and data[2] in (0x33, 0x55)
        if kind == "mode":
            if not param_header or data[2] != 0x33 or data[3] != 10:
                raise SafetyFault("Not the requested axis RID10 read reply", code="can", joint=axis + 1)
            result = self.sdk.CanPacketDecoder.parse_motor_param_data(list(data))
            if not result.valid or result.rid != 10 or result.value != self.expected_modes[axis]:
                raise SafetyFault(f"J{axis+1} RID10 mode {result.value}, expected {self.expected_modes[axis]}",
                                  code="mode" if result.valid and result.rid == 10 else "can", joint=axis + 1)
            return int(result.value)
        if param_header:
            raise SafetyFault("Ambiguous PARAM bytes rejected in STATE window", code="can", joint=axis + 1)
        if data[0] & 0x0F != axis + 1:
            raise SafetyFault("STATE motor ID mismatch", code="motor_id", joint=axis + 1)
        result = self.sdk.CanPacketDecoder.parse_motor_state_data(
            self.motors[axis], list(data))
        error_code = data[0] >> 4
        if not result.valid or error_code not in (0, 1):
            raise SafetyFault("Invalid state or motor fault status",
                              code="motor_fault" if error_code not in (0, 1) else "can", joint=axis + 1)
        return AxisState(result.position, result.velocity, result.torque,
                         result.t_mos, result.t_rotor, error_code)

    def sdk_state(self, motors, previous):
        """Read SDK motor values, retaining the kernel receipts that verify their age."""
        values = tuple(AxisState(m.get_position(), m.get_velocity(), m.get_torque(),
                                 m.get_state_tmos(), m.get_state_trotor(), m.get_error_code())
                       for m in motors)
        if len(values) != 8 or any(v.error_code != 1 for v in values):
            bad = tuple(i for i, v in enumerate(values, 1) if v.error_code != 1) if len(values) == 8 else ()
            code = "motor_id" if len(values) != 8 else (
                "motor_fault" if any(v.error_code not in (0, 1) for v in values) else "disabled")
            raise SafetyFault("Unexpected SDK motor count or enabled status during teaching",
                              code=code, joints=bad)
        observed = list(previous.values)
        stamps = list(previous.receipt_ns)
        for _ in range(64):  # Match the SDK's bounded recv_all burst.
            frame = self._receive()
            if frame is None:
                break
            axis, data, stamp = frame
            if stamp > self.clock_ns():
                raise SafetyFault("Future kernel receipt during SDK read", code="can", joint=axis + 1)
            if stamp <= stamps[axis]:
                continue
            observed[axis] = self._decode(axis, data, "state")
            stamps[axis] = stamp
            if observed[axis].error_code != 1:
                raise SafetyFault(f"J{axis+1} disabled during teaching", code="disabled", joint=axis + 1)
        if tuple(observed) != values or self.clock_ns() - min(stamps) > self.MAX_AGE_NS:
            return None  # Request fresh feedback for a stale or uncorroborated SDK cache.
        result = Sample(values, tuple(stamps))
        self.check_age(result)
        return result

    def collect(self, kind, request):
        """Collect eight distinct post-request receipts on the single owner's socket."""
        if kind not in ("state", "mode"):
            raise ValueError(kind)
        after_ns = self.clock_ns()
        request()
        deadline = self.monotonic() + self.WINDOW_S
        found = {}
        pre_request_count = 0
        while True:
            now = self.monotonic()
            if now >= deadline:
                break
            ready, _, _ = select.select([self.sock], [], [], min(0.005, deadline - now))
            if not ready:
                continue
            item = self._receive()
            if item is None:
                continue
            axis, data, stamp = item
            read_ns = self.clock_ns()
            age = read_ns - stamp
            if read_ns < after_ns or age < 0 or (stamp > after_ns and age > self.MAX_AGE_NS):
                if read_ns < after_ns:
                    reason = "clock moved backwards"
                elif age < 0:
                    reason = "future kernel receipt"
                else:
                    reason = "stale kernel receipt"
                raise SafetyFault(f"{kind} axis {axis + 1}: {reason}, age_ns={age}, "
                                  f"receipt_minus_request_ns={stamp - after_ns}",
                                  code="timeout" if read_ns >= after_ns and age >= 0 else "can", joint=axis + 1)
            if stamp <= after_ns:
                # Earlier traffic may belong to another request kind. A motor
                # fault status still matters even if this measurement is old.
                if data[0] >> 4 not in (0, 1):
                    raise SafetyFault(f"Pre-request motor fault status on axis {axis + 1}",
                                      code="motor_fault", joint=axis + 1)
                pre_request_count += 1
                continue
            # init_gripper_motor writes RID10. Its ACK can arrive after the
            # subsequent read was sent. Only a 0x33 read reply counts as evidence.
            if (kind == "mode" and axis == 7 and self.expected_modes[7] == 4
                    and data == bytes.fromhex("08 00 55 0a 04 00 00 00")):
                continue
            decoded = self._decode(axis, data, kind)
            if self.monotonic() >= deadline:
                break
            found[axis] = (decoded, stamp)
            if len(found) == 8:
                values, times = zip(*(found[i] for i in range(8)))
                sample = Sample(values, times)
                self.check_age(sample)
                return sample
        missing = [i + 1 for i in range(8) if i not in found]
        raise SafetyFault(f"Missing fresh {kind} replies from axes {missing}, "
                          f"pre-request frames discarded={pre_request_count}", code="timeout", joints=missing)

    def check_age(self, sample):
        """Recheck at the point of use, without refreshing any timestamp."""
        now = self.clock_ns()
        if len(sample.receipt_ns) != 8 or any(
                not 0 <= now - stamp <= self.MAX_AGE_NS for stamp in sample.receipt_ns):
            bad = tuple(i for i, stamp in enumerate(sample.receipt_ns, 1)
                        if not 0 <= now - stamp <= self.MAX_AGE_NS) if len(sample.receipt_ns) == 8 else ()
            raise SafetyFault("Eight-axis feedback is older than 100 ms", code="timeout", joints=bad)
