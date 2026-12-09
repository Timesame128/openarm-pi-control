"""Read SocketCAN interface metadata without opening or configuring a bus."""
from collections.abc import Iterable
from dataclasses import dataclass
from pathlib import Path
import re

from .errors import CANInitializationError, InvalidParameterError


ARPHRD_CAN = 280
IFF_UP = 0x1
CANFD_MTU = 72


@dataclass(frozen=True)
class CANChannel:
    name: str
    up: bool
    fd: bool
    virtual: bool = False


def _channel_order(channel: CANChannel) -> tuple[str, int, str]:
    name = channel.name
    prefix = name.rstrip("0123456789")
    return prefix, int(name[len(prefix):] or -1), name


class CANManager:
    def __init__(self, root: str | Path = "/sys/class/net"):
        self.root = Path(root)

    def discover(self) -> tuple[CANChannel, ...]:
        """Include down and renamed CAN interfaces, with their current link settings."""
        channels = []
        try:
            for entry in self.root.iterdir():
                if not entry.is_dir() or int((entry / "type").read_text()) != ARPHRD_CAN:
                    continue
                flags = int((entry / "flags").read_text(), 0)
                mtu = int((entry / "mtu").read_text())
                # A virtual interface may have been renamed to can0 or can1.
                virtual = (entry.name.startswith(("vcan", "vxcan")) or
                           entry.resolve().parent.parts[-3:] == ("devices", "virtual", "net"))
                channels.append(CANChannel(entry.name, bool(flags & IFF_UP), mtu == CANFD_MTU, virtual))
        except (OSError, ValueError) as exc:
            raise CANInitializationError(f"Cannot read CAN interfaces under {self.root}: {exc}") from exc
        return tuple(sorted(channels, key=_channel_order))

    def communication_status(self, channel: CANChannel) -> dict[str, int | None]:
        """Read cumulative SocketCAN counters without consuming any motor feedback."""
        if not isinstance(channel, CANChannel) or not isinstance(channel.name, str) or (
                not channel.name or channel.name == ".." or Path(channel.name).name != channel.name):
            raise InvalidParameterError("Expected a discovered CAN channel")
        entry = self.root / channel.name
        counters = {}
        try:
            if int((entry / "type").read_text()) != ARPHRD_CAN:
                raise ValueError("Interface is no longer CAN")
            for name in ("rx_packets", "tx_packets", "rx_errors", "tx_errors", "rx_dropped", "tx_dropped"):
                try:
                    counters[name] = int((entry / "statistics" / name).read_text())
                except FileNotFoundError:
                    counters[name] = None
        except (OSError, ValueError) as exc:
            raise CANInitializationError(f"Cannot read CAN statistics for {channel.name}: {exc}") from exc
        return counters

    @staticmethod
    def pair_can_channels(channels: Iterable[CANChannel]) -> tuple[dict[str, str], ...]:
        """Suggest complete even-right/odd-left pairs only. Link readiness is separate."""
        numbers = set()
        for channel in channels:
            if not isinstance(channel, CANChannel) or not isinstance(channel.name, str):
                raise InvalidParameterError("Expected CANChannel objects with interface names")
            match = re.fullmatch(r"can(0|[1-9][0-9]*)", channel.name)
            if match and not channel.virtual:
                numbers.add(int(match[1]))
        return tuple(
            {"right_arm": f"can{n}", "left_arm": f"can{n + 1}"}
            for n in sorted(numbers) if n % 2 == 0 and n + 1 in numbers
        )
