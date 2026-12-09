"""Read-only installation, interface and arm configuration summary."""
import json
from dataclasses import asdict

from . import Arm, CANManager, OpenArmError


def main():
    manager = CANManager()
    channels = manager.discover()
    result = {"interfaces": [dict(asdict(c), statistics=manager.communication_status(c)) for c in channels],
              "pairs": manager.pair_can_channels(channels), "arms": {}}
    for side in ("left", "right"):
        try:
            arm = Arm(side)
            result["arms"][side] = {
                "config": str(arm.path), "interface": arm.interface,
                "calibration_verified": arm.calibrated, "hardware_enabled_in_config": arm.hardware_enabled,
                "interface_up_fd": any(c.name == arm.interface and c.fd and c.up and not c.virtual
                                       for c in channels),
            }
        except OpenArmError as exc:
            result["arms"][side] = {"error": type(exc).__name__, "detail": str(exc)}
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
