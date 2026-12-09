"""Compatibility entry for the Windows PICO relay."""
from pathlib import Path
import sys

sys.path.append(str(Path(__file__).resolve().parents[1] / "src"))
from openarm_teleop_vr.openarm_teleop_bridge_vr.pico_relay import forward, main

if __name__ == "__main__":
    main()
