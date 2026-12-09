"""Compatibility entry for the read-only ROS 2 publisher."""
from pathlib import Path
import sys

sys.path.append(str(Path(__file__).resolve().parents[2] / "src"))
from openarm_ros2.openarm_hardware.ros2_readonly_feedback import ReadOnlyFeedback, main

if __name__ == "__main__":
    main()
