"""Compatibility entry for shared joint references."""
from _workspace import redirect

redirect(__name__, "openarm_ros2.openarm.joint_reference")
