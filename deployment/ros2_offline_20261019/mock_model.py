"""Load the installed official model, refusing every non-mock hardware plugin."""
from pathlib import Path
from xml.etree import ElementTree as ET

import xacro
from ament_index_python.packages import get_package_share_directory

NAMESPACE = "/openarm_mock"
PLUGIN = "mock_components/GenericSystem"
CONTROLLERS = [
    "joint_state_broadcaster",
    "left_joint_trajectory_controller", "right_joint_trajectory_controller",
    "left_gripper_controller", "right_gripper_controller",
]


def arm_joints(side):
    return [f"openarm_{side}_joint{i}" for i in range(1, 8)]


def gripper_joint(side):
    return f"openarm_{side}_finger_joint1"


JOINTS = arm_joints("left") + [gripper_joint("left")] + arm_joints("right") + [gripper_joint("right")]


def load_mock_model():
    source = (Path(get_package_share_directory("openarm_description")) /
              "assets/robot/openarm_v2.0/urdf/openarm_v20.urdf.xacro")
    description = xacro.process_file(str(source), mappings={
        "arm_type": "v2.0", "bimanual": "true", "ros2_control": "true",
        "use_fake_hardware": "true", "can_fd": "true",
        "left_can_interface": "mock_unused", "right_can_interface": "mock_unused",
    }).toxml()
    root = ET.fromstring(description)
    systems = root.findall("ros2_control")
    if len(systems) != 2:
        raise RuntimeError("Expected exactly two mock hardware components")
    for system in systems:
        plugins = [p.text.strip() for p in system.findall("hardware/plugin")]
        if plugins != [PLUGIN]:
            raise RuntimeError(f"Refusing non-mock hardware: {plugins}")
    controlled = [j.attrib["name"] for s in systems for j in s.findall("joint")]
    if len(controlled) != 16 or set(controlled) != set(JOINTS):
        raise RuntimeError(f"Unexpected controlled joints: {controlled}")
    joints = {}
    for name in JOINTS:
        joint = root.find(f"joint[@name='{name}']")
        if joint is None or joint.attrib["type"] not in ("revolute", "prismatic"):
            raise RuntimeError(f"Unsupported joint type: {name}")
        limit = joint.find("limit")
        joints[name] = {
            "type": joint.attrib["type"],
            "unit": "rad" if joint.attrib["type"] == "revolute" else "m",
            "lower": float(limit.attrib["lower"]),
            "upper": float(limit.attrib["upper"]),
        }
    return description, {
        "source": str(source), "hardware_control": False,
        "components": {s.attrib["name"]: PLUGIN for s in systems},
        "joints": joints,
    }


def controller_parameters():
    """An independent 50 Hz, interpolating configuration for mock practice only."""
    manager = {"update_rate": 50}
    result = {"controller_manager": {"ros__parameters": manager}}
    manager["joint_state_broadcaster"] = {
        "type": "joint_state_broadcaster/JointStateBroadcaster"}
    for side in ("left", "right"):
        for suffix, joints in (("joint_trajectory_controller", arm_joints(side)),
                               ("gripper_controller", [gripper_joint(side)])):
            name = f"{side}_{suffix}"
            manager[name] = {"type": "joint_trajectory_controller/JointTrajectoryController"}
            result[name] = {"ros__parameters": {
                "joints": joints, "command_interfaces": ["position"],
                "state_interfaces": ["position"], "interpolation_method": "splines",
                "state_publish_rate": 25.0, "action_monitor_rate": 25.0,
                "allow_partial_joints_goal": False,
                "constraints": {
                    "stopped_velocity_tolerance": 0.01, "goal_time": 0.5,
                    **{joint: {"trajectory": 0.05, "goal": 0.001} for joint in joints},
                },
            }}
    return result
