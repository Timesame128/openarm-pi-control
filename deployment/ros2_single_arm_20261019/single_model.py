"""Official left-only geometry plus one strictly mock ros2_control component."""
from pathlib import Path
from xml.etree import ElementTree as ET

import xacro

NAMESPACE = "/openarm_left_mock"
PLUGIN = "mock_components/GenericSystem"
COMPONENT = "openarm_left_mock_hardware"
JOINTS = [f"openarm_left_joint{i}" for i in range(1, 8)] + ["openarm_left_finger_joint1"]
GROUPS = {"left_joint_trajectory_controller": JOINTS[:7], "left_gripper_controller": JOINTS[7:]}
CONTROLLERS = ["joint_state_broadcaster", *GROUPS]


def controller_joints(name):
    if name not in GROUPS:
        raise ValueError(f"Controller is not in the single-left-arm allowlist: {name}")
    return GROUPS[name]


def validate_description(description):
    root = ET.fromstring(description)
    systems = root.findall("ros2_control")
    if len(systems) != 1 or systems[0].get("name") != COMPONENT:
        raise ValueError("Exactly one left-only mock hardware component is required")
    if [p.text.strip() for p in systems[0].findall("hardware/plugin")] != [PLUGIN]:
        raise ValueError("Real hardware plugins are prohibited in this entry")
    names = [j.get("name") for j in systems[0].findall("joint")]
    if names != JOINTS or any("right" in j.get("name", "") for j in root.findall("joint")):
        raise ValueError("Only the eight named left arm/gripper joints are allowed")
    return root


def load_model():
    source = Path(__file__).resolve().with_name("left_arm.urdf.xacro")
    root = ET.fromstring(xacro.process_file(str(source)).toxml())
    if root.findall("ros2_control"):
        raise ValueError("Unexpected upstream hardware block")
    specs = {}
    system = ET.SubElement(root, "ros2_control", name=COMPONENT, type="system")
    hardware = ET.SubElement(system, "hardware")
    ET.SubElement(hardware, "plugin").text = PLUGIN
    for name in JOINTS:
        model_joint = root.find(f"joint[@name='{name}']")
        if model_joint is None or model_joint.get("type") != "revolute":
            raise ValueError(f"Expected the installed revolute model joint: {name}")
        limits = model_joint.find("limit").attrib
        specs[name] = {"type": "revolute", "unit": "rad",
                       "lower": float(limits["lower"]), "upper": float(limits["upper"])}
        joint = ET.SubElement(system, "joint", name=name)
        ET.SubElement(joint, "command_interface", name="position")
        for interface in ("position", "velocity", "effort"):
            state = ET.SubElement(joint, "state_interface", name=interface)
            ET.SubElement(state, "param", name="initial_value").text = "0.0"
    description = ET.tostring(root, encoding="unicode")
    validate_description(description)
    return description, {"source": str(source), "hardware_control": False, "arm_side": "left",
                         "components": {COMPONENT: PLUGIN}, "joint_order": JOINTS, "joints": specs}


def controller_parameters():
    manager = {"update_rate": 50, "joint_state_broadcaster": {
        "type": "joint_state_broadcaster/JointStateBroadcaster"}}
    params = {"controller_manager": {"ros__parameters": manager}}
    for name, joints in GROUPS.items():
        manager[name] = {"type": "joint_trajectory_controller/JointTrajectoryController"}
        params[name] = {"ros__parameters": {
            "joints": joints, "command_interfaces": ["position"], "state_interfaces": ["position"],
            "interpolation_method": "splines", "state_publish_rate": 25.0, "action_monitor_rate": 25.0,
            "allow_partial_joints_goal": False,
            "constraints": {"stopped_velocity_tolerance": 0.01, "goal_time": 0.5,
                            **{j: {"trajectory": 0.05, "goal": 0.001} for j in joints}},
        }}
    return params
