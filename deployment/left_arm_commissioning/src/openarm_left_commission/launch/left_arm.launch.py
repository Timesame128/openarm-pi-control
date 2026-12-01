"""Real single-left-arm commissioning; hardware writes are blocked by default."""
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def robot_description(allow_enable):
    share = Path(get_package_share_directory("openarm_left_commission"))
    root = ET.fromstring(xacro.process_file(str(share / "urdf/left_arm.urdf.xacro")).toxml())
    if root.findall("ros2_control"):
        raise RuntimeError("Unexpected upstream hardware block")
    system = ET.SubElement(root, "ros2_control", name="left_arm_commission_hardware", type="system")
    hardware = ET.SubElement(system, "hardware")
    ET.SubElement(hardware, "plugin").text = "openarm_left_commission/LeftArm"
    ET.SubElement(hardware, "param", name="can_interface").text = "can1"
    ET.SubElement(hardware, "param", name="allow_motor_enable").text = allow_enable
    # Extract the actual left model's reflected limits rather than copying right-arm bounds.
    for index in range(1, 8):
        name = f"openarm_left_joint{index}"
        model_joint = root.find(f"joint[@name='{name}']")
        if model_joint is None or model_joint.find("limit") is None:
            raise RuntimeError(f"Missing model joint or limit: {name}")
        limits = model_joint.find("limit").attrib
        for bound in ("lower", "upper"):
            ET.SubElement(hardware, "param", name=f"{bound}{index}").text = limits[bound]
        joint = ET.SubElement(system, "joint", name=name)
        command = ET.SubElement(joint, "command_interface", name="position")
        for label, value in (("min", limits["lower"]), ("max", limits["upper"])):
            ET.SubElement(command, "param", name=label).text = value
        for interface in ("position", "velocity", "effort"):
            ET.SubElement(joint, "state_interface", name=interface)
    return ET.tostring(root, encoding="unicode")


def start(context):
    allow = LaunchConfiguration("allow_motor_enable").perform(context)
    if allow not in ("true", "false"):
        raise ValueError("allow_motor_enable must be true or false")
    description = {"robot_description": robot_description(allow)}
    config = str(Path(get_package_share_directory("openarm_left_commission")) / "config/controllers.yaml")
    manager = Node(package="controller_manager", executable="ros2_control_node",
                   namespace="openarm_left", output="screen", parameters=[description, config])
    broadcaster = Node(package="controller_manager", executable="spawner", output="screen",
                       arguments=["joint_state_broadcaster", "-c", "/openarm_left/controller_manager"])
    actions = [
        manager,
        Node(package="robot_state_publisher", executable="robot_state_publisher", namespace="openarm_left",
             output="screen", parameters=[description]),
        TimerAction(period=1.0, actions=[broadcaster]),
        RegisterEventHandler(OnProcessExit(target_action=manager, on_exit=[
            EmitEvent(event=Shutdown(reason="Left arm controller manager exited"))])),
    ]
    if allow == "true":
        actions.append(TimerAction(period=1.0, actions=[Node(
            package="controller_manager", executable="spawner", output="screen",
            arguments=["left_joint_trajectory_controller", "-c", "/openarm_left/controller_manager"])]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("allow_motor_enable", default_value="false",
                              description="Explicitly allow seven arm motors; gripper remains excluded."),
        OpaqueFunction(function=start),
    ])
