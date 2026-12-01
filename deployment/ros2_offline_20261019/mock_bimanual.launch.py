"""Headless, mock-only OpenArm 2.0 dual-arm ROS2 bringup. No real-hardware switch."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from launch import LaunchDescription
from launch_ros.actions import Node
from mock_model import CONTROLLERS, NAMESPACE, controller_parameters, load_mock_model


def generate_launch_description():
    description, manifest = load_mock_model()  # Fail before starting any process.
    print("MOCK ONLY:", manifest["components"], flush=True)
    params = controller_parameters()
    # ros2_control_node needs controller-specific overrides in its parameter file.
    import tempfile
    import yaml
    import atexit
    fd = tempfile.NamedTemporaryFile(mode="w", suffix=".yaml", prefix="openarm_mock_",
                                     delete=False)
    namespaced = {NAMESPACE: params}
    yaml.safe_dump(namespaced, fd)
    fd.close()
    atexit.register(lambda: Path(fd.name).unlink(missing_ok=True))
    return LaunchDescription([
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             namespace=NAMESPACE, parameters=[{"robot_description": description}],
             output="log", remappings=[("/tf", "tf"), ("/tf_static", "tf_static")]),
        Node(package="controller_manager", executable="ros2_control_node",
             namespace=NAMESPACE,
             parameters=[{"robot_description": description}, fd.name], output="log"),
        Node(package="controller_manager", executable="spawner", namespace=NAMESPACE,
             arguments=CONTROLLERS + ["--controller-manager", f"{NAMESPACE}/controller_manager",
                                      "--controller-manager-timeout", "25"],
             output="screen"),
    ])
