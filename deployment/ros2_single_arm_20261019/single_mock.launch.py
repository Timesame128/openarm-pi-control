"""Left-only fake hardware, with no real hardware or right-arm launch option."""
import atexit
import sys
import tempfile
from pathlib import Path

import yaml
from launch import LaunchDescription
from launch_ros.actions import Node

sys.path.insert(0, str(Path(__file__).resolve().parent))
from single_model import CONTROLLERS, NAMESPACE, controller_parameters, load_model


def generate_launch_description():
    description, manifest = load_model()
    print("SINGLE LEFT MOCK ONLY:", manifest["components"], flush=True)
    with tempfile.NamedTemporaryFile(mode="w", prefix="openarm_left_mock_", suffix=".yaml", delete=False) as stream:
        yaml.safe_dump({NAMESPACE: controller_parameters()}, stream)
        config = stream.name
    atexit.register(lambda: Path(config).unlink(missing_ok=True))
    return LaunchDescription([
        Node(package="robot_state_publisher", executable="robot_state_publisher", namespace=NAMESPACE,
             parameters=[{"robot_description": description}], output="log",
             remappings=[("/tf", "tf"), ("/tf_static", "tf_static")]),
        Node(package="controller_manager", executable="ros2_control_node", namespace=NAMESPACE,
             parameters=[{"robot_description": description}, config], output="log"),
        Node(package="controller_manager", executable="spawner", namespace=NAMESPACE,
             arguments=CONTROLLERS + ["-c", f"{NAMESPACE}/controller_manager",
                                       "--controller-manager-timeout", "25"], output="screen"),
    ])
