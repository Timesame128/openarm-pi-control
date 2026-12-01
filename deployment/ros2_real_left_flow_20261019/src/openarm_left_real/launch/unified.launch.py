"""Real CAN1 eight-axis launch. Motor enable is blocked unless explicit."""
from pathlib import Path
from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def description(allow):
    share = Path(get_package_share_directory('openarm_description'))
    source = f'''<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="openarm_left_real">
      <xacro:include filename="{share}/assets/robot/openarm_v2.0/urdf/utils/openarm_v20_robot.xacro"/>
      <xacro:property name="config_root" value="{share}/assets/robot/openarm_v2.0/config"/>
      <xacro:property name="preset" value="${{xacro.load_yaml(config_root + '/robot_presets/left_arm.yaml')}}"/>
      <xacro:openarm_v20_robot config_root="${{config_root}}" robot_preset="${{preset}}" collapse_internal_empty_links="true" emit_grasp_frame="false"/>
    </robot>'''
    document = xacro.parse(source)
    xacro.process_doc(document)
    root = ET.fromstring(document.toxml())
    if root.findall('ros2_control') or any('right' in j.get('name', '') for j in root.findall('joint')):
        raise ValueError('Expected left-only geometry without upstream hardware')
    # An empty encoder link records raw motor angle, with no jaw/finger geometry.
    ET.SubElement(root, 'link', name='openarm_left_raw_gripper_encoder')
    joint = ET.SubElement(root, 'joint', name='openarm_left_gripper_motor_joint', type='continuous')
    parent = root.find("joint[@name='openarm_left_joint7']/child").get('link')
    ET.SubElement(joint, 'parent', link=parent)
    ET.SubElement(joint, 'child', link='openarm_left_raw_gripper_encoder')
    ET.SubElement(joint, 'axis', xyz='0 0 1')
    system = ET.SubElement(root, 'ros2_control', name='openarm_left_real_hardware', type='system')
    hardware = ET.SubElement(system, 'hardware')
    ET.SubElement(hardware, 'plugin').text = 'openarm_left_real/UnifiedLeft'
    ET.SubElement(hardware, 'param', name='can_interface').text = 'can1'
    ET.SubElement(hardware, 'param', name='allow_motor_enable').text = allow
    for i in range(1, 9):
        name = f'openarm_left_joint{i}' if i < 8 else 'openarm_left_gripper_motor_joint'
        bounds = (root.find(f"joint[@name='{name}']/limit").attrib if i < 8 else
                  {'lower': '-0.4', 'upper': '1.0472'})
        for bound in ('lower', 'upper'):
            ET.SubElement(hardware, 'param', name=f'{bound}{i}').text = bounds[bound]
        joint = ET.SubElement(system, 'joint', name=name)
        command = ET.SubElement(joint, 'command_interface', name='position')
        for key, bound in [('min', 'lower'), ('max', 'upper')]:
            ET.SubElement(command, 'param', name=key).text = bounds[bound]
        for key in ['position', 'velocity', 'effort']:
            ET.SubElement(joint, 'state_interface', name=key)
    return ET.tostring(root, encoding='unicode')


def start(context):
    allow = LaunchConfiguration('allow_motor_enable').perform(context)
    if allow not in ('true', 'false'):
        raise ValueError('Explicit boolean enable flag required')
    config = str(Path(get_package_share_directory('openarm_left_real')) / 'config/controllers.yaml')
    controllers = ['joint_state_broadcaster']
    if allow == 'true':
        controllers += ['left_joint_trajectory_controller', 'left_gripper_motor_controller']
    return [Node(package='controller_manager', executable='ros2_control_node',
                 namespace='openarm_left_real', output='screen',
                 parameters=[{'robot_description': description(allow)}, config]),
            TimerAction(period=0.8, actions=[Node(
                package='controller_manager', executable='spawner', output='screen',
                arguments=controllers + ['-c', '/openarm_left_real/controller_manager', '--activate-as-group'])])]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('allow_motor_enable', default_value='false'),
                              OpaqueFunction(function=start)])
