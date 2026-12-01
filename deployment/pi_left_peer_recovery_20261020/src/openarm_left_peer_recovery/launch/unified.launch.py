"""Real CAN1 eight-axis launch. Motor enable is blocked unless explicit."""
from pathlib import Path
import math
import yaml
from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def description(allow, selected, reviewed, excursion_deg=.5):
    if excursion_deg not in (.5, 1., 3.): raise ValueError("Invalid staged amplitude")
    share = Path(get_package_share_directory('openarm_description'))
    source = f'''<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="openarm_left_peer_recovery">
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
    system = ET.SubElement(root, 'ros2_control', name='openarm_left_peer_recovery_hardware', type='system')
    hardware = ET.SubElement(system, 'hardware')
    ET.SubElement(hardware, 'plugin').text = 'openarm_left_peer_recovery/DirectionLeft'
    ET.SubElement(hardware, 'param', name='can_interface').text = 'can1'
    ET.SubElement(hardware, 'param', name='allow_motor_enable').text = allow
    ET.SubElement(hardware, 'param', name='direction_joint').text = str(selected)
    ET.SubElement(hardware, 'param', name='excursion_deg').text = str(excursion_deg)
    package = Path(get_package_share_directory('openarm_left_peer_recovery'))
    gains = yaml.safe_load((package/'config/peer.yaml').read_text())
    kp = list(map(float,gains['control_gains']['kps'][:7]))+[5.]
    kd = list(map(float,gains['control_gains']['kds'][:7]))+[.1]
    if kp != [230.,230.,190.,190.,30.,30.,30.,5.] or kd != [2.7,2.7,2.2,2.2,1.5,1.5,1.5,.1]:
        raise ValueError('Peer gain profile changed; review required')
    if gains['joint_offsets']['left_arm'] != [0.]*8:
        raise ValueError('Expected the reviewed zero-offset peer configuration')
    ET.SubElement(hardware,'param',name='gravity_model').text=str(package/'model/peer_inertial.xml')
    for i, (p, d) in enumerate(zip(kp, kd), 1):
        ET.SubElement(hardware, 'param', name=f'kp{i}').text = repr(p)
        ET.SubElement(hardware, 'param', name=f'kd{i}').text = repr(d)
    if allow == 'true':
        if len(reviewed) != 8 or not all(math.isfinite(q) for q in reviewed):
            raise ValueError('Eight finite reviewed raw motor angles are required before enable')
        for i, value in enumerate(reviewed, 1):
            ET.SubElement(hardware, 'param', name=f'expected{i}').text = repr(value)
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
    selected = int(LaunchConfiguration('direction_joint').perform(context))
    if selected != 4:
        raise ValueError('This entry only permits J4')
    excursion_deg = float(LaunchConfiguration('excursion_deg').perform(context))
    raw = LaunchConfiguration('reviewed_anchor').perform(context)
    reviewed = [float(x) for x in raw.split(',')] if raw else []
    config = str(Path(get_package_share_directory('openarm_left_peer_recovery')) / 'config/controllers.yaml')
    controllers = ['joint_state_broadcaster']
    if allow == 'true':
        controllers += ['left_joint_trajectory_controller']
    return [Node(package='controller_manager', executable='ros2_control_node',
                 namespace='openarm_left_peer_recovery', output='screen',
                 parameters=[{'robot_description': description(allow, selected, reviewed, excursion_deg)}, config]),
            TimerAction(period=0.8, actions=[Node(
                package='controller_manager', executable='spawner', output='screen',
                arguments=controllers + ['-c', '/openarm_left_peer_recovery/controller_manager', '--activate-as-group'])])]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('allow_motor_enable', default_value='false'),
                              DeclareLaunchArgument('direction_joint', default_value='4'),
                              DeclareLaunchArgument('excursion_deg', default_value='0.5'),
                              DeclareLaunchArgument('reviewed_anchor', default_value=''),
                              OpaqueFunction(function=start)])
