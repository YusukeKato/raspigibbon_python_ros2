from math import isfinite
from pathlib import Path

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from raspigibbon_python_driver import GibbonConfig
from raspigibbon_python_ros2.model import servo_limits


def nodes(context):
    share = Path(get_package_share_directory('raspigibbon_python_ros2'))
    config_file = LaunchConfiguration('config_file').perform(context)
    config = GibbonConfig.from_toml(config_file) if config_file else GibbonConfig()
    offset = float(LaunchConfiguration('tcp_offset').perform(context))
    if not isfinite(offset) or offset <= 0:
        raise ValueError('tcp_offset must be a positive distance in metres')
    mappings = {'tcp_offset': str(offset)}
    for number in range(1, 6):
        low, high = servo_limits(config.joints[f'joint{number}'])
        if low >= high:
            raise ValueError(f'No usable range for joint{number}')
        mappings.update({f'j{number}_low': str(low), f'j{number}_high': str(high)})
    xml = xacro.process_file(str(share / 'urdf/raspigibbon.urdf.xacro'), mappings=mappings).toxml()
    description = {'robot_description': ParameterValue(xml, value_type=str)}
    semantic = {'robot_description_semantic': ParameterValue(
        (share / 'config/raspigibbon.srdf').read_text(), value_type=str)}
    settings = yaml.safe_load((share / 'config/moveit.yaml').read_text())
    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[description], output='screen'),
        Node(package='moveit_ros_move_group', executable='move_group',
             parameters=[description, semantic, settings], output='screen'),
        Node(package='rviz2', executable='rviz2', arguments=['-d', str(share / 'config/moveit.rviz')],
             parameters=[description, semantic, {
                 'robot_description_kinematics': settings['robot_description_kinematics'],
                 # Let the four-axis arm choose an attainable orientation while dragging.
                 'robot_description_kinematics.arm.position_only_ik': True,
             }],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config_file', default_value=''),
        DeclareLaunchArgument('tcp_offset', default_value='0.050'),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=nodes),
    ])
