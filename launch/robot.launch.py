from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mock', default_value='false'),
        DeclareLaunchArgument('config_file', default_value=''),
        Node(package='raspigibbon_python_ros2', executable='arm_controller', output='screen',
             parameters=[{
                 'mock': ParameterValue(LaunchConfiguration('mock'), value_type=bool),
                 'config_file': ParameterValue(LaunchConfiguration('config_file'), value_type=str),
             }]),
    ])
