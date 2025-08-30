import os
from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    #parameter_file = LaunchConfiguration('params_file')
    config_file_path = "/home/c/weston_ws/sc/src/sc/config/config_ntu.yaml"
    params_declare = DeclareLaunchArgument(
        'params_file',
        default_value=config_file_path,
        description='FPath to the ROS2 parameters file to use.'
    )

    place_recognition_node = Node(
        package='sc',
        executable='sc_locator',
        name='sc_locator',
        output='screen',
        parameters=[LaunchConfiguration('params_file')]
    )

    return LaunchDescription([
        params_declare,
        place_recognition_node
    ])