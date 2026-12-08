import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap


def generate_launch_description():
    robot = Path(get_package_share_directory('robot_bringup'))
    nav2 = Path(get_package_share_directory('nav2_bringup'))
    return LaunchDescription([
        DeclareLaunchArgument('map', description='Path to the saved map YAML'),
        DeclareLaunchArgument('params_file', default_value=str(robot / 'config/nav2.yaml')),
        SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', os.environ.get(
            'FASTRTPS_DEFAULT_PROFILES_FILE') or str(robot / 'config/fastdds.xml')),
        Node(package='robot_bringup', executable='drift_corrector', output='screen'),
        SetRemap(src='/odom', dst='/odometry/filtered'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(nav2 / 'launch/bringup_launch.py')),
            launch_arguments={
                'map': LaunchConfiguration('map'),
                'params_file': LaunchConfiguration('params_file'),
                'use_sim_time': 'false',
                'slam': 'False',
            }.items(),
        ),
    ])
