import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    robot = Path(get_package_share_directory('robot_bringup'))
    slam = Path(get_package_share_directory('slam_toolbox'))
    return LaunchDescription([
        SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', os.environ.get(
            'FASTRTPS_DEFAULT_PROFILES_FILE') or str(robot / 'config/fastdds.xml')),
        DeclareLaunchArgument('slam_params_file', default_value=str(robot / 'config/slam.yaml')),
        Node(package='robot_bringup', executable='drift_corrector', output='screen'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(slam / 'launch/online_async_launch.py')),
            launch_arguments={
                'use_sim_time': 'false',
                'slam_params_file': LaunchConfiguration('slam_params_file'),
            }.items(),
        ),
    ])
