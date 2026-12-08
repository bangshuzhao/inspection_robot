from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('lslidar_driver'))
    params = str(share / 'params/lslidar_cx.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='false'),
        Node(package='lslidar_driver', executable='lslidar_driver_node',
             name='lslidar_driver_node', namespace='cx',
             parameters=[params], output='screen'),
        Node(package='robot_bringup', executable='lidar_self_filter',
             name='lidar_self_filter', namespace='cx',
             parameters=[params], output='screen'),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', str(share / 'rviz_cfg/lslidar_cx.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
