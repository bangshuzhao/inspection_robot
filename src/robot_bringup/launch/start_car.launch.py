import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('robot_bringup'))
    lidar = Path(get_package_share_directory('lslidar_driver'))
    params = str(share / 'config/sensors.yaml')
    lidar_params = str(lidar / 'params/lslidar_cx.yaml')
    model = (share / 'model/fw_mid.urdf').read_text()
    chassis = IfCondition(LaunchConfiguration('chassis'))
    camera = IfCondition(LaunchConfiguration('camera'))
    visualize = IfCondition(LaunchConfiguration('visualize'))
    return LaunchDescription([
        DeclareLaunchArgument('chassis', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('camera', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('visualize', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('rviz_config', default_value=str(share / 'config/sensors.rviz')),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='Open the separate C32 RViz window'),
        DeclareLaunchArgument('converter', default_value='true', choices=['true', 'false']),
        SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', os.environ.get(
            'FASTRTPS_DEFAULT_PROFILES_FILE') or str(share / 'config/fastdds.xml')),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': model}], output='screen'),
        Node(package='lslidar_driver', executable='lslidar_driver_node',
             name='lslidar_driver_node', namespace='cx',
             parameters=[lidar_params], output='screen'),
        Node(package='robot_bringup', executable='lidar_self_filter',
             name='lidar_self_filter', namespace='cx',
             parameters=[lidar_params], output='screen'),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', str(lidar / 'rviz_cfg/lslidar_cx.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
        Node(package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
             name='cloud_to_scan', parameters=[params],
             remappings=[('cloud_in', '/cx/lslidar_point_cloud')], output='screen'),
        Node(package='yesense_std_ros2', executable='yesense_node_publisher',
             name='yesense_pub', parameters=[params], output='screen'),
        Node(package='astra_camera', executable='astra_camera_node', namespace='camera',
             name='camera', parameters=[params], condition=camera, output='screen'),
        Node(package='yhs_can_control', executable='yhs_can_control_node',
             name='yhs_can_control_node', condition=chassis,
             parameters=[params],
             remappings=[('odom', '/wheel/odom')], output='screen'),
        Node(package='robot_localization', executable='ekf_node',
             name='ekf_filter_node', parameters=[params], condition=chassis, output='screen'),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', LaunchConfiguration('rviz_config')],
             condition=visualize, output='screen'),
        Node(package='robot_bringup', executable='cmd_vel_converter',
             condition=IfCondition(LaunchConfiguration('converter')), output='screen'),
    ])
