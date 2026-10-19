"""Optional complete bringup. Do not run alongside another localization launch."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    nav = get_package_share_directory('g1_nav')
    loc = get_package_share_directory('fast_lio_localization')
    return LaunchDescription([
        DeclareLaunchArgument('pcd', description='Upright localization PCD'),
        DeclareLaunchArgument('map', description='2D map YAML aligned to PCD'),
        DeclareLaunchArgument('network_interface', default_value='eth0'),
        DeclareLaunchArgument('start_lidar_bridge', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('cmd_vel_topic', default_value='/cmd_vel'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(loc, 'launch', 'localization_mid360.launch.py')),
            launch_arguments={'map': LaunchConfiguration('pcd'), 'rviz': 'false',
                'network_interface': LaunchConfiguration('network_interface'),
                'start_lidar_bridge': LaunchConfiguration('start_lidar_bridge')}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(nav, 'launch', 'navigation.launch.py')),
            launch_arguments={'map': LaunchConfiguration('map'), 'rviz': LaunchConfiguration('rviz'),
                'cmd_vel_topic': LaunchConfiguration('cmd_vel_topic')}.items())])
