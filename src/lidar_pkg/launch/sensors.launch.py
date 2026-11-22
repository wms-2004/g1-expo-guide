"""Select the robot DDS relay or its directly connected Livox MID360."""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    backend = LaunchConfiguration('sensor_backend')
    return LaunchDescription([
        DeclareLaunchArgument('sensor_backend', default_value=EnvironmentVariable(
            'G1_SENSOR_BACKEND', default_value='dds'), choices=['dds', 'livox']),
        DeclareLaunchArgument('network_interface', default_value='eth0'),
        DeclareLaunchArgument('imu_frame_id', default_value='livox_imu'),
        Node(package='lidar_pkg', executable='lidar_node', name='lidar_bridge',
             condition=IfCondition(PythonExpression(["'", backend, "' == 'dds'"])),
             parameters=[{'network_interface': LaunchConfiguration('network_interface'),
                          'imu_frame_id': LaunchConfiguration('imu_frame_id')}],
             output='screen'),
        Node(package='livox_ros_driver2', executable='livox_ros_driver2_node',
             name='livox_lidar_publisher',
             condition=IfCondition(PythonExpression(["'", backend, "' == 'livox'"])),
             parameters=[{'xfer_format': 1, 'multi_topic': 0, 'data_src': 0,
                 'publish_freq': 10.0, 'output_data_type': 0, 'frame_id': 'livox_frame',
                 'user_config_path': os.path.join(get_package_share_directory('livox_ros_driver2'),
                                                'config', 'MID360_config.json')}],
             remappings=[('/livox/lidar', '/cloud'), ('/livox/imu', '/imu')],
             output='screen'),
    ])
