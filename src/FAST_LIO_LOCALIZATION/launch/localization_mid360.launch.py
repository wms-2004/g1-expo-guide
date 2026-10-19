import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, EnvironmentVariable, PythonExpression
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('fast_lio_localization')
    fastlio = get_package_share_directory('fast_lio')
    common = {k: LaunchConfiguration(k) for k in ('map_frame', 'odom_frame', 'body_frame', 'odom_topic')}
    common['use_sim_time'] = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    args = [DeclareLaunchArgument('map', description='Absolute path to prebuilt PCD map')]
    defaults = dict(start_lidar_bridge='false', network_interface='', rviz='true', start_fastlio='true', use_sim_time='false',
        map_frame='map', odom_frame='camera_init', body_frame='body',
        odom_topic='/Odometry', scan_topic='/cloud_registered',
        config=os.path.join(share, 'config', 'localization.yaml'),
        fastlio_config=os.path.join(fastlio, 'config', 'mid360.yaml'))
    args += [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
    return LaunchDescription(args + [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('lidar_pkg'), 'launch', 'sensors.launch.py')),
            condition=IfCondition(LaunchConfiguration('start_lidar_bridge')),
            launch_arguments={'network_interface': LaunchConfiguration('network_interface')}.items()),
        Node(package='fast_lio', executable='fastlio_mapping', name='laserMapping',
            condition=IfCondition(LaunchConfiguration('start_fastlio')), output='screen',
            parameters=[LaunchConfiguration('fastlio_config'),
                {'use_sim_time': common['use_sim_time'], 'pcd_save.pcd_save_en': False,
                 'preprocess.lidar_type': ParameterValue(PythonExpression([
                     "1 if '", EnvironmentVariable('G1_SENSOR_BACKEND', default_value='dds'),
                     "' == 'livox' else 5"]), value_type=int)}]),
        Node(package='fast_lio_localization', executable='global_localization.py',
            name='global_localization', output='screen',
            parameters=[LaunchConfiguration('config'), common,
                {'map_path': ParameterValue(LaunchConfiguration('map'), value_type=str),
                 'scan_topic': LaunchConfiguration('scan_topic')}]),
        Node(package='fast_lio_localization', executable='transform_fusion.py',
            name='transform_fusion', output='screen', parameters=[common]),
        Node(package='rviz2', executable='rviz2', condition=IfCondition(LaunchConfiguration('rviz')),
            arguments=['-d', os.path.join(share, 'rviz_cfg', 'localization_ros2.rviz')],
            parameters=[{'use_sim_time': common['use_sim_time']}]),
    ])
