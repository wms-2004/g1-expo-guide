from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression, EnvironmentVariable
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    share = get_package_share_directory('fast_lio')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=os.path.join(share, 'config', 'mid360.yaml')),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('static_map', default_value='true'),
        DeclareLaunchArgument('point_filter_num', default_value=PythonExpression([
            "1 if '", LaunchConfiguration('static_map'), "'.lower() in ('true','1') else 3"])),
        DeclareLaunchArgument('level_world_to_gravity',default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='fast_lio', executable='fastlio_mapping', name='laserMapping',
             output='screen', parameters=[LaunchConfiguration('config'),
                                         {'use_sim_time': LaunchConfiguration('use_sim_time'),
                                          'static_map.enabled': ParameterValue(LaunchConfiguration('static_map'), value_type=bool),
                                          'point_filter_num': ParameterValue(LaunchConfiguration('point_filter_num'), value_type=int),
                                          'mapping.level_world_to_gravity': ParameterValue(LaunchConfiguration('level_world_to_gravity'), value_type=bool),
                                          'preprocess.lidar_type': ParameterValue(PythonExpression([
                                              "1 if '", EnvironmentVariable('G1_SENSOR_BACKEND', default_value='dds'),
                                              "' == 'livox' else 5"]), value_type=int)}]),
        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', os.path.join(share, 'rviz_cfg', 'mid360_mapping.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
