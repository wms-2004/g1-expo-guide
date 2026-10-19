"""MID360 + static FAST-LIO map + GPU RViz, one terminal."""
import os
from datetime import datetime
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,GroupAction,IncludeLaunchDescription,ExecuteProcess,LogInfo,TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration,PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    fast=get_package_share_directory('fast_lio')
    nav=get_package_share_directory('g1_nav3d')
    vgl='/usr/NX/scripts/vgl/vglrun'
    gpu=f'{vgl} -d egl -c proxy' if os.environ.get('DISPLAY','').startswith(':100') and os.access(vgl,os.X_OK) else ''
    return LaunchDescription([
        DeclareLaunchArgument('rviz',default_value='true'),
        DeclareLaunchArgument('record_raw',default_value='false'),
        DeclareLaunchArgument('record_dir',default_value=os.path.expanduser(
            '~/nav_ws/diagnostics/mapping_'+datetime.now().strftime('%Y%m%d_%H%M%S')+'/raw')),
        LogInfo(msg=['Raw mapping data: ',LaunchConfiguration('record_dir')],
                condition=IfCondition(LaunchConfiguration('record_raw'))),
        ExecuteProcess(cmd=['ros2','bag','record','--output',LaunchConfiguration('record_dir'),
            '--max-bag-size','268435456','--max-cache-size','67108864',
            '--qos-profile-overrides-path',os.path.join(nav,'config','mapping_record_qos.yaml'),
            '/cloud','/imu','/Odometry','/tf','/static_map/status','/rosout'],
            condition=IfCondition(LaunchConfiguration('record_raw')),output='log'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('lidar_pkg'),'launch','sensors.launch.py'))),
        # Let the recorder subscribe before FAST-LIO collects initialization IMU.
        TimerAction(period=PythonExpression(["2.0 if '",LaunchConfiguration('record_raw'),
                    "'.lower() in ('true','1') else 0.0"]),actions=[GroupAction([IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(fast,'launch','mapping_mid360.launch.py')),
            launch_arguments={'rviz':'false','static_map':'true',
                              'level_world_to_gravity':'true'}.items())])]),
        Node(package='rviz2',executable='rviz2',name='rviz2',prefix=gpu,
             arguments=['-d',os.path.join(fast,'rviz_cfg','mid360_mapping.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz')),output='screen'),
    ])
