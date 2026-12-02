"""One RViz for point-cloud localization and voxel-map navigation."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,ExecuteProcess,GroupAction,IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.conditions import LaunchConfigurationNotEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression


def generate_launch_description():
    nav=get_package_share_directory('g1_nav3d')
    loc=get_package_share_directory('fast_lio_localization')
    fastlio=get_package_share_directory('fast_lio')
    nav_params=os.path.join(get_package_share_directory('g1_nav'),'config','nav2.yaml')
    vgl='/usr/NX/scripts/vgl/vglrun'
    gpu_prefix=f'{vgl} -d egl -c proxy' \
        if os.environ.get('DISPLAY','').startswith(':100') and os.access(vgl,os.X_OK) else ''
    args=[
        DeclareLaunchArgument('map',default_value=os.path.expanduser('~/nav_ws/maps/scans_static_terrain3d.yaml')),
        DeclareLaunchArgument('pcd',default_value=os.path.expanduser('~/nav_ws/src/FAST_LIO/PCD/scans_static.pcd')),
        DeclareLaunchArgument('config_file',default_value=os.path.join(nav,'config','nav3d_g1.yaml')),
        DeclareLaunchArgument('g1_nav_params',default_value=nav_params),
        DeclareLaunchArgument('localization_config',default_value=os.path.join(loc,'config','localization.yaml')),
        DeclareLaunchArgument('fastlio_config',default_value=os.path.join(fastlio,'config','mid360.yaml')),
        DeclareLaunchArgument('bridge_config',default_value=os.path.join(
            get_package_share_directory('g1_velocity_bridge'),'config','bridge.yaml')),
        DeclareLaunchArgument('start_localization',default_value='true'),
        DeclareLaunchArgument('start_lidar_bridge',default_value='false'),
        DeclareLaunchArgument('network_interface',default_value='eth0'),
        DeclareLaunchArgument('start_velocity_bridge',default_value='true'),
        DeclareLaunchArgument('dry_run',default_value='false'),
        DeclareLaunchArgument('tour_backend',default_value='legacy',choices=['legacy','duplex']),
        DeclareLaunchArgument('auto_enable_motion',default_value=PythonExpression([
            "'false' if '", LaunchConfiguration('tour_backend'), "' == 'duplex' else 'true'"])),
        DeclareLaunchArgument('prepare_walkrun_on_enable',default_value='false'),
        DeclareLaunchArgument('yaw_sign',default_value=os.environ.get('G1_YAW_SIGN','1.0')),
        DeclareLaunchArgument('rviz',default_value='true'),
        DeclareLaunchArgument('waypoint_panel',default_value=LaunchConfiguration('rviz')),
        DeclareLaunchArgument('mission_file',default_value=os.path.expanduser('~/nav_ws/missions/waypoints.yaml')),
        DeclareLaunchArgument('rviz_prefix',default_value=gpu_prefix),
        DeclareLaunchArgument('cmd_vel_topic',default_value='/cmd_vel_preview'),
        DeclareLaunchArgument('dynamic_obstacles',default_value='true'),
        DeclareLaunchArgument('audio_enabled',default_value='true'),
        DeclareLaunchArgument('camera_cloud_topic',default_value=''),
        DeclareLaunchArgument('camera_cloud_file',default_value=''),
        DeclareLaunchArgument('bag_directory',default_value=''),
        DeclareLaunchArgument('display_voxel_size',default_value='0.2'),
        DeclareLaunchArgument('display_style',default_value='squares'),
        DeclareLaunchArgument('use_sim_time',default_value='false'),
    ]
    return LaunchDescription(args+[
        ExecuteProcess(cmd=['ros2','bag','record','-o',LaunchConfiguration('bag_directory'),
            '/tf','/tf_static','/rosout','/nav/odom','/nav/healthy','/nav/bridge_status',
            '/nav/cmd_vel_raw','/nav/cmd_vel_smoothed',LaunchConfiguration('cmd_vel_topic'),
            '/nav/hardware_cmd_vel','/nav3d/depth_obstacles','/nav3d/controller_status',
            '/nav3d/mission_status','/nav3d/waypoint_state','/nav3d/plan','/nav3d/goal',
            '/nav3d/goal_reached','/nav3d/replan_request','/localization/status','/localization'],
            condition=LaunchConfigurationNotEquals('bag_directory',''),
            output='screen'),
        GroupAction([IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('g1_velocity_bridge'),'launch','bridge.launch.py')),
            condition=IfCondition(LaunchConfiguration('start_velocity_bridge')),
            launch_arguments={'dry_run':LaunchConfiguration('dry_run'),
                'config_file':LaunchConfiguration('bridge_config'),
                'auto_enable_motion':LaunchConfiguration('auto_enable_motion'),
                'yaw_sign':LaunchConfiguration('yaw_sign'),
                'prepare_walkrun_on_enable':LaunchConfiguration('prepare_walkrun_on_enable'),
                'input_topic':LaunchConfiguration('cmd_vel_topic')}.items())]),
        # The two existing launches both declare `map` and `rviz`. Scope each
        # include so the PCD path and rviz=false never overwrite navigation args.
        GroupAction([IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(loc,'launch','localization_mid360.launch.py')),
            condition=IfCondition(LaunchConfiguration('start_localization')),
            launch_arguments={'map':LaunchConfiguration('pcd'),'rviz':'false',
                'config':LaunchConfiguration('localization_config'),
                'fastlio_config':LaunchConfiguration('fastlio_config'),
                'start_lidar_bridge':LaunchConfiguration('start_lidar_bridge'),
                'network_interface':LaunchConfiguration('network_interface'),
                'use_sim_time':LaunchConfiguration('use_sim_time')}.items())]),
        GroupAction([IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(nav,'launch','nav3d.launch.py')),
            launch_arguments={'map':LaunchConfiguration('map'),'rviz':LaunchConfiguration('rviz'),
                'config_file':LaunchConfiguration('config_file'),
                'g1_nav_params':LaunchConfiguration('g1_nav_params'),
                'mission_file':LaunchConfiguration('mission_file'),
                'waypoint_panel':LaunchConfiguration('waypoint_panel'),
                'tour_backend':LaunchConfiguration('tour_backend'),
                'audio_dry_run':LaunchConfiguration('dry_run'),
                'audio_enabled':LaunchConfiguration('audio_enabled'),
                'camera_cloud_topic':LaunchConfiguration('camera_cloud_topic'),
                'camera_cloud_file':LaunchConfiguration('camera_cloud_file'),
                'network_interface':LaunchConfiguration('network_interface'),
                'surface_mesh':'false','cmd_vel_topic':LaunchConfiguration('cmd_vel_topic'),
                'display_voxel_size':LaunchConfiguration('display_voxel_size'),
                'display_style':LaunchConfiguration('display_style'),
                'rviz_prefix':LaunchConfiguration('rviz_prefix'),
                'dynamic_obstacles':LaunchConfiguration('dynamic_obstacles'),
                'use_sim_time':LaunchConfiguration('use_sim_time')}.items())]),
    ])
