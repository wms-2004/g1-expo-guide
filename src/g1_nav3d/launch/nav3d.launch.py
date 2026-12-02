"""g1_nav3d 启动: 3D 规划 + 跟踪, 复用 g1_nav 的定位接口与速度安全链。

替换掉原 navigation.launch.py 里的 map_server / planner_server / controller_server / BT,
保留 nav_adapter(定位接口, 不改) 和 velocity_gate / velocity_smoother(安全链, 不改)。

    ros2 launch g1_nav3d nav3d.launch.py map:=~/maps/xxx.yaml rviz:=true
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, LaunchConfigurationNotEquals
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('g1_nav3d')
    g1 = get_package_share_directory('g1_nav')
    cfg = os.path.join(share, 'config', 'nav3d_g1.yaml')
    g1_params = os.path.join(g1, 'config', 'nav2.yaml')
    vgl = '/usr/NX/scripts/vgl/vglrun'
    gpu_prefix = f'{vgl} -d egl -c proxy' \
        if os.environ.get('DISPLAY','').startswith(':100') and os.access(vgl,os.X_OK) else ''
    duplex = PythonExpression(["'", LaunchConfiguration('tour_backend'), "' == 'duplex'"])
    legacy_audio = PythonExpression(["'", LaunchConfiguration('audio_enabled'),
                                     "'.lower() in ('true', '1') and '",
                                     LaunchConfiguration('tour_backend'), "' == 'legacy'"])
    return LaunchDescription([
        DeclareLaunchArgument('map', description='3D 体素图 .yaml(由 tools/build_map.py 生成)'),
        DeclareLaunchArgument('config_file', default_value=cfg),
        DeclareLaunchArgument('g1_nav_params', default_value=g1_params,
                              description='沿用 g1_nav 的 nav_adapter / velocity_gate / velocity_smoother 参数'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('surface_mesh', default_value='false'),
        DeclareLaunchArgument('display_voxel_size', default_value='0.2'),
        DeclareLaunchArgument('display_style', default_value='squares'),
        DeclareLaunchArgument('rviz_config', default_value=os.path.join(share,'rviz','nav3d.rviz')),
        DeclareLaunchArgument('rviz_prefix',default_value=gpu_prefix,
                              description='PC2 NoMachine 使用现有 VirtualGL/EGL GPU 渲染'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('cmd_vel_topic', default_value='/cmd_vel'),
        DeclareLaunchArgument('dynamic_obstacles', default_value='true'),
        DeclareLaunchArgument('edit', default_value='false',
                              description='起 RViz 地图编辑节点(Publish Point 划禁行/挖空)'),
        DeclareLaunchArgument('waypoint_panel', default_value=LaunchConfiguration('rviz')),
        DeclareLaunchArgument('audio_dry_run', default_value='true'),
        DeclareLaunchArgument('tour_backend', default_value='legacy', choices=['legacy', 'duplex']),
        DeclareLaunchArgument('audio_enabled', default_value='true'),
        DeclareLaunchArgument('camera_cloud_topic', default_value=''),
        DeclareLaunchArgument('camera_cloud_file', default_value=''),
        DeclareLaunchArgument('network_interface', default_value='eth0'),
        DeclareLaunchArgument('mission_file', default_value=os.path.expanduser('~/nav_ws/missions/waypoints.yaml'),
                              description='任务约束 YAML(必经点 waypoints + 禁行区 blocked_zones)'),

        Node(package='g1_nav3d', executable='nav3d_planner', name='nav3d_planner',
             parameters=[{'config_file': LaunchConfiguration('config_file'),
                          'map_file': LaunchConfiguration('map'),
                          'dynamic_obstacles': LaunchConfiguration('dynamic_obstacles'),
                          'mission_file': LaunchConfiguration('mission_file'),
                          'surface_mesh': LaunchConfiguration('surface_mesh'),
                          'display_voxel_size': LaunchConfiguration('display_voxel_size'),
                          'display_style': LaunchConfiguration('display_style'),
                          'use_sim_time': LaunchConfiguration('use_sim_time')}],
             output='screen'),
        Node(package='g1_nav3d', executable='nav3d_waypoints', name='nav3d_waypoints',
             parameters=[{'accept_clicks': ParameterValue(PythonExpression(["'", LaunchConfiguration('edit'), "' != 'true'"]), value_type=bool),
                          'duplex_control': ParameterValue(duplex, value_type=bool),
                          'config_file': LaunchConfiguration('config_file'),
                          'map_file': LaunchConfiguration('map'),
                          'mission_file': LaunchConfiguration('mission_file'),
                          'use_sim_time': LaunchConfiguration('use_sim_time')}], output='screen'),
        Node(package='g1_nav3d', executable='nav3d_waypoint_panel', name='nav3d_waypoint_panel',
             parameters=[{'config_file': LaunchConfiguration('config_file'),
                          'use_sim_time': LaunchConfiguration('use_sim_time')}],
             condition=IfCondition(LaunchConfiguration('waypoint_panel')), output='screen'),
        Node(package='g1_velocity_bridge', executable='nav_waypoint_audio', name='nav_waypoint_audio',
             parameters=[{'dry_run': ParameterValue(LaunchConfiguration('audio_dry_run'), value_type=bool),
                          'network_interface': LaunchConfiguration('network_interface')}],
             condition=IfCondition(legacy_audio), output='screen'),
        Node(package='g1_nav3d', executable='nav3d_asr', name='nav3d_asr',
             parameters=[{'config_file': LaunchConfiguration('config_file'),
                          'capture_enabled': ParameterValue(PythonExpression(["'", LaunchConfiguration('audio_dry_run'), "' != 'true'"]), value_type=bool)}],
             condition=IfCondition(legacy_audio), output='screen'),
        Node(package='g1_nav3d', executable='nav3d_tour', name='nav3d_tour',
             parameters=[{'config_file': LaunchConfiguration('config_file'),
                          'use_sim_time': LaunchConfiguration('use_sim_time')}],
             condition=IfCondition(legacy_audio), output='screen'),
        Node(package='g1_nav3d', executable='nav3d_duplex_bridge', name='nav3d_duplex_bridge',
             condition=IfCondition(duplex), output='screen'),
        Node(package='g1_nav3d', executable='nav3d_depth_obstacles', name='nav3d_depth_obstacles',
             parameters=[{'map_file': LaunchConfiguration('map'),
                          'camera_cloud_topic': LaunchConfiguration('camera_cloud_topic'),
                          'camera_cloud_file': ParameterValue(LaunchConfiguration('camera_cloud_file'), value_type=str),
                          'use_sim_time': LaunchConfiguration('use_sim_time')}],
             condition=LaunchConfigurationNotEquals('camera_cloud_topic', ''),
             output='screen'),
        Node(package='g1_nav3d', executable='nav3d_controller', name='nav3d_controller',
             parameters=[{'config_file': LaunchConfiguration('config_file'),
                          'map_file': LaunchConfiguration('map'),
                          'use_sim_time': LaunchConfiguration('use_sim_time')}],
             output='screen'),
        Node(package='g1_nav3d', executable='nav3d_map_edit', name='nav3d_map_edit',
             parameters=[{'click_topic': '/nav3d/waypoint_click',
                          'map_file': LaunchConfiguration('map'),
                          'use_sim_time': LaunchConfiguration('use_sim_time')}],
             condition=IfCondition(LaunchConfiguration('edit')), output='screen'),

        # --- 以下三个是原有链路, 参数原样复用, 不改 ---
        Node(package='g1_nav', executable='nav_adapter', name='nav_adapter',
             parameters=[LaunchConfiguration('g1_nav_params')], output='screen'),
        Node(package='nav2_velocity_smoother', executable='velocity_smoother', name='velocity_smoother',
             parameters=[LaunchConfiguration('g1_nav_params')],
             remappings=[('cmd_vel', '/nav/cmd_vel_raw'), ('cmd_vel_smoothed', '/nav/cmd_vel_smoothed')],
             output='screen'),
        # nav2 的 velocity_smoother 是 lifecycle 节点: 不 configure/activate 它就不发速度 ——
        # 原来漏了这一步, 会导致"规划出路径但机器人不动"。
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_nav3d',
             parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time'), 'autostart': True,
                          'node_names': ['velocity_smoother']}],
             output='screen'),
        Node(package='g1_nav', executable='velocity_gate', name='velocity_gate',
             parameters=[LaunchConfiguration('g1_nav_params')],
             remappings=[('/cmd_vel', LaunchConfiguration('cmd_vel_topic'))], output='screen'),

        Node(package='rviz2', executable='rviz2', name='rviz2',
             prefix=LaunchConfiguration('rviz_prefix'),
             arguments=['-d', LaunchConfiguration('rviz_config')],
             condition=IfCondition(LaunchConfiguration('rviz')), output='screen'),
    ])
