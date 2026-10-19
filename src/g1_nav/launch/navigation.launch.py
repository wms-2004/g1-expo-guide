"""导航入口(3D 版) —— 对着已有的 FAST-LIO 定位进程启动导航。

★★ 这个文件**替换了原来的 2D 导航**:

    原来(2D):  nav2_map_server(2D 栅格) + planner_server(NavFn/A*) + smoother_server
               + controller_server(MPPI) + behavior_server + bt_navigator
    现在(3D):  nav3d_planner(3D 体素/OctoMap 上的 26 邻域搜索)
               + nav3d_controller(纯跟踪 + 台阶减速 + 局部安全层)

**没有动的东西**(定位/建图/匹配/安全链, 逐字节保持原样):
    nav_adapter(定位接口) / velocity_gate(失效停车闸门) / velocity_smoother(nav2, 原参数)
    + 全部参数文件 config/nav2.yaml

原来的 2D 版本备份在同目录: navigation_2d.launch.py.bak(想回退直接跑它)。

用法(和原来一样, 只有 map 的含义变了 —— 现在给 3D 格栅图):
    ros2 launch g1_nav navigation.launch.py map:=$HOME/maps/map1_nav.yaml rviz:=true
    # map 支持: 3D 体素图 .yaml/.npz, 或 OctoMap .bt
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def setup(context):
    share = get_package_share_directory('g1_nav')
    nav3d_share = get_package_share_directory('g1_nav3d')
    map_path = os.path.expanduser(LaunchConfiguration('map').perform(context))
    ok = any(map_path.endswith(ext) and os.path.isfile(map_path)
             for ext in ('.yaml', '.yml', '.npz', '.bt'))
    if not ok:
        raise RuntimeError(
            'map 要给 3D 格栅图(.yaml/.npz)或 OctoMap(.bt); 现在收到: ' + map_path +
            '\n  原来的 2D 栅格图请用 navigation_2d.launch.py.bak 那套')
    sim = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    params = RewrittenYaml(source_file=LaunchConfiguration('params_file'), root_key='',
                          param_rewrites={'use_sim_time': str(sim).lower()},
                          convert_types=True)
    nav3d_cfg = LaunchConfiguration('config_file').perform(context)
    nodes = [
        # ---- 新导航: 3D 规划 + 跟踪 ----
        Node(package='g1_nav3d', executable='nav3d_planner', name='nav3d_planner',
             parameters=[{'config_file': nav3d_cfg, 'map_file': map_path,
                          'dynamic_obstacles': LaunchConfiguration('dynamic_obstacles'),
                          'mission_file': LaunchConfiguration('mission_file'),
                          'use_sim_time': sim}], output='screen'),
        Node(package='g1_nav3d', executable='nav3d_controller', name='nav3d_controller',
             parameters=[{'config_file': nav3d_cfg, 'use_sim_time': sim}], output='screen'),
        # ---- 以下都是原包/原有链路, 参数原样复用, 不改 ----
        Node(package='g1_nav', executable='nav_adapter', name='nav_adapter',
             parameters=[params, {'use_sim_time': sim}], output='screen'),
        Node(package='nav2_velocity_smoother', executable='velocity_smoother', name='velocity_smoother',
             parameters=[params, {'use_sim_time': sim}],
             remappings=[('cmd_vel', '/nav/cmd_vel_raw'), ('cmd_vel_smoothed', '/nav/cmd_vel_smoothed')],
             output='screen'),
        # nav2 的 smoother 是 lifecycle 节点, 不 configure/activate 它就不发速度
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation',
             parameters=[{'use_sim_time': sim, 'autostart': True,
                          'node_names': ['velocity_smoother']}], output='screen'),
        Node(package='g1_nav', executable='velocity_gate', name='velocity_gate',
             parameters=[params, {'use_sim_time': sim}],
             remappings=[('/cmd_vel', LaunchConfiguration('cmd_vel_topic'))], output='screen'),
    ]
    nodes.append(Node(package='rviz2', executable='rviz2', name='rviz2',
                      arguments=['-d', os.path.join(nav3d_share, 'rviz', 'nav3d.rviz')],
                      parameters=[{'use_sim_time': sim}],
                      condition=IfCondition(LaunchConfiguration('rviz')), output='screen'))
    return nodes


def generate_launch_description():
    share = get_package_share_directory('g1_nav')
    nav3d_share = get_package_share_directory('g1_nav3d')
    return LaunchDescription([
        DeclareLaunchArgument('map', description='3D 格栅图(.yaml/.npz)或 OctoMap(.bt) 的绝对路径'),
        DeclareLaunchArgument('params_file', default_value=os.path.join(share, 'config', 'nav2.yaml'),
                              description='沿用原包参数(定位接口/速度闸门/平滑器)'),
        DeclareLaunchArgument('config_file',
                              default_value=os.path.join(nav3d_share, 'config', 'nav3d_g1.yaml'),
                              description='3D 导航参数(机器人尺寸/步高/代价/话题)'),
        DeclareLaunchArgument('mission_file', default_value='',
                              description='可选: 任务约束 YAML(必经点 + 禁行区)'),
        DeclareLaunchArgument('dynamic_obstacles', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('cmd_vel_topic', default_value='/cmd_vel'),
        OpaqueFunction(function=setup),
    ])
