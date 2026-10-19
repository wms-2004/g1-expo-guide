"""在线链路自检(上机前跑一次): 起 TF + nav3d_planner, 发一个目标, 看 /nav3d/plan 有没有路径。

前提: 已经 `source /opt/ros/humble/setup.bash && source ~/g1_nav_ws/install/setup.bash`,
地图可以用 export G1_NAV3D_TEST_MAP=~/maps/xxx.yaml 指定, 不给的话自动用合成平地走廊。

    cd ~/g1_nav_ws/src/g1_nav3d && ROS_DOMAIN_ID=187 ROS_LOCALHOST_ONLY=1 PYTHONNOUSERSITE=1 /usr/bin/python3 -m pytest test/test_ros_pipeline.py -s
"""
import os
import signal
import subprocess
import sys
import time
import pytest

pytestmark=pytest.mark.skipif(not (os.environ.get('ROS_DOMAIN_ID','0').isdigit()
    and 1<=int(os.environ.get('ROS_DOMAIN_ID','0'))<=232
    and os.environ.get('ROS_LOCALHOST_ONLY')=='1'),
    reason='Synthetic ROS test requires nonzero ROS_DOMAIN_ID and ROS_LOCALHOST_ONLY=1')

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

MAP = os.path.expanduser(os.environ.get('G1_NAV3D_TEST_MAP', ''))
START = tuple(float(v) for v in os.environ.get('G1_NAV3D_TEST_START', '-3.95 -1.05 -0.65').split())
GOAL = tuple(float(v) for v in os.environ.get('G1_NAV3D_TEST_GOAL', '4.85 1.95 -0.65').split())
FLAT = '/tmp/g1_nav3d_test_flat'


def _map_path():
    """测试用地图: 环境变量优先, 否则现造一张 20x3 m 的平地走廊。"""
    if MAP and os.path.isfile(MAP):
        return MAP
    if not os.path.isfile(FLAT + '.yaml'):
        from g1_nav3d.scenes import Scene
        s = Scene((20.0, 3.0))
        s.corridor(-0.1, 3.1)
        s.voxelmap().save(FLAT)
    return FLAT + '.yaml'


def _spawn(map_file, extra=()):
    return subprocess.Popen(
        ['ros2', 'run', 'g1_nav3d', 'nav3d_planner', '--ros-args', '-p',
         f'map_file:={map_file}', *extra],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)


def _kill(procs):
    """连"ros2 run"包出来的子进程一起杀 —— 只 terminate 包装进程会留下真正的节点,
    上一次测试的节点还活着的话, 它锁存的 /nav3d/goal 会污染这一次(踩过这个坑)。"""
    me = os.getpgid(0)
    for p in procs:
        try:
            pgid = os.getpgid(p.pid)
            # 子进程没单独开进程组时, getpgid 会返回我们自己的组 —— killpg 会把测试自己杀掉
            os.killpg(pgid, signal.SIGTERM) if pgid != me else p.terminate()
        except Exception:
            p.terminate()
    time.sleep(2)
    for p in procs:
        if p.poll() is None:
            try:
                pgid = os.getpgid(p.pid)
                os.killpg(pgid, signal.SIGKILL) if pgid != me else p.kill()
            except Exception:
                p.kill()


def test_plan_reaches_topic():
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Path
    from rclpy.node import Node

    map_file = _map_path()
    env_start = os.environ.get('G1_NAV3D_TEST_START')
    start, goal = (START, GOAL) if env_start else ((1.0, 1.5, 0.05), (18.0, 1.5, 0.05))
    procs = [
        subprocess.Popen(['ros2', 'run', 'tf2_ros', 'static_transform_publisher',
                          '--x', str(start[0]), '--y', str(start[1]), '--z', str(start[2]),
                          '--frame-id', 'map', '--child-frame-id', 'nav_base'],
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                         start_new_session=True),
        subprocess.Popen(['ros2', 'run', 'g1_nav3d', 'nav3d_planner',
                          '--ros-args', '-p', f'map_file:={map_file}'],
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                         start_new_session=True),
    ]
    rclpy.init()
    node = Node('nav3d_pipeline_test')
    got = []
    node.create_subscription(Path, '/nav3d/plan', lambda m: got.append(m), 1)
    pub = node.create_publisher(PoseStamped, '/goal_pose', 1)
    try:
        end = time.time() + 40
        sent = False
        while time.time() < end and not got:
            if not sent and time.time() > end - 35:            # 给节点 5 秒起图
                msg = PoseStamped()
                msg.header.frame_id = 'map'
                msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = goal
                msg.pose.orientation.w = 1.0
                pub.publish(msg)
                sent = True
            rclpy.spin_once(node, timeout_sec=0.2)
        assert got, '40 秒内没收到 /nav3d/plan, 检查 planner 日志与 TF map->nav_base'
        n = len(got[-1].poses)
        assert n >= 2, f'路径只有 {n} 个点'
        length = sum(((got[-1].poses[i + 1].pose.position.x - got[-1].poses[i].pose.position.x) ** 2 +
                      (got[-1].poses[i + 1].pose.position.y - got[-1].poses[i].pose.position.y) ** 2 +
                      (got[-1].poses[i + 1].pose.position.z - got[-1].poses[i].pose.position.z) ** 2) ** 0.5
                     for i in range(n - 1))
        print(f'\n收到 3D 路径: {n} 点, {length:.2f} m')
        assert length > 0.5
    finally:
        node.destroy_node()
        rclpy.shutdown()
        _kill(procs)


def test_mission_chain_and_zone_editing():
    """任务链(必经点) + RViz 划的禁行区: 起一个假机器人, 直接发 TF, 看规划节点行为。"""
    import rclpy
    import yaml
    from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
    from nav_msgs.msg import Path, Odometry
    from rclpy.node import Node
    from std_msgs.msg import ColorRGBA
    from std_srvs.srv import Trigger
    from tf2_ros import TransformBroadcaster
    from visualization_msgs.msg import Marker, MarkerArray

    map_file = _map_path()
    subprocess.run(['pkill', '-f', 'map_file:=/tmp/g1_nav3d_test_flat.yaml'], check=False)
    subprocess.run(['pkill', '-f', 'map_file:=/tmp/g1_nav3d_test'], check=False)
    time.sleep(1)
    # The old corridor fixture predates identified ground; this mission verifies
    # a measured flat support surface, not implicit support from voxel occupancy.
    import numpy as np
    from g1_nav3d.voxelmap import VoxelMap
    vmap=VoxelMap.load(map_file)
    if vmap.ground_height is None:
        vmap.ground_height=np.zeros(vmap.shape[:2],dtype=np.float32)
        vmap.save(FLAT)
    mission = '/tmp/g1_nav3d_test_mission.yaml'
    yaml.safe_dump(dict(waypoints=[[2.0, 1.5, 0.05], [16.0, 1.5, 0.05]]),
                   open(mission, 'w'))
    # Keep the original stop/audio transaction as explicit legacy coverage.
    # The default continuous transaction is covered by test_continuous_route_ros.
    from g1_nav3d.params import DEFAULT
    legacy_config = '/tmp/g1_nav3d_test_legacy_config.yaml'
    config = yaml.safe_load(open(DEFAULT)); config['mission'] = {'continuous': False}
    yaml.safe_dump(config, open(legacy_config, 'w'))
    procs = [_spawn(map_file, ('-p', f'mission_file:={mission}',
                               '-p', 'replan_period:=0.5', '-p', f'config_file:={legacy_config}'))]
    procs.append(subprocess.Popen(['ros2','run','g1_nav3d','nav3d_waypoints','--ros-args',
        '-p',f'map_file:={map_file}','-p',f'mission_file:={mission}',
        '-p',f'config_file:={legacy_config}'],
        stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,start_new_session=True))
    rclpy.init()
    node = Node('nav3d_mission_test')
    bc = TransformBroadcaster(node)
    pose = [1.0, 1.5, 0.05]
    goals, plans, requests = [], [], []
    node.create_subscription(PoseStamped,'/goal_pose',requests.append,10)
    reached_pub = node.create_publisher(PoseStamped,'/nav3d/goal_reached',10)
    velocity_pub = node.create_publisher(Odometry,'/nav/odom',10)
    hardware_pub = node.create_publisher(Twist,'/nav/hardware_cmd_vel',10)
    start_client = node.create_client(Trigger,'/nav3d/waypoints/start')
    t_start = node.get_clock().now().nanoseconds * 1e-9
    # 只收本次测试开始之后发的目标: 别的节点(比如操作员 RViz 那套)锁存的旧目标会先到,
    # 那是环境问题不是本包问题, 不该让它决定断言结果
    node.create_subscription(PoseStamped, '/nav3d/goal',
                             lambda m: goals.append(m) if m.header.stamp.sec >= t_start - 1 else None, 10)
    node.create_subscription(Path, '/nav3d/plan', lambda m: plans.append(m), 10)
    pub_zones = node.create_publisher(MarkerArray, '/nav3d/blocked_zones', 1)

    def spin_for(sec, x=None):
        end = time.time() + sec
        while time.time() < end and rclpy.ok():
            if x is not None:
                pose[0] = x
            t = TransformStamped()
            t.header.stamp = node.get_clock().now().to_msg()
            t.header.frame_id = 'map'
            t.child_frame_id = 'nav_base'
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = pose
            t.transform.rotation.w = 1.0
            bc.sendTransform(t)
            stopped = Odometry(); stopped.header.stamp = t.header.stamp
            velocity_pub.publish(stopped); hardware_pub.publish(Twist())
            rclpy.spin_once(node, timeout_sec=0.05)

    try:
        spin_for(6)
        assert not requests and not goals, '载入草稿不能自动执行'
        assert start_client.wait_for_service(timeout_sec=3)
        future = start_client.call_async(Trigger.Request())
        spin_for(4)
        assert future.done() and future.result().success
        assert goals, '没收到 /nav3d/goal'
        assert abs(goals[-1].pose.position.x - 2.0) < 0.3, \
            f'第一个必经点应是 x≈2.0, 实际 {goals[-1].pose.position.x:.2f}'
        n_goal_1 = len(goals)
        spin_for(2, x=2.0)
        assert len(requests)==1, '仅 XY 到点不应越过控制器完成反馈'
        reached_pub.publish(requests[-1])
        spin_for(6)
        assert len(goals) > n_goal_1, '到达第一个必经点后没有切换下一个'
        assert abs(goals[-1].pose.position.x - 16.0) < 0.3, \
            f'应该切到第二个必经点 x≈16.0, 实际 {goals[-1].pose.position.x:.2f}'
        print(f'\n任务链: 必经点 1(x=2.0) -> 必经点 2(x=16.0) 切换正常, 共 {len(goals)} 次目标更新')

        arr = MarkerArray()
        m = Marker()
        m.header.frame_id = 'map'
        m.ns, m.id, m.type, m.action = 'test_block', 0, Marker.CUBE, Marker.ADD
        m.pose.position.x = 9.0
        m.pose.position.y = 1.5
        m.pose.position.z = 0.8
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = 0.4, 4.0, 1.6     # 横跨整条走廊
        m.color = ColorRGBA(r=1.0, a=1.0)
        arr.markers.append(m)
        pub_zones.publish(arr)
        plans.clear()
        spin_for(6)
        assert plans, '划了禁行区之后规划节点没有回应'
        assert len(plans[-1].poses) == 0, \
            f'走廊被整条划禁行, 应该发空路径, 实际 {len(plans[-1].poses)} 个点'
        print('禁行区: 整条走廊被划禁行后, /nav3d/plan 正确清空(不再显示旧路径)')
    finally:
        node.destroy_node()
        rclpy.shutdown()
        _kill(procs)
