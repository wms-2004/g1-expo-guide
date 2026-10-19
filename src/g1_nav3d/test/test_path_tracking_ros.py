"""Isolated ROS integration, with synthetic TF/sensors and NO SDK bridge."""
import os
from pathlib import Path as FilePath
import sys
import time

import numpy as np
import pytest
import yaml

sys.path.insert(0, str(FilePath(__file__).resolve().parents[1]))
pytestmark = pytest.mark.skipif(not (
    os.environ.get('ROS_DOMAIN_ID', '0').isdigit()
    and 1 <= int(os.environ.get('ROS_DOMAIN_ID', '0')) <= 232
    and os.environ.get('ROS_LOCALHOST_ONLY') == '1'),
    reason='Synthetic ROS test requires an isolated localhost domain')


def test_complete_route_heartbeat_local_repair_and_arrival(tmp_path, monkeypatch):
    import rclpy
    from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
    from nav_msgs.msg import Odometry, Path
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
    from std_msgs.msg import Header, String
    from tf2_ros import TransformBroadcaster

    import g1_nav3d.planner_node as planning
    from g1_nav3d.controller_node import Controller3D
    from g1_nav3d.params import DEFAULT
    from g1_nav3d.scenes import Scene

    vm = Scene((14., 6.)).voxelmap()
    vm.ground_height = np.zeros(vm.shape[:2], dtype=np.float32)
    vm.save(str(tmp_path/'map'))
    cfg = yaml.safe_load(FilePath(DEFAULT).read_text())
    cfg['planner']['replan_period'] = .15
    cfg_file = tmp_path/'config.yaml'
    cfg_file.write_text(yaml.safe_dump(cfg))
    full_plans = []
    original = planning.plan_path

    def count(*args, **kwargs):
        full_plans.append(args[2].copy())
        return original(*args, **kwargs)

    monkeypatch.setattr(planning, 'plan_path', count)
    rclpy.init(args=['--ros-args', '-p', f'map_file:={tmp_path}/map.yaml',
                    '-p', f'config_file:={cfg_file}'])
    planner, controller, io = planning.Planner3D(), Controller3D(), Node('synthetic_path_io')
    executor = SingleThreadedExecutor()
    for node in (planner, controller, io):
        executor.add_node(node)
    bc = TransformBroadcaster(io)
    goal_pub = io.create_publisher(PoseStamped, '/goal_pose', 10)
    odom_pub = io.create_publisher(Odometry, '/nav/odom', qos_profile_sensor_data)
    obstacles_pub = io.create_publisher(PointCloud2, '/nav/obstacles', qos_profile_sensor_data)
    cloud_pub = io.create_publisher(PointCloud2, '/cloud_registered', qos_profile_sensor_data)
    plans, commands, reached, states = [], [], [], []
    io.create_subscription(Path, '/nav3d/plan', plans.append, 10)
    io.create_subscription(Twist, '/nav/cmd_vel_raw', commands.append, 10)
    io.create_subscription(PoseStamped, '/nav3d/goal_reached', reached.append, 10)
    io.create_subscription(String, '/nav3d/controller_status', lambda m: states.append(m.data), 10)
    pose = [1.05, 3.05, 1.3]
    dynamic = []

    def spin(seconds, velocity=True):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            stamp = io.get_clock().now().to_msg()
            transform = TransformStamped()
            transform.header.frame_id, transform.child_frame_id = 'map', 'nav_base'
            transform.header.stamp = stamp
            transform.transform.translation.x, transform.transform.translation.y, transform.transform.translation.z = pose
            transform.transform.rotation.w = 1.
            bc.sendTransform(transform)
            if velocity:
                odom_pub.publish(Odometry())
            obstacles_pub.publish(create_cloud_xyz32(Header(frame_id='nav_base', stamp=stamp), []))
            cloud_pub.publish(create_cloud_xyz32(Header(frame_id='map', stamp=stamp), dynamic))
            for _ in range(5):
                executor.spin_once(timeout_sec=.005)

    try:
        spin(.4)
        goal = PoseStamped()
        goal.header.frame_id, goal.header.stamp = 'map', io.get_clock().now().to_msg()
        goal.pose.position.x, goal.pose.position.y = 12.05, 3.05
        goal.pose.orientation.w = 1.
        goal_pub.publish(goal)
        spin(1.)
        assert plans and len(plans[-1].poses) > 50
        assert len(full_plans) == 1, 'Heartbeat must not recalculate the global route'
        assert plans[-1].header.stamp == goal.header.stamp
        assert any(m.linear.x > .9 for m in commands)
        for x in np.arange(1.55, 4.1, .5):
            pose[0] = float(x)
            spin(.12)
        progress = controller.follower.route.progress
        spin(.4)
        assert controller.follower.route.progress >= progress > 2.5
        assert len(full_plans) == 1
        spin(.8, velocity=False)
        assert states[-1] == 'waiting_odometry' and commands[-1].linear.x == commands[-1].angular.z == 0
        spin(.2)
        dynamic[:] = [[6.05, 3.05, .85]]
        spin(.8)
        path = np.array([[p.pose.position.x, p.pose.position.y, p.pose.position.z] for p in plans[-1].poses])
        assert len(path) > 2 and np.max(np.abs(path[:, 1]-3.05)) > .35
        assert np.linalg.norm(path[-1, :2]-[12.05, 3.05]) < .1
        assert len(full_plans) == 1, 'Local repair must preserve the remaining global route'
        current_route = controller.follower.route
        old = Path()
        old.header.frame_id = 'map'
        old.header.stamp.sec = goal.header.stamp.sec-1
        controller.on_path(old)
        assert controller.follower.route is current_route
        # Move along the repaired route so its monotone projection reaches the end.
        dynamic.clear()
        for point in path[::5]:
            pose[:2] = map(float, point[:2])
            spin(.035)
        pose[:2] = [12.05, 3.05]
        spin(2.3)
        assert len(reached) == 1 and reached[0].header.stamp == goal.header.stamp
        assert commands[-1].linear.x == commands[-1].angular.z == 0
        spin(.4)
        assert len(reached) == 1, 'A route heartbeat must not re-arm a completed goal'
    finally:
        executor.shutdown()
        for node in (planner, controller, io):
            node.destroy_node()
        rclpy.shutdown()
