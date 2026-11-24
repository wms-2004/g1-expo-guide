"""Real mission/planner/controller in isolated DDS, with synthetic sensors only.

No velocity bridge or Unitree SDK is started. A nonzero localhost-only ROS
domain is mandatory so these messages cannot reach the robot's navigation.
"""
from copy import deepcopy
import json
import math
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
    reason='Synthetic mission test requires an isolated localhost ROS domain')


def token(stamp):
    return stamp.sec * 1000000000 + stamp.nanosec


class MissionHarness:
    """Exercise ROS subscriptions and timers instead of calling callbacks."""
    def __init__(self, tmp_path, monkeypatch, dwell_seconds=0., align_heading=False, tour_enabled=False,
                 asr_backend='unitree', wake_enabled=False, *, continuous=True, duplex_control=False):
        import rclpy
        from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
        from nav_msgs.msg import Odometry, Path
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
        from sensor_msgs.msg import PointCloud2
        from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
        from std_msgs.msg import Empty, Header, String
        from std_srvs.srv import Trigger
        from tf2_ros import TransformBroadcaster

        import g1_nav3d.planner_node as planning
        from g1_nav3d.controller_node import Controller3D
        from g1_nav3d.params import DEFAULT
        from g1_nav3d.scenes import Scene
        from g1_nav3d.waypoint_node import WaypointManager

        self.rclpy = rclpy
        self.PoseStamped, self.Path, self.String = PoseStamped, Path, String
        self.TransformStamped, self.Odometry, self.Twist = TransformStamped, Odometry, Twist
        self.Header, self.Empty, self.Trigger = Header, Empty, Trigger
        self.create_cloud = create_cloud_xyz32
        vm = Scene((14., 8.)).voxelmap()
        vm.ground_height = np.zeros(vm.shape[:2], dtype=np.float32)
        vm.save(str(tmp_path / 'map'))
        cfg = yaml.safe_load(FilePath(DEFAULT).read_text())
        cfg['planner']['replan_period'] = .15
        cfg['mission']['waypoint_dwell_seconds'] = dwell_seconds
        cfg['mission']['waypoint_align_heading'] = align_heading
        cfg['mission']['continuous'] = continuous
        cfg['tour']['enabled'] = tour_enabled
        cfg['tour']['asr_backend'] = asr_backend  # Default legacy fixture injects official text, no live microphone.
        cfg['tour']['wake_word_enabled'] = wake_enabled
        cfg_file = tmp_path / 'config.yaml'
        cfg_file.write_text(yaml.safe_dump(cfg))
        self.full_plans = []
        original = planning.plan_path

        def count(*args, **kwargs):
            self.full_plans.append(np.asarray(args[2]).copy())
            return original(*args, **kwargs)

        monkeypatch.setattr(planning, 'plan_path', count)
        rclpy.init(args=['--ros-args', '-p', f'map_file:={tmp_path}/map.yaml',
                        '-p', f'config_file:={cfg_file}',
                        '-p', f'mission_file:={tmp_path}/mission.yaml',
                        '-p', f'duplex_control:={str(duplex_control).lower()}'])
        self.planner = planning.Planner3D()
        self.controller = Controller3D()
        self.manager = WaypointManager()
        self.io = Node('continuous_mission_test_io')
        self.nodes = (self.planner, self.controller, self.manager, self.io)
        self.executor = SingleThreadedExecutor()
        for node in self.nodes:
            self.executor.add_node(node)
        self.bc = TransformBroadcaster(self.io)
        self.pose = np.array([1.05, 3.05, 1.3])
        self.yaw = 0.
        self.velocity = np.array([.45, .08, .22])
        self.feed_velocity = True
        self.obstacles = []
        self.dynamic = []
        self.commands, self.reached, self.passed, self.missions = [], [], [], []
        self.plans, self.metadata, self.states, self.waypoint_states = [], [], [], []
        self.state_times = []
        self.single_goals, self.audio = [], []
        latch = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.io.create_subscription(Twist, '/nav/cmd_vel_raw', self.commands.append, 10)
        self.io.create_subscription(PoseStamped, '/nav3d/goal_reached', self.reached.append, 10)
        self.io.create_subscription(String, '/nav3d/waypoint_passed',
                                    lambda m: self.passed.append(json.loads(m.data)), 10)
        self.io.create_subscription(Path, '/nav3d/mission', self.missions.append, 10)
        self.io.create_subscription(Path, '/nav3d/plan', self.plans.append, 10)
        self.io.create_subscription(String, '/nav3d/mission_plan',
                                    lambda m: self.metadata.append(json.loads(m.data)), 10)
        self.io.create_subscription(String, '/nav3d/controller_status',
                                    lambda m: (self.states.append(m.data),self.state_times.append(time.monotonic())), latch)
        self.io.create_subscription(String, '/nav3d/waypoint_state',
                                    lambda m: self.waypoint_states.append(json.loads(m.data)), latch)
        self.io.create_subscription(PoseStamped, '/goal_pose', self.single_goals.append, 10)
        self.io.create_subscription(String, '/nav3d/audio/request', self.audio.append, 10)
        self.draft_pub = self.io.create_publisher(String, '/nav3d/waypoint_draft', 10)
        self.mission_pub = self.io.create_publisher(Path, '/nav3d/mission', 10)
        self.metadata_pub = self.io.create_publisher(String, '/nav3d/mission_plan', 10)
        self.path_pub = self.io.create_publisher(Path, '/nav3d/plan', 10)
        self.goal_pub = self.io.create_publisher(PoseStamped, '/goal_pose', 10)
        self.reached_pub = self.io.create_publisher(PoseStamped, '/nav3d/goal_reached', 10)
        self.passed_pub = self.io.create_publisher(String, '/nav3d/waypoint_passed', 10)
        self.odom_pub = self.io.create_publisher(Odometry, '/nav/odom', qos_profile_sensor_data)
        self.hardware_pub = None if continuous else self.io.create_publisher(Twist, '/nav/hardware_cmd_vel', 10)
        self.obstacle_pub = self.io.create_publisher(PointCloud2, '/nav/obstacles', qos_profile_sensor_data)
        self.cloud_pub = self.io.create_publisher(PointCloud2, '/cloud_registered', qos_profile_sensor_data)
        self.spin(.5)

    def close(self):
        self.executor.shutdown()
        for node in self.nodes:
            node.destroy_node()
        self.rclpy.shutdown()

    def feed(self):
        stamp = self.io.get_clock().now().to_msg()
        transform = self.TransformStamped()
        transform.header.frame_id, transform.child_frame_id = 'map', 'nav_base'
        transform.header.stamp = stamp
        p = transform.transform.translation
        p.x, p.y, p.z = map(float, self.pose)
        transform.transform.rotation.z = math.sin(self.yaw / 2)
        transform.transform.rotation.w = math.cos(self.yaw / 2)
        self.bc.sendTransform(transform)
        if self.feed_velocity:
            odom = self.Odometry()
            odom.header.frame_id, odom.header.stamp = 'map', stamp
            odom.child_frame_id = 'nav_base'
            odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z = map(float, self.pose)
            odom.pose.pose.orientation.z = math.sin(self.yaw / 2)
            odom.pose.pose.orientation.w = math.cos(self.yaw / 2)
            odom.twist.twist.linear.x, odom.twist.twist.linear.y, odom.twist.twist.angular.z = map(float, self.velocity)
            self.odom_pub.publish(odom)
            if self.hardware_pub is not None:
                self.hardware_pub.publish(odom.twist.twist)
        self.obstacle_pub.publish(self.create_cloud(
            self.Header(frame_id='nav_base', stamp=stamp), self.obstacles))
        self.cloud_pub.publish(self.create_cloud(
            self.Header(frame_id='map', stamp=stamp), self.dynamic))

    def spin(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self.feed()
            for _ in range(8):
                self.executor.spin_once(timeout_sec=.002)

    def wait(self, predicate, seconds=5.):
        deadline = time.monotonic() + seconds
        while not predicate() and time.monotonic() < deadline:
            self.spin(.04)
        assert predicate(), (self.states[-5:], self.waypoint_states[-1:] if self.waypoint_states else [])

    def action(self, name):
        client = self.io.create_client(self.Trigger, '/nav3d/waypoints/' + name)
        try:
            assert client.wait_for_service(timeout_sec=2.)
            future = client.call_async(self.Trigger.Request())
            self.wait(future.done)
            return future.result()
        finally:
            self.io.destroy_client(client)

    def draft(self, points, headings=None):
        # A missing audio file and opposite saved heading must not prevent the
        # continuous mode from starting or add a stop at any waypoint.
        values = [dict(position=list(point), orientation=[0., 0., 1., 0.],
                       audio='/nonexistent/continuous-mission-test.wav') for point in points]
        if headings is not None:
            for value,heading in zip(values,headings):
                value['orientation'] = None if heading is None else [0.,0.,math.sin(heading/2),math.cos(heading/2)]
        self.draft_pub.publish(self.String(data=json.dumps(dict(frame_id='map', waypoints=values))))
        self.wait(lambda: self.manager.queue.draft == values)
        return values

    def start(self, points, headings=None):
        values = self.draft(points,headings)
        assert not self.manager.queue.active
        assert self.action('start').success
        self.wait(lambda: self.manager.queue.active and bool(self.metadata)
                  and self.metadata[-1]['stamp'] == self.manager.queue.token)
        self.wait(lambda: self.commands and self.commands[-1].linear.x > .05)
        assert self.manager.queue.draft == values
        return deepcopy(self.missions[-1]), deepcopy(self.metadata[-1])

    def move(self, xy, yaw=None, seconds=.12):
        self.pose[:2] = xy
        if yaw is not None:
            self.yaw = yaw
        self.spin(seconds)


@pytest.fixture
def mission(tmp_path, monkeypatch):
    harness = MissionHarness(tmp_path, monkeypatch)
    try:
        yield harness
    finally:
        harness.close()


def test_middle_waypoints_keep_moving_with_one_route_and_one_token(mission):
    h = mission
    draft = [[3.05, 3.05, 0.], [6.05, 3.05, 0.], [10.05, 3.05, 0.]]
    request, metadata = h.start(draft)
    stamp = token(request.header.stamp)
    assert len(h.missions) == 1 and not h.single_goals
    assert len(h.full_plans) == 3, 'One complete route must plan each ordered leg once'
    assert len(metadata['ends']) == 3 and metadata['frame'] == 'map'
    assert all(token(path.header.stamp) == stamp for path in h.plans)
    for index, point in enumerate(draft[:-1]):
        h.move([point[0] - .65, point[1]])
        assert h.manager.queue.index == index, 'Outside 0.6 m cannot pass a waypoint'
        start = len(h.commands)
        h.move([point[0] - .55, point[1]], seconds=.25)
        h.wait(lambda: h.manager.queue.index == index + 1)
        samples = h.commands[start:]
        assert samples and all(cmd.linear.x > .05 for cmd in samples), \
            'Passing a straight middle waypoint must not publish even one zero command'
        assert h.passed[-1] == dict(stamp=stamp, index=index)
        assert not h.reached and not h.single_goals and len(h.missions) == 1
        assert h.manager.queue.active and not h.audio
    count = len(h.full_plans)
    h.spin(.5)
    assert len(h.full_plans) == count, 'Heartbeat must retain the complete route'
    assert not any(state in h.states for state in (
        'braking_goal', 'aligning_goal_yaw', 'settling_goal_yaw'))
    # Real movement/noisy yaw-rate feedback and a saved opposite heading do not
    # add a stationary or orientation gate at the final waypoint either.
    h.move([9.55, 3.05], yaw=math.pi)
    h.wait(lambda: h.manager.queue.state == 'completed')
    h.wait(lambda: len(h.reached) == 1 and h.commands[-1].linear.x == h.commands[-1].angular.z == 0.)
    assert token(h.reached[0].header.stamp) == stamp
    assert h.reached[0].pose == request.poses[-1].pose
    h.spin(.5)
    assert len(h.reached) == 1 and len(h.missions) == 1 and not h.audio
    assert h.commands[-1].linear.x == h.commands[-1].angular.z == 0.


def test_loop_near_final_point_cannot_skip_order_or_support_height(mission):
    h = mission
    points = [[3.05, 3.05, 0.], [3.05, 5.05, 0.], [1.05, 3.05, 0.]]
    request, _ = h.start(points)
    h.spin(.4)
    assert h.manager.queue.active and h.manager.queue.index == 0 and not h.reached
    # At 0.65 m the 0.8 m lookahead would see around the corner if it were
    # allowed to use the next leg before passing the current waypoint.
    h.move([2.40, 3.05])
    assert h.commands[-1].linear.x > .05 and abs(h.commands[-1].angular.z) < .02
    assert h.manager.queue.index == 0
    h.pose[2] = 1.65  # Right XY, wrong physical support height.
    h.move([2.55, 3.05])
    assert h.manager.queue.index == 0 and not h.reached
    h.pose[2] = 1.3
    h.spin(.2)
    h.wait(lambda: h.manager.queue.index == 1)
    assert h.manager.queue.active and not h.reached
    h.move([3.05, 4.55], yaw=math.pi / 2)
    h.wait(lambda: h.manager.queue.index == 2)
    assert not h.reached
    h.move([1.05, 3.05], yaw=-math.pi / 2)
    h.wait(lambda: h.manager.queue.state == 'completed')
    assert len(h.reached) == 1 and token(h.reached[0].header.stamp) == token(request.header.stamp)


def test_cancel_and_new_mission_reject_old_requests_routes_and_receipts(mission):
    h = mission
    first, first_meta = h.start([[3.05, 3.05, 0.], [8.05, 3.05, 0.]])
    first_path = deepcopy(h.plans[-1])
    first_reached = deepcopy(first.poses[-1])
    first_reached.header = deepcopy(first.header)
    first_passed = dict(stamp=token(first.header.stamp), index=0)
    assert h.action('cancel').success
    h.wait(lambda: h.manager.queue.state == 'cancelled' and h.commands[-1].linear.x == 0.)
    h.wait(lambda: not h.plans[-1].poses)
    # Retained route metadata and old mission publications cannot re-arm a
    # cancelled task; cancellation must keep the last accepted epoch.
    h.mission_pub.publish(first)
    h.metadata_pub.publish(h.String(data=json.dumps(first_meta)))
    h.path_pub.publish(first_path)
    h.reached_pub.publish(first_reached)
    h.passed_pub.publish(h.String(data=json.dumps(first_passed)))
    # Goal requests use the same monotone epoch as missions. A stale external
    # single Goal must not cancel only the UI while the controller rejects it.
    h.goal_pub.publish(first_reached)
    h.spin(.4)
    assert not h.manager.queue.active and h.manager.queue.state == 'cancelled'
    assert h.commands[-1].linear.x == h.commands[-1].angular.z == 0.
    second, second_meta = h.start([[4.05, 3.05, 0.], [11.05, 3.05, 0.]])
    second_stamp = token(second.header.stamp)
    assert second_stamp > token(first.header.stamp)
    h.mission_pub.publish(first)
    h.metadata_pub.publish(h.String(data=json.dumps(first_meta)))
    h.path_pub.publish(first_path)
    h.reached_pub.publish(first_reached)
    h.passed_pub.publish(h.String(data=json.dumps(first_passed)))
    h.goal_pub.publish(first_reached)
    zero_goal = deepcopy(first_reached)
    zero_goal.header.stamp.sec = zero_goal.header.stamp.nanosec = 0
    h.goal_pub.publish(zero_goal)
    h.spin(.4)
    assert h.manager.queue.active and h.manager.queue.token == second_stamp
    assert h.manager.queue.index == 0 and h.commands[-1].linear.x > .05
    assert h.metadata[-1]['stamp'] == second_meta['stamp']
    # An external single Goal owns navigation after takeover. Replaying the
    # prior mission and route cannot restore its queue or steal control.
    goal = h.PoseStamped()
    goal.header.frame_id, goal.header.stamp = 'map', h.io.get_clock().now().to_msg()
    goal.pose.position.x, goal.pose.position.y = 6.05, 3.05
    goal.pose.orientation.w = 1.
    h.goal_pub.publish(goal)
    h.wait(lambda: h.manager.queue.state == 'single_goal' and not h.manager.queue.active)
    h.mission_pub.publish(second)
    h.metadata_pub.publish(h.String(data=json.dumps(second_meta)))
    h.spin(.4)
    assert h.manager.queue.state == 'single_goal' and not h.manager.queue.active
    assert h.controller._goal_request.header.stamp == goal.header.stamp


def test_continuous_route_still_stops_for_missing_odometry_and_close_obstacle(mission):
    h = mission
    h.start([[4.05, 3.05, 0.], [11.05, 3.05, 0.]])
    h.feed_velocity = False
    h.spin(.85)
    assert h.states[-1] == 'waiting_odometry'
    assert h.commands[-1].linear.x == h.commands[-1].angular.z == 0.
    assert h.manager.queue.active and h.manager.queue.index == 0
    h.feed_velocity = True
    h.wait(lambda: h.commands[-1].linear.x > .05)
    h.obstacles = [[.3, 0., -.45]]  # 0.85 m above the known floor.
    h.wait(lambda: h.states[-1] == 'blocked_obstacle')
    assert h.commands[-1].linear.x == h.commands[-1].angular.z == 0.
    assert h.manager.queue.active and h.manager.queue.index == 0
    h.obstacles.clear()
    h.wait(lambda: h.commands[-1].linear.x > .05)
    assert h.action('cancel').success
    h.wait(lambda: h.commands[-1].linear.x == h.commands[-1].angular.z == 0.)
    h.spin(.4)
    assert not h.manager.queue.active and h.commands[-1].linear.x == h.commands[-1].angular.z == 0.


def test_pillar_outside_turn_keeps_steering_but_close_collision_still_stops(mission):
    h = mission
    h.velocity[:] = 0.
    h.obstacles = [[1.3555641, .2209584, -.45]]
    h.start([[2.05, 2.05, 0.], [6.05, 2.05, 0.]])
    h.spin(.35)
    samples = h.commands[-5:]
    assert len(samples) == 5 and all(c.linear.x > .3 and c.angular.z < -.5 for c in samples)
    assert h.manager.queue.active and h.manager.queue.index == 0
    assert h.states[-1] == 'following'
    h.obstacles = [[.3, 0., -.45]]
    h.wait(lambda: h.states[-1] == 'blocked_obstacle')
    assert h.commands[-1].linear.x == h.commands[-1].angular.z == 0.
    h.obstacles.clear()
    h.wait(lambda: h.commands[-1].linear.x > .3)
    assert h.manager.queue.active


def test_five_second_stop_at_station_resumes_same_mission_and_final_stop(tmp_path,monkeypatch):
    h=MissionHarness(tmp_path,monkeypatch,dwell_seconds=5.)
    try:
        request,metadata=h.start([[3.05,3.05,0.],[8.05,3.05,0.]])
        h.move([2.5,3.05],seconds=.15)
        h.wait(lambda:h.states[-1]=='waypoint_dwell')
        started=h.state_times[h.states.index('waypoint_dwell')]
        first=len(h.commands)
        while time.monotonic()-started<4.75:
            h.spin(.04)
            assert h.manager.queue.index==0 and not h.passed and not h.reached
            assert all(c.linear.x==c.angular.z==0. for c in h.commands[first:])
        h.wait(lambda:h.manager.queue.index==1,seconds=1.3)
        h.wait(lambda:h.commands[-1].linear.x>.05)
        assert time.monotonic()-started>=4.9
        assert len(h.missions)==1 and not h.single_goals
        assert h.passed[-1]==dict(stamp=token(request.header.stamp),index=0)
        assert all(m['stamp']==metadata['stamp'] for m in h.metadata if m['points'])
        for x in np.arange(3.,8.,.4):h.move([float(x),3.05],seconds=.04)
        h.move([7.55,3.05],seconds=.12)
        h.wait(lambda:h.states[-1]=='waypoint_dwell')
        assert not h.reached
        h.spin(5.2)
        h.wait(lambda:h.manager.queue.state=='completed')
        assert len(h.reached)==1
        assert h.commands[-1].linear.x==h.commands[-1].angular.z==0.
    finally:
        h.close()


def test_cancel_during_dwell_cannot_resume_after_timer(tmp_path,monkeypatch):
    h=MissionHarness(tmp_path,monkeypatch,dwell_seconds=.25)
    try:
        h.start([[3.05,3.05,0.],[8.05,3.05,0.]])
        h.move([2.5,3.05],seconds=.05)
        h.wait(lambda:h.states[-1]=='waypoint_dwell')
        assert h.action('cancel').success
        first=len(h.commands)
        h.spin(.65)
        assert not h.manager.queue.active and not h.passed and not h.reached
        assert all(c.linear.x==c.angular.z==0. for c in h.commands[first:])
    finally:
        h.close()


def test_saved_heading_at_every_station_precedes_dwell_and_final_receipt(tmp_path,monkeypatch):
    h=MissionHarness(tmp_path,monkeypatch,dwell_seconds=.6,align_heading=True)
    try:
        h.velocity[:]=0.
        request,_=h.start([[3.05,3.05,0.],[8.05,3.05,0.]],headings=[math.pi/2,-.4])
        h.move([2.5,3.05],seconds=.1)
        h.wait(lambda:h.states[-1]=='aligning_goal_yaw')
        h.spin(.5)
        assert h.manager.queue.index==0 and not h.passed and not h.reached
        assert h.commands[-1].linear.x==0. and .7<h.commands[-1].angular.z<=.8
        assert h.controller._mission_dwell_until is None
        h.yaw=math.pi/2-.2;h.velocity[2]=.15;h.spin(.15)
        assert 0.<h.commands[-1].angular.z<.4 and h.commands[-1].linear.x==0.
        h.yaw=math.pi/2-math.radians(9);h.velocity[2]=.3
        h.wait(lambda:h.states[-1]=='waypoint_dwell')
        deadline=h.controller._mission_dwell_until
        start=len(h.commands)
        h.yaw=math.pi/2-.25;h.pose[0]=2.3;h.spin(.2)
        assert h.states[-1]=='waypoint_dwell'
        assert h.controller._mission_dwell_until==deadline
        assert all(c.linear.x==c.angular.z==0. for c in h.commands[start:])
        assert h.manager.queue.index==0 and not h.passed
        h.wait(lambda:h.manager.queue.index==1)
        assert len(h.missions)==1 and not h.single_goals
        h.move([7.55,3.05],seconds=.1)
        h.wait(lambda:h.states[-1]=='aligning_goal_yaw')
        assert h.commands[-1].linear.x==0. and h.commands[-1].angular.z<0. and not h.reached
        h.yaw=-.4
        h.wait(lambda:h.states[-1]=='waypoint_dwell')
        deadline=h.controller._mission_dwell_until
        start=len(h.commands)
        h.yaw=-.2;h.pose[0]=7.3;h.spin(.2)
        assert h.states[-1]=='waypoint_dwell' and not h.reached
        assert h.controller._mission_dwell_until==deadline
        h.wait(lambda: h.manager.queue.state == 'completed' and h.reached)
        assert len(h.reached)==1 and h.reached[0].pose==request.poses[-1].pose
        assert h.commands[-1].linear.x==h.commands[-1].angular.z==0.
        assert all(c.linear.x==c.angular.z==0. for c in h.commands[start:])
    finally:
        h.close()


def test_cancel_during_heading_cannot_resume_or_start_old_dwell(tmp_path,monkeypatch):
    h=MissionHarness(tmp_path,monkeypatch,dwell_seconds=.1,align_heading=True)
    try:
        h.velocity[:]=0.
        h.start([[3.05,3.05,0.],[8.05,3.05,0.]],headings=[1.,-1.])
        h.move([2.5,3.05],seconds=.1)
        h.wait(lambda:h.states[-1]=='aligning_goal_yaw')
        assert h.action('cancel').success
        start=len(h.commands);h.yaw=1.;h.spin(.8)
        assert not h.manager.queue.active and not h.passed and not h.reached
        assert all(c.linear.x==c.angular.z==0. for c in h.commands[start:])
    finally:
        h.close()


def test_sdk_recovery_holds_zero_preserves_station_and_pauses_heading_stall(tmp_path,monkeypatch):
    h=MissionHarness(tmp_path,monkeypatch,dwell_seconds=.15,align_heading=True)
    try:
        from rclpy.qos import QoSProfile,DurabilityPolicy
        bridge=h.io.create_publisher(h.String,'/nav/bridge_status',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        h.velocity[:]=0.
        request,_=h.start([[3.05,3.05,0.],[8.05,3.05,0.]],headings=[1.,-1.])
        h.move([2.5,3.05],seconds=.1)
        h.wait(lambda:h.states[-1]=='aligning_goal_yaw')
        bridge.publish(h.String(data='live sdk_timeout_recovering fsm=501 mode=0 sdk_ret=3104'))
        h.wait(lambda:h.states[-1]=='sdk_timeout_recovering')
        first=len(h.commands)
        h.spin(6.3)  # Longer than the normal heading stall timeout.
        assert h.manager.queue.active and h.manager.queue.index==0 and not h.passed
        assert h.controller._heading_controller.fault is None
        assert all(c.linear.x==c.angular.z==0. for c in h.commands[first:])
        assert len(h.missions)==1 and h.controller._goal_request.header.stamp==request.header.stamp
        bridge.publish(h.String(data='live sdk_timeout_recovered fsm=501 mode=0 sdk_ret=0'))
        h.wait(lambda:h.states[-1]=='aligning_goal_yaw')
        h.yaw=1.;h.wait(lambda:h.manager.queue.index==1)
        assert h.manager.queue.active and len(h.missions)==1 and len(h.passed)==1
        bridge.publish(h.String(data='live sdk_error fsm=501 mode=0 sdk_ret=3104'))
        h.wait(lambda:not h.manager.queue.active)
        assert h.manager.queue.state=='bridge_disabled'
    finally:
        h.close()


def test_cancel_during_sdk_recovery_cannot_resume_old_task(tmp_path,monkeypatch):
    h=MissionHarness(tmp_path,monkeypatch,align_heading=True)
    try:
        from rclpy.qos import QoSProfile,DurabilityPolicy
        bridge=h.io.create_publisher(h.String,'/nav/bridge_status',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        h.start([[3.05,3.05,0.],[8.05,3.05,0.]],headings=[1.,-1.])
        bridge.publish(h.String(data='live sdk_timeout_recovering fsm=501 mode=0 sdk_ret=3104'))
        h.wait(lambda:h.states[-1]=='sdk_timeout_recovering')
        assert h.action('cancel').success
        first=len(h.commands)
        bridge.publish(h.String(data='live sdk_timeout_recovered fsm=501 mode=0 sdk_ret=0'))
        h.spin(.5)
        assert not h.manager.queue.active and not h.passed and not h.reached
        assert all(c.linear.x==c.angular.z==0. for c in h.commands[first:])
    finally:
        h.close()


def test_velocity_gate_hold_preserves_station_during_heading_alignment(tmp_path, monkeypatch):
    from std_msgs.msg import Bool

    h = MissionHarness(tmp_path, monkeypatch, dwell_seconds=.1, align_heading=True)
    try:
        health = h.io.create_publisher(Bool, '/nav/healthy', 10)
        h.velocity[:] = 0.
        request, _ = h.start([[3.05, 3.05, 0.], [8.05, 3.05, 0.]], headings=[1., -1.])
        h.move([2.5, 3.05], seconds=.1)
        h.wait(lambda: h.states[-1] == 'aligning_goal_yaw')
        health.publish(Bool(data=False))
        h.wait(lambda: h.states[-1] == 'navigation_unhealthy')
        first = len(h.commands)
        h.spin(h.controller.c['terminal_turn_stall_timeout'] + .3)
        assert h.manager.queue.active and h.manager.queue.index == 0
        assert not h.passed and h.controller.follower.phase != 'fault'
        assert all(c.linear.x == c.angular.z == 0. for c in h.commands[first:])
        health.publish(Bool(data=True))
        h.wait(lambda: h.states[-1] == 'aligning_goal_yaw')
        h.yaw = 1.
        h.wait(lambda: h.manager.queue.index == 1 and len(h.passed) == 1)
        assert len(h.missions) == 1
        assert h.controller._goal_request.header.stamp == request.header.stamp
    finally:
        h.close()


def test_velocity_gate_hold_does_not_fault_single_goal_turn(tmp_path, monkeypatch):
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import Bool

    h = MissionHarness(tmp_path, monkeypatch)
    try:
        health = h.io.create_publisher(Bool, '/nav/healthy', 10)
        policy = h.io.create_publisher(h.String, '/nav3d/waypoint_policy',
                                      QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        goal = h.PoseStamped()
        goal.header.frame_id = 'map'
        goal.header.stamp = h.io.get_clock().now().to_msg()
        goal.pose.position.x, goal.pose.position.y = 3.05, 3.05
        goal.pose.orientation.z, goal.pose.orientation.w = math.sin(.5), math.cos(.5)
        h.velocity[:] = 0.
        h.goal_pub.publish(goal)
        h.wait(lambda: h.states[-1:] == ['following'])
        policy.publish(h.String(data=json.dumps(dict(stamp=token(goal.header.stamp), mode='align'))))
        h.wait(lambda: h.controller.follower.mode == 'align')
        h.move([3.05, 3.05])
        h.wait(lambda: h.states[-1:] == ['aligning_goal_yaw'])
        health.publish(Bool(data=False))
        h.wait(lambda: h.states[-1:] == ['navigation_unhealthy'])
        h.spin(h.controller.c['terminal_turn_stall_timeout'] + .3)
        assert h.controller.follower.phase == 'align' and not h.reached
        assert h.commands[-1].angular.z == 0.
        health.publish(Bool(data=True))
        h.wait(lambda: h.states[-1:] == ['aligning_goal_yaw'])
        h.yaw = 1.
        h.wait(lambda: len(h.reached) == 1)
        assert h.reached[0].header.stamp == goal.header.stamp
    finally:
        h.close()


def test_invalid_heading_request_cannot_replace_only_one_navigation_node(tmp_path,monkeypatch):
    h=MissionHarness(tmp_path,monkeypatch,dwell_seconds=.1,align_heading=True)
    try:
        request,_=h.start([[3.05,3.05,0.],[8.05,3.05,0.]],headings=[1.,-1.])
        invalid=deepcopy(request)
        invalid.header.stamp=h.io.get_clock().now().to_msg()
        invalid.poses[0].pose.orientation.w=float('nan')
        h.mission_pub.publish(invalid);h.spin(.35)
        assert h.controller._goal_request.header.stamp==request.header.stamp
        assert h.planner.goal_stamp==request.header.stamp
        assert h.manager.queue.active and h.manager.queue.token==token(request.header.stamp)
        assert all(m['stamp']==token(request.header.stamp) for m in h.metadata if m['points'])
    finally:
        h.close()
