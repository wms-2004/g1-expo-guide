#!/usr/bin/env python3
"""Follow the complete route; localization and SDK gait control stay separate."""
from __future__ import annotations

import json
import math
import time
from copy import deepcopy

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, Empty, String
from tf2_ros import Buffer, TransformListener

from .params import load_config
from .exhibit_geometry import board_clearance
from .path_tracking import Command, PathFollower, Route
from .obstacle_guard import braking_cap, swept_distances
from .heading_alignment import HeadingAlignment, mission_yaws
from .stationary import StationaryObserver
from .traversal import GroundReference
from .tour_contract import TourGate


def _yaw_of(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def _token(stamp):
    return stamp.sec*1000000000+stamp.nanosec


def _point_at(path, i0, distance):
    return Route(np.asarray(path)[i0:]).point(distance)


def _report_state(node, reason):
    if reason != node._last_state:
        node.state_pub.publish(String(data=reason))
        node._last_state = reason
        if reason == 'goal_reached' and node._goal_request is not None:
            node.completion_pub.publish(node._goal_request)


class Controller3D(Node):
    def __init__(self):
        super().__init__('nav3d_controller')
        self.declare_parameter('config_file', '')
        self.declare_parameter('map_file', '')
        filename = self.get_parameter('config_file').value or None
        if filename and filename.startswith('package://g1_nav3d'):
            from ament_index_python.packages import get_package_share_directory
            filename = filename.replace('package://g1_nav3d', get_package_share_directory('g1_nav3d'))
        self.cfg = load_config(filename)
        self.tour_gate = TourGate(bool(self.cfg.get('tour', {}).get('enabled', False)))
        self.c, self.tp = self.cfg['controller'], self.cfg['topics']
        self._surveyed_boards = [
            (np.asarray(board['endpoints'], dtype=float)[:, :2], board.get('base_projection_m', .25))
            for board in self.c.get('board_footprints', ())]
        self.waypoint_dwell_seconds = float(self.cfg.get('mission', {}).get('waypoint_dwell_seconds', 5.))
        if not np.isfinite(self.waypoint_dwell_seconds) or self.waypoint_dwell_seconds < 0:
            raise ValueError('waypoint_dwell_seconds must be finite and nonnegative')
        self.waypoint_align_heading = bool(self.cfg.get('mission', {}).get('waypoint_align_heading', True))
        self._heading_controller = HeadingAlignment(self.cfg.get('mission', {}))
        filename = self.get_parameter('map_file').value
        self.ground = GroundReference.load(filename) if filename else None
        self.follower = PathFollower(self.c)
        self.stationary = StationaryObserver(speed_limit=self.c['terminal_settle_speed'],
                                             yaw_rate_limit=self.c['terminal_yaw_settle_speed'])
        self._goal_request = None
        self._request_epoch = 0
        self._has_received_request = False
        self._mission_points = self._mission_ends = None
        self._mission_index = 0
        self._mission_waiting = False
        self._mission_dwell_index = self._mission_dwell_until = None
        self._mission_yaws = self._mission_heading_index = None
        self._mission_reacquiring = False
        self._mission_station_command = None
        self._bridge_recovering = False
        self._bridge_navigation_unhealthy = False
        self._navigation_healthy = True
        self._waypoint_policies = {}
        self._last_state = None
        self._smoothed_motion = None
        self._smoothed_motion_time = -float('inf')
        self._path_time = self._velocity_time = self._obstacle_time = -float('inf')
        self._blocked_until = self._replan_time = -float('inf')
        self._foot_offset = None
        self._terrain_route = None
        self._velocity = None
        self.obstacles = np.empty((0, 3))
        self.obstacles_frame = ''
        self._depth_obstacles = np.empty((0, 3))
        self._depth_stamp = -float('inf')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        latch = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        sensor = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.pub = self.create_publisher(Twist, self.tp['cmd_vel_topic'], 1)
        self.state_pub = self.create_publisher(String, '/nav3d/controller_status', latch)
        self.completion_pub = self.create_publisher(PoseStamped, '/nav3d/goal_reached', 10)
        self.passage_pub = self.create_publisher(String, '/nav3d/waypoint_passed', 10)
        self.tour_pub = self.create_publisher(String, '/nav3d/tour/navigation', 10)
        self.create_subscription(String, '/nav3d/tour/control', self.on_tour_control, 10)
        self._replan_req = self.create_publisher(Bool, '/nav3d/replan_request', 1)
        self.create_subscription(PoseStamped, self.tp['goal_topic'], self.on_goal_request, 1)
        self.create_subscription(Path, '/nav3d/mission', self.on_mission, 10)
        self.create_subscription(String, '/nav3d/mission_plan', self.on_mission_plan, 10)
        self.create_subscription(PoseStamped, '/nav3d/goal', self.on_goal, latch)
        self.create_subscription(Path, self.tp['plan_topic'], self.on_path, 1)
        self.create_subscription(String, '/nav3d/waypoint_policy', self.on_waypoint_policy, latch)
        self.create_subscription(Empty, '/nav3d/cancel', self.on_cancel, 10)
        self.create_subscription(Odometry, '/nav/odom', self.on_velocity, sensor)
        self.create_subscription(Twist, '/nav/cmd_vel_smoothed', self.on_smoothed_motion, sensor)
        self.create_subscription(PointCloud2, '/nav/obstacles', self.on_obstacles, sensor)
        if self.tp.get('depth_obstacle_topic'):
            self.create_subscription(PointCloud2, self.tp['depth_obstacle_topic'],
                                     self.on_depth_obstacles, sensor)
        self.create_subscription(Bool, '/nav/healthy', self.on_navigation_health, sensor)
        self.create_subscription(String, '/nav/bridge_status', self.on_bridge, latch)
        self.create_timer(.05, self.tick)
        self.create_timer(.1, self.publish_tour)
        self.get_logger().info('Pure Pursuit：完整路径跟踪；局部绕行仍由规划器处理')

    def on_goal_request(self, msg):
        token = _token(msg.header.stamp)
        epoch = getattr(self, '_request_epoch', 0)
        if token < 0 or (getattr(self, '_has_received_request', False) and token <= epoch):
            return False
        self._request_epoch, self._has_received_request = token, True
        self._mission_points = self._mission_ends = None
        self._mission_index, self._mission_waiting = 0, False
        self._mission_dwell_index = self._mission_dwell_until = None
        self._mission_yaws = self._mission_heading_index = None
        self._mission_reacquiring = False
        self._mission_station_command = None
        if hasattr(self, '_heading_controller'):
            self._heading_controller.reset()
        self.follower.reset()
        self.stationary.reset()
        self._goal_request = msg
        if hasattr(self, 'tour_gate'):
            self.tour_gate.reset(token)
        self.follower.set_mode(self._waypoint_policies.get(token, 'stop'))
        self._foot_offset = self._terrain_route = None
        self._last_state = None
        self.stop('waiting_path')
        return True

    def on_mission(self, msg):
        if (msg.header.frame_id != self.tp['map_frame'] or not 1 <= len(msg.poses) <= 500
                or _token(msg.header.stamp) <= 0 or msg.header.stamp.nanosec >= 1000000000):
            return
        points = np.array([[p.pose.position.x, p.pose.position.y, p.pose.position.z] for p in msg.poses])
        if (not np.isfinite(points).all()
                or any(p.header.frame_id not in ('', self.tp['map_frame']) for p in msg.poses)):
            return
        try:
            yaws = mission_yaws(msg.poses)
        except ValueError:
            return
        goal = deepcopy(msg.poses[-1]); goal.header = deepcopy(msg.header)
        if not self.on_goal_request(goal):
            return
        self._mission_points = points
        self._mission_yaws = yaws
        self._mission_waiting = True
        self.follower.goal = points[0].copy()
        self.follower.set_mode('through' if len(points) > 1 and self.waypoint_dwell_seconds == 0 else 'stop')

    def on_mission_plan(self, msg):
        if (self._mission_points is None or self._goal_request is None
                or self.follower.phase in ('done', 'fault')):
            return
        try:
            payload = json.loads(msg.data)
            if (payload['stamp'] != _token(self._goal_request.header.stamp)
                    or payload['frame'] != self.tp['map_frame']):
                return
            points = np.asarray(payload['points'], float)
            if not len(points):
                self._mission_waiting = True
                self.stop('waiting_path')
                return
            ends = payload['ends']
            if (points.ndim != 2 or points.shape[1] != 3 or not np.isfinite(points).all()
                    or len(ends) != len(self._mission_points)
                    or any(type(i) is not int for i in ends)
                    or ends[0] < 0 or ends[-1] != len(points)-1
                    or np.any(np.diff(ends) < 0)):
                raise ValueError('Invalid continuous route boundaries')
            if np.any(np.linalg.norm(points[ends, :2]-self._mission_points[:, :2], axis=1) > self.c['goal_tolerance']):
                raise ValueError('Continuous route misses a waypoint')
            progress = self.follower.route.progress if self.follower.route is not None else 0.
            changed = self.follower.set_path(points)
            keep = np.r_[True, np.linalg.norm(np.diff(points[:, :2], axis=0), axis=1) > 1e-8]
            self._mission_ends = (np.cumsum(keep)-1)[ends]
            route = self.follower.route
            lower = route.s[self._mission_ends[self._mission_index-1]] if self._mission_index else 0.
            upper = route.s[self._mission_ends[self._mission_index]]
            route.progress = float(np.clip(progress, lower, upper))
            if changed:
                self._set_terrain_route()
            self._path_time = time.monotonic()
            self._mission_waiting = False
        except (ValueError, TypeError, KeyError, IndexError):
            self._mission_waiting = True
            self.stop('waiting_path')

    def on_goal(self, msg):
        if (self._goal_request is None or msg.header.frame_id != self.tp['map_frame']
                or _token(msg.header.stamp) != _token(self._goal_request.header.stamp)):
            return
        if self._mission_points is not None:
            return  # Per-station targets come from the atomic mission, not its final confirmation.
        p, q = msg.pose.position, msg.pose.orientation
        goal = np.array([p.x, p.y, p.z])
        if not np.isfinite(goal).all():
            return
        self.follower.goal = goal
        self.follower.goal_yaw = _yaw_of(q) if q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w > .5 else None

    def on_path(self, msg):
        # Path stamp is the original request token, including on heartbeats.
        if (self._goal_request is None or msg.header.frame_id != self.tp['map_frame']
                or _token(msg.header.stamp) != _token(self._goal_request.header.stamp)):
            return
        if self.follower.phase in ('done', 'fault'):
            return
        if self._mission_points is not None:
            return  # Continuous routes require waypoint boundaries from mission_plan.
        if not msg.poses:
            self.follower.route = self._terrain_route = None
            self.stop('waiting_path')
            return
        try:
            points = np.array([[p.pose.position.x, p.pose.position.y, p.pose.position.z] for p in msg.poses])
            changed = self.follower.set_path(points)
        except (ValueError, TypeError):
            self.follower.route = None
            self.stop('waiting_path')
            return
        self._path_time = time.monotonic()
        if changed:
            self._set_terrain_route()

    def _set_terrain_route(self):
        points = self.follower.route.points
        level = self.ground.to_level(points) if self.ground is not None else points.copy()
        if self.ground is not None:
            surfaces = self.ground.at(level[:, :2])
            level[:, 2] = np.where(np.isfinite(surfaces), surfaces, level[:, 2])
        self._terrain_route = level

    def on_waypoint_policy(self, msg):
        try:
            policy = json.loads(msg.data)
            token, mode = int(policy['stamp']), policy['mode']
            if token <= 0 or mode not in ('through', 'stop', 'align'):
                return
        except (ValueError, TypeError, KeyError):
            return
        self._waypoint_policies[token] = mode
        if len(self._waypoint_policies) > 16:
            del self._waypoint_policies[next(iter(self._waypoint_policies))]
        if self._goal_request is not None and token == _token(self._goal_request.header.stamp):
            if self._mission_points is None:
                self.follower.set_mode(mode)

    def on_bridge(self, msg):
        reason = msg.data.split()[1:2]
        self._bridge_recovering = reason == ['sdk_timeout_recovering']
        self._bridge_navigation_unhealthy = reason == ['navigation_unhealthy']

    def on_navigation_health(self, msg):
        self._navigation_healthy = msg.data

    def on_tour_control(self, msg):
        if self._mission_points is None or self._goal_request is None:
            return
        try:
            self.tour_gate.receive(json.loads(msg.data), self._mission_index, time.monotonic())
        except (ValueError, TypeError, AttributeError):
            return

    def publish_tour(self):
        active = (self._mission_points is not None and self._goal_request is not None
                  and self.follower.phase not in ('done', 'fault'))
        self.tour_pub.publish(String(data=json.dumps(dict(
            stamp=_token(self._goal_request.header.stamp) if self._goal_request else 0,
            enabled=self.tour_gate.enabled, active=active, index=self._mission_index,
            arrived=active and self._mission_dwell_index == self._mission_index,
            state=self._last_state, seq=self.tour_gate.seq,
            dwell_remaining=max(0., (self._mission_dwell_until or 0.)-time.monotonic())))))

    def on_velocity(self, msg):
        v = msg.twist.twist
        self._velocity = np.array([v.linear.x, v.linear.y, v.angular.z])
        self._velocity_time = time.monotonic()
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        stamp = _token(msg.header.stamp)
        self.stationary.add(self._velocity_time, [p.x, p.y], _yaw_of(q), self._velocity,
                            source_stamp=stamp if stamp else None)

    def on_smoothed_motion(self, msg):
        velocity = np.array([msg.linear.x, msg.angular.z])
        if np.isfinite(velocity).all():
            self._smoothed_motion = velocity
            self._smoothed_motion_time = time.monotonic()

    def on_obstacles(self, msg):
        try:
            pts = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=True)
            self.obstacles = np.asarray(pts, float).reshape(-1, 3)
        except (ValueError, TypeError, AssertionError):
            return
        self.obstacles_frame = msg.header.frame_id
        self._obstacle_time = time.monotonic()

    def on_depth_obstacles(self, msg):
        if msg.header.frame_id != self.tp['map_frame']:
            return
        try:
            points = point_cloud2.read_points_numpy(
                msg, field_names=('x', 'y', 'z'), skip_nans=True).reshape(-1, 3)
        except (ValueError, TypeError, AssertionError):
            return
        self._depth_obstacles = points
        self._depth_stamp = _token(msg.header.stamp) * 1e-9

    def _fresh_depth_in_base(self):
        stamp = getattr(self, '_depth_stamp', -float('inf'))
        if not np.isfinite(stamp) or not -.05 <= self.get_clock().now().nanoseconds * 1e-9 - stamp <= .65:
            return np.empty((0, 3))
        try:
            tr = self.tf_buffer.lookup_transform(
                self.tp['base_frame'], self.tp['map_frame'], rclpy.time.Time()).transform
            q, t = tr.rotation, tr.translation
            return Rotation.from_quat([q.x, q.y, q.z, q.w]).apply(self._depth_obstacles) + [t.x, t.y, t.z]
        except Exception:
            return np.empty((0, 3))

    def on_cancel(self, msg):
        self._request_epoch = max(getattr(self, '_request_epoch', 0), self.get_clock().now().nanoseconds) if hasattr(self, 'get_clock') else getattr(self, '_request_epoch', 0)
        self._has_received_request = True
        self._mission_points = self._mission_ends = None
        self._mission_index, self._mission_waiting = 0, False
        self._mission_dwell_index = self._mission_dwell_until = None
        self._mission_yaws = self._mission_heading_index = None
        self._mission_reacquiring = False
        self._mission_station_command = None
        if hasattr(self, '_heading_controller'):
            self._heading_controller.reset()
        self.follower.reset()
        self.stationary.reset()
        self._goal_request = self._foot_offset = self._terrain_route = None
        if hasattr(self, 'tour_gate'):
            self.tour_gate.reset(0)
        self.stop('cancelled')

    def pose(self):
        try:
            tr = self.tf_buffer.lookup_transform(self.tp['map_frame'], self.tp['base_frame'], rclpy.time.Time())
        except Exception:
            return None
        stamp = _token(tr.header.stamp)
        if stamp and (self.get_clock().now().nanoseconds-stamp)*1e-9 > .6:
            return None
        t, q = tr.transform.translation, tr.transform.rotation
        return np.array([t.x, t.y, t.z]), _yaw_of(q)

    def guard_tripped(self, motion=None):
        now = time.monotonic()
        if now-self._obstacle_time > self.c['obstacle_timeout']:
            return True, 0., 'obstacle_cloud_stale'
        p = self.obstacles
        immediate = ((p[:, 0] > .05) & (p[:, 0] <= self.c['emergency_zone'])
                 & (np.abs(p[:, 1]) < self.c['guard_half_width']))
        travel = np.full(len(p), np.inf)
        if motion is not None and len(p):
            # Use the actual curved command, not the body's straight-ahead box.
            # A pillar outside the turn must not suppress both vx and wz.
            try:
                if self.obstacles_frame == self.tp['base_frame']:
                    body = p
                else:
                    tr = self.tf_buffer.lookup_transform(self.tp['base_frame'], self.obstacles_frame, rclpy.time.Time())
                    q, t = tr.transform.rotation, tr.transform.translation
                    body = Rotation.from_quat([q.x, q.y, q.z, q.w]).apply(p)+[t.x,t.y,t.z]
                travel = swept_distances(body[:, :2], *motion, self.c['slow_zone'],
                                         self.c['guard_half_width'])
                # Braking/steering cannot happen instantly. Keep obstacles on
                # the recent smoothed command and measured motion in the sweep.
                candidates = []
                if (self._smoothed_motion is not None
                        and now-self._smoothed_motion_time < .6):
                    candidates.append(self._smoothed_motion)
                if self._velocity is not None and now-self._velocity_time < .6:
                    candidates.append(self._velocity[[0, 2]])
                for previous in candidates:
                    if previous[0] <= .05:
                        continue  # stationary odometry noise is not forward travel
                    if abs(previous[1]*motion[0]-motion[1]*previous[0]) < 1e-5:
                        continue  # equal curvature has exactly the same sweep
                    for ratio in (.0, .25, .5, .75):
                        transition = previous*(1.-ratio)+np.asarray(motion)*ratio
                        travel = np.minimum(travel, swept_distances(body[:, :2],
                            *transition, self.c['slow_zone'], self.c['guard_half_width']))
            except Exception:
                return True, 0., 'obstacle_transform_unavailable'
        front = immediate | np.isfinite(travel)
        if front.any() and self.c['traversal_height'] > 0:
            if self.ground is None or not self.obstacles_frame:
                return True, 0., 'obstacle_transform_unavailable'
            try:
                tr = self.tf_buffer.lookup_transform(self.ground.frame, self.obstacles_frame, rclpy.time.Time())
                bt = self.tf_buffer.lookup_transform(self.ground.frame, self.tp['base_frame'], rclpy.time.Time())
                q, t = tr.transform.rotation, tr.transform.translation
                ids = np.flatnonzero(front)
                world = Rotation.from_quat([q.x, q.y, q.z, q.w]).apply(p[ids])+[t.x, t.y, t.z]
                base = bt.transform.translation
                front[ids] &= self.ground.blocking(world, self.c['traversal_height'], [base.x, base.y])
            except Exception:
                return True, 0., 'obstacle_transform_unavailable'
        immediate &= front
        depth = self._fresh_depth_in_base() if self.tp.get('depth_obstacle_topic') else np.empty((0, 3))
        depth_immediate = ((depth[:, 0] > .05) & (depth[:, 0] <= self.c['emergency_zone'])
                           & (np.abs(depth[:, 1]) < self.c['guard_half_width'])).any()
        depth_distance = float('inf')
        if motion is not None and len(depth):
            depth_distance = float(swept_distances(depth[:, :2], *motion, self.c['slow_zone'],
                                                  self.c['guard_half_width']).min())
        if (front.any() or depth_immediate or np.isfinite(depth_distance)) and now-self._replan_time > 1.:
            self._replan_req.publish(Bool(data=True))
            self._replan_time = now
        if immediate.any() or depth_immediate:
            self._blocked_until = now+self.c['resume_hold']
            return True, 0., 'blocked_obstacle'
        if now < self._blocked_until:
            return True, 0., 'obstacle_resume_hold'
        distance = float(travel[front].min()) if front.any() else float('inf')
        distance = min(distance, depth_distance)
        if distance <= 0.:
            self._blocked_until = now+self.c['resume_hold']
            return True, 0., 'blocked_obstacle'
        cap = braking_cap(distance, self.c.get('obstacle_deceleration', .35),
                          self.c.get('obstacle_reaction_time', .5))
        return False, cap, ''

    def height_ok(self, position):
        if self.ground is None:
            return True
        level = self.ground.to_level(position)
        floor = self.ground.at(level[:2])[0]
        if self._foot_offset is None:
            offset = level[2]-floor
            if np.isfinite(offset) and .4 <= offset <= 1.7:
                self._foot_offset = float(offset)
        goal = self.ground.to_level(self.follower.goal)
        target = self.ground.at(goal[:2])[0]
        return (self._foot_offset is not None and np.isfinite([floor, target]).all()
                and abs(level[2]-self._foot_offset-target) <= self.c['goal_height_tolerance']
                and abs(floor-target) <= max(.05, self.ground.res*.5)+1e-6)

    def terrain_ahead(self, position, end_distance=None):
        route = self.follower.route
        route.project(position[:2], self.c['projection_window'], end=end_distance)
        limit = route.length if end_distance is None else end_distance
        heights = np.interp(np.linspace(route.progress, min(limit, route.progress+1.5), 16),
                            route.s, self._terrain_route[:, 2])
        return np.ptp(heights) >= self.c['terrain_height_trigger']

    def stop(self, reason):
        if (reason not in ('waypoint_dwell', 'goal_reached')
                and self._mission_heading_index is not None):
            self._heading_controller.pause(time.monotonic())
        self.follower.hold()
        self.stationary.reset()
        _report_state(self, reason)
        self.pub.publish(Twist())

    def _advance_mission(self, position, now, yaw=None):
        """Latch each arrival once; a monotonic zero-command hold precedes passage.

        Heartbeats, body sway and noise cannot restart the countdown. Cancellation
        and a new request clear it; overlapping stations each get their own hold.
        """
        self._mission_station_command = None
        while True:
            index = self._mission_index
            final = index == len(self._mission_points)-1
            self.follower.goal = self._mission_points[index].copy()
            self.follower.set_mode('stop' if final or self.waypoint_dwell_seconds > 0 else 'through')
            yaws = getattr(self, '_mission_yaws', None)
            align = getattr(self, 'waypoint_align_heading', False) and yaws is not None and yaws[index] is not None
            if align and self._mission_dwell_index != index:
                tolerance = self.c['goal_tolerance'] if final else self.c['waypoint_tolerance']
                if (np.linalg.norm(self.follower.goal[:2]-position[:2]) > tolerance
                        or not self.height_ok(position)):
                    if self._mission_heading_index == index:
                        self._heading_controller.reset()
                        self._mission_heading_index = None
                        self._mission_dwell_index = self._mission_dwell_until = None
                        self._mission_reacquiring = True
                    return False
                self._mission_reacquiring = False
                if self._mission_heading_index != index:
                    self._heading_controller.reset()
                    self._mission_heading_index = index
                command = self._heading_controller.command(yaws[index], yaw, float(self._velocity[2]), now)
                if command is not None:
                    self._mission_dwell_index = self._mission_dwell_until = None
                    self._mission_station_command = command
                    if self._heading_controller.fault:
                        self.follower.phase, self.follower.fault_state = 'fault', command.state
                    return True
            if self._mission_dwell_index != index:
                tolerance = self.c['goal_tolerance'] if final else self.c['waypoint_tolerance']
                if (np.linalg.norm(self.follower.goal[:2]-position[:2]) > tolerance
                        or not self.height_ok(position)):
                    return False
                self._mission_dwell_index = index
                self._mission_dwell_until = now+self.waypoint_dwell_seconds
            if now < self._mission_dwell_until:
                return True
            gate = getattr(self, 'tour_gate', None)
            if gate is not None and gate.enabled and gate.released != index:
                return True
            if final:
                # Both tolerances were met together before the fixed hold. Do
                # not let the final follower reopen acceptance after body sway.
                self.follower.phase = 'done'
                return False
            self._mission_index += 1
            self._mission_dwell_index = self._mission_dwell_until = None
            self._mission_heading_index = None
            if hasattr(self, '_heading_controller'):
                self._heading_controller.reset()
            self.passage_pub.publish(String(data=json.dumps(dict(
                stamp=_token(self._goal_request.header.stamp), index=index))))

    def tick(self):
        now = time.monotonic()
        if self.follower.phase in ('done', 'fault'):
            return self.stop('goal_reached' if self.follower.phase == 'done' else self.follower.fault_state)
        if getattr(self, '_bridge_recovering', False):
            # Pause heading progress/stall timers while the bridge probes ZERO.
            # The active mission and current station remain unchanged.
            return self.stop('sdk_timeout_recovering')
        if (not getattr(self, '_navigation_healthy', True)
                or getattr(self, '_bridge_navigation_unhealthy', False)):
            # The velocity gate is holding zero. Do not count that time as a
            # failed turn or failed terminal settle.
            self.follower.phase_since = None
            return self.stop('navigation_unhealthy')
        gate = getattr(self, 'tour_gate', None)
        if self._mission_points is not None and gate is not None:
            hold = gate.hold(now)
            if hold:
                return self.stop(hold)
        if self._mission_waiting:
            return self.stop('waiting_path')
        if self.follower.goal is None or self.follower.route is None:
            return self.stop('waiting_path')
        if now-self._path_time > self.c['stale_plan_timeout']:
            return self.stop('stale_path')
        got = self.pose()
        if got is None:
            return self.stop('waiting_tf')
        if (self._velocity is None or not np.isfinite(self._velocity).all()
                or now-self._velocity_time > .6):
            return self.stop('waiting_odometry')
        blocked, cap, reason = self.guard_tripped()
        if blocked:
            return self.stop(reason)
        position, yaw = got
        if self.c.get('enforce_rail_clearance', False) and min(
                self.follower.rail_surplus(position, self.c.get('enforced_rail_indices')),
                board_clearance(position[:2], self._surveyed_boards, self.c['guard_half_width'])) < 0.:
            self.follower.phase, self.follower.fault_state = 'fault', 'board_clearance_violation'
            return self.stop('board_clearance_violation')
        end_distance = None
        command = None
        if self._mission_points is not None:
            if self._advance_mission(position, now, yaw):
                command = self._mission_station_command
                if command is None:
                    return self.stop('waypoint_dwell')
            if self._mission_reacquiring:
                cap = min(cap, self.c['terminal_correction_speed'])
            end_distance = self.follower.route.s[self._mission_ends[self._mission_index]]
        if command is None:
            command = self.follower.command(position, yaw, self._velocity, now,
                height_ok=self.height_ok(position), terrain=self.terrain_ahead(position, end_distance), speed_cap=cap,
                stationary=self.stationary.stable(now), end_distance=end_distance)
        if command.linear or command.angular:
            if command.state == 'aligning_goal_yaw':
                limit = min(self.c['max_angular'],self.c['terminal_max_angular'])
                if self.terrain_ahead(position,end_distance):
                    limit = min(limit,self.c['terrain_max_angular'])
                command = Command(0.,float(np.clip(command.angular,-limit,limit)),command.state)
            blocked, cap, reason = self.guard_tripped((command.linear, command.angular))
            if blocked:
                return self.stop(reason)
            if command.linear > cap:
                scale = cap/command.linear
                command = Command(cap, command.angular*scale, command.state)
        if command.linear or command.angular:
            self.stationary.reset()
        msg = Twist()
        msg.linear.x, msg.angular.z = float(command.linear), float(command.angular)
        _report_state(self, command.state)
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = Controller3D()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
