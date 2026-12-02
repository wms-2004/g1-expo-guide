#!/usr/bin/env python3
"""g1_nav3d 在线 3D 规划节点。

职责(替代原 g1_nav 里的 map_server + planner_server + bt_navigator 这一层):
  * 载入 PCD 生成的 3D 体素地图 (map.npz/.yaml)
  * 用 TF(map -> nav_base) 拿机器人位姿, 用现有定位(FAST-LIO + 双重 ICP)的结果, 不改定位
  * 用 /cloud_registered 叠一层动态障碍(局部体素, 带 TTL)
  * 收到 /goal_pose 后生成完整路径；前方被挡时局部绕行并接回剩余路径
速度指令由 controller_node 出, 再走原有 velocity_smoother -> velocity_gate -> /cmd_vel。
"""
from __future__ import annotations

from copy import deepcopy
import json
import os
from threading import Lock
import time

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Point, PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Path, OccupancyGrid
from rclpy.node import Node
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from scipy.spatial.transform import Rotation
from std_msgs.msg import Bool, ColorRGBA, Empty, String
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from .params import load_config
from .exhibit_geometry import board_blocked_mask, goal_approach
from .planner3d import path_clearance, plan_path
from .voxelmap import VoxelMap
from .traversal import GroundReference
from .path_tracking import Route, goal_arrival_config
from .surveyed_route import enter_surveyed_route
from .local_replan import inflate_dynamic, low_obstacle_mask, repair_route, route_hits
from .mission_route import assemble_mission_route
from .heading_alignment import mission_yaws


def _token(stamp):
    return stamp.sec*1000000000+stamp.nanosec


class Planner3D(Node):
    def __init__(self):
        super().__init__('nav3d_planner')
        self.declare_parameter('config_file', '')
        self.declare_parameter('map_file', '')
        self.declare_parameter('dynamic_obstacles', True)
        self.declare_parameter('mission_file', '')        # 任务约束 YAML(必经点 + 禁行区)
        self.declare_parameter('replan_period', 0.0)      # 0 = 用配置文件里的值
        self.declare_parameter('surface_mesh', False)     # 默认显示真实占据体素, 网格仅为可选预览
        self.declare_parameter('display_voxel_size', 0.2) # 只影响预览, 规划地图仍为原分辨率
        self.declare_parameter('display_style', 'squares') # 软件渲染时避免数十万实体方块
        self.declare_parameter('initial_sensor_height', 0.) # 0: 从既有找平平移估算, 可按实测值覆盖
        self.declare_parameter('initial_body_roll', float(np.pi))
        self.declare_parameter('initial_body_pitch', 0.)
        self.declare_parameter('mesh_stride', 4)          # 网格抽稀: 每 N 格取一个顶点
        self.declare_parameter('mesh_window', 8.0)        # 中精度网格的半边长 m
        self.declare_parameter('mesh_window_fine', 1.0)   # 高精度(0.05 m)网格的半边长 m
        self.declare_parameter('mesh_band', 1.6)          # 只画"每列最低占据之上这么多米"的面
        # ↑ 室内有天花板时靠它挡掉, 不然 RViz 会把天花板画成地面
        cfg_path = self.get_parameter('config_file').value or None
        if cfg_path and cfg_path.startswith('package://g1_nav3d'):
            cfg_path = cfg_path.replace('package://g1_nav3d', self._share())
        self.cfg = load_config(cfg_path)
        self.robot = self.cfg['robot_model']
        self.cost = self.cfg['cost_model']
        self.tp = self.cfg['topics']
        map_file = self.get_parameter('map_file').value
        if not map_file:
            raise RuntimeError('必须给 map_file 参数(3D 体素图 .yaml/.npz)')
        self.vmap = VoxelMap.load(map_file)
        self.ground_rule = None if self.vmap.ground_height is None else GroundReference(
            self.vmap.ground_height, self.vmap.origin, self.vmap.res, self.vmap.frame_id)
        self.goal_rotation = None
        self.get_logger().info(f'载入 3D 体素图 {self.vmap}')
        self.get_logger().info(f'机器人模型: {self.robot}')
        self.get_logger().info(f'坐标/话题: map={self.tp["map_frame"]} base={self.tp["base_frame"]} '
                               f'goal={self.tp["goal_topic"]} plan={self.tp["plan_topic"]}')
        self.get_logger().info(f'点云预览范围: {self.vmap.bounds[0].round(2)} ~ '
                               f'{self.vmap.bounds[1].round(2)}')
        # 建图时找平过的话: 图在"找平坐标系", 而定位 TF 在原 map 系 -> 规划换过去, 发布换回来
        self.level = np.array(self.vmap.meta['level_transform'], float) \
            if 'level_transform' in self.vmap.meta else None
        if self.level is not None:
            from .terrain import validate_level_transform
            from scipy.spatial.transform import Rotation
            from geometry_msgs.msg import TransformStamped
            from tf2_ros import StaticTransformBroadcaster
            self.level = validate_level_transform(self.level)
            inverse = np.linalg.inv(self.level)
            transform = TransformStamped()
            transform.header.frame_id = self.tp['map_frame']
            transform.header.stamp = self.get_clock().now().to_msg()
            transform.child_frame_id = self.tp['map_frame']+'_level'
            transform.transform.translation.x,transform.transform.translation.y,transform.transform.translation.z = map(float,inverse[:3,3])
            q = Rotation.from_matrix(inverse[:3,:3]).as_quat()
            transform.transform.rotation.x,transform.transform.rotation.y,transform.transform.rotation.z,transform.transform.rotation.w = map(float,q)
            self.level_tf = StaticTransformBroadcaster(self)
            self.level_tf.sendTransform(transform)
            li = self.vmap.meta.get('level_info', {})
            self.get_logger().info(f'地图已找平(原图地面倾斜 {li.get("tilt_deg", 0):.2f}°); '
                                   f'规划在找平系, 话题仍在 {self.tp["map_frame"]}')
        self.plan_frames = np.array([[0.0, 0.0, 0.0]])
        self.goal = None
        self.goal_stamp = None
        self._route = None
        self._route_waiting = False
        self._route_message = None
        self._request_epoch = -1
        self._mission_goals = self._mission_ends = None
        self._mission_previous_route = None
        self._mission_index = 0
        self._mission_message = None
        self.zones = []                                   # (mode, center, size), mode ∈ block/free
        self.boards = []
        self.route_references = []
        self._zone_ver = -1
        self._zone_masks = (None, None)
        self._last_mesh_xy = None
        self._static_cache = None            # 静态图画好后缓存, 定期重发
        self._static_t = 0.0
        self.markers = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        # 动态障碍: 用 numpy 数组存(体素索引 + 时间戳), 避免逐点写 dict 的 Python 循环
        self.dyn_idx = np.zeros((0, 3), np.int64)
        self.dyn_t = np.zeros((0,))
        self.dyn_ttl = float(self.cfg['planner'].get('dynamic_obstacle_ttl', 3.0))
        self._blocked_since = None
        self._replan_heartbeat = None
        self._heartbeat_lock = Lock()
        self._depth_points = np.empty((0, 3))
        self._depth_stamp = -float('inf')
        qos_latch = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                               reliability=QoSReliabilityPolicy.RELIABLE)
        # 同一话题订两遍(volatile + 锁存): 工具/编辑器用锁存发, `ros2 topic pub` 默认发 volatile,
        # 只订其中一种都会有一边收不到 —— 这一条是被 test_ros_pipeline 抓出来的。
        qos_vol = QoSProfile(depth=8, durability=QoSDurabilityPolicy.VOLATILE,
                             reliability=QoSReliabilityPolicy.RELIABLE)
        self.pub_path = self.create_publisher(Path, self.tp['plan_topic'], 1)
        self.pub_mission_plan = self.create_publisher(String, '/nav3d/mission_plan', 1)
        self.pub_mark = self.create_publisher(MarkerArray, self.tp['marker_topic'], qos_latch)
        self.pub_voxels = self.create_publisher(MarkerArray,'/nav3d/map_voxels',qos_latch)
        self.pub_ground = self.create_publisher(MarkerArray,'/nav3d/ground',qos_latch)
        self.pub_map2d = self.create_publisher(OccupancyGrid,'/terrain/map',qos_latch)
        self.pub_initial = self.create_publisher(PoseWithCovarianceStamped,'/initialpose_3d',10)
        self.pub_initial_preview = self.create_publisher(PoseWithCovarianceStamped,'/nav3d/initialpose_preview',qos_latch)
        self.create_subscription(PoseWithCovarianceStamped,'/nav3d/initialpose',self.on_initialpose,10)
        self._terrain_messages = None
        # Confirmed goal keeps the original request token.
        self.pub_goal = self.create_publisher(PoseStamped, '/nav3d/goal', qos_latch)
        self.create_subscription(PoseStamped, self.tp['goal_topic'], self.on_goal, 1)
        self.create_subscription(Path, '/nav3d/mission', self.on_mission, 10)
        self.create_subscription(String, '/nav3d/waypoint_passed', self.on_waypoint_passed, 10)
        self.create_subscription(PoseStamped, '/nav3d/goal_reached', self.on_goal_reached, 10)
        self.create_subscription(Empty, '/nav3d/cancel', self.on_cancel, 10)
        # 任务约束: 必经点(nav_msgs/Path, 每个 pose 一个必经点) + 人工禁行/挖空区(MarkerArray CUBE)
        for qos in (qos_vol, qos_latch):

            self.create_subscription(MarkerArray, '/nav3d/blocked_zones', self.on_zones, qos)
            self.create_subscription(MarkerArray, '/nav3d/free_zones', self.on_free_zones, qos)
        # 控制器遇到不可跨越障碍时立即请求重算, 不必等待周期定时器。
        self.create_subscription(Bool, '/nav3d/replan_request', self.on_replan_request, 1)
        mission_file = self.get_parameter('mission_file').value
        if mission_file and os.path.isfile(os.path.expanduser(mission_file)):
            self.load_mission(mission_file)
        if self.get_parameter('dynamic_obstacles').value:
            self.create_subscription(PointCloud2, self.tp['local_cloud_topic'], self.on_cloud,
                QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT))
            if self.tp.get('depth_obstacle_topic') and self.vmap.ground_height is not None:
                self.create_subscription(PointCloud2, self.tp['depth_obstacle_topic'], self.on_depth_cloud,
                    QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT))
        self.publish_static_markers()
        self.plan_frames_xyz = None
        period = float(self.get_parameter('replan_period').value) or \
            float(self.cfg['planner']['replan_period'])
        # Replanning is elapsed-time work. Wall-clock adjustments must not leave
        # a new waypoint waiting behind an old timer deadline.
        self._plan_timer = self.create_timer(period, self.tick,
            clock=Clock(clock_type=ClockType.STEADY_TIME))
        if float(self.cfg['planner'].get('dynamic_replan_delay', 0.)) > 0.:
            self._heartbeat_group = MutuallyExclusiveCallbackGroup()
            self.create_timer(.5, self.replan_heartbeat, callback_group=self._heartbeat_group,
                              clock=Clock(clock_type=ClockType.STEADY_TIME))
        self._plan_period = period
        self._last_plan_progress = time.monotonic()
        # 静态地图使用 transient-local QoS, 晚加入的 RViz 也能收到。
        # 只给随机器人移动更新的可选网格留定时器, 不再周期重发整张静态图。
        if bool(self.get_parameter('surface_mesh').value):
            self.create_timer(5.0, self.publish_static_markers)

    @staticmethod
    def _share():
        from ament_index_python.packages import get_package_share_directory
        return get_package_share_directory('g1_nav3d')

    # ---------- 输入 ----------
    def load_mission(self, path):
        """读任务约束 YAML: waypoints: [[x,y,z], ...], blocked_zones/free_zones:
        [{center: [x,y,z], size: [dx,dy,dz]}, ...]  (center/size 是世界坐标, map 系)"""
        path = os.path.expanduser(path).replace('package://g1_nav3d', self._share())
        cfg = yaml.safe_load(open(path)) or {}
        for mode, key in (('block', 'blocked_zones'), ('free', 'free_zones')):
            for z in cfg.get(key, []) or []:
                self.zones.append((mode, np.asarray(z['center'], float),
                                   np.asarray(z['size'], float)))
        for board in cfg.get('board_footprints', []):
            ends = np.asarray(board['endpoints'], dtype=float)
            projection = float(board.get('base_projection_m', .25))
            if (ends.shape != (2, 3) or not np.isfinite(ends).all()
                    or np.linalg.norm(ends[1, :2] - ends[0, :2]) < .2
                    or not np.isfinite(projection) or projection <= 0.):
                raise ValueError('展板约束需要两个实测地图端点及有效底座伸出量')
            self.boards.append((self.to_level(ends)[:, :2], projection))
        for reference in cfg.get('route_references', []):
            goal = np.asarray(reference['goal_xy'], float)
            samples = np.asarray(reference['path_xyz'], float)
            if (goal.shape != (2,) or samples.ndim != 2 or samples.shape[1:] != (3,)
                    or not 2 <= len(samples) <= 3500 or not np.isfinite(goal).all()
                    or not np.isfinite(samples).all()
                    or np.linalg.norm(samples[-1, :2]-goal) > .35):
                raise ValueError('圆弧路线需要有效的站点目标和路径采样')
            self.route_references.append((goal, self.to_level(samples)))
        self._zone_ver += 1
        self._route = self._route_message = None
        self.get_logger().info(f'任务约束 {os.path.basename(path)}: 禁行/挖空区 {len(self.zones)} 个; 航点由任务节点管理')

    def on_zones(self, msg: MarkerArray):
        self._on_zone_markers(msg, 'block')

    def on_free_zones(self, msg: MarkerArray):
        self._on_zone_markers(msg, 'free')

    def _on_zone_markers(self, msg, mode):
        """RViz/编辑节点发来的 CUBE 标记 = 一块禁行(或挖空)区域。"""
        self.zones = [(m, c, s) for m, c, s in self.zones if m != mode]
        for mk in msg.markers:
            if mk.type != Marker.CUBE or mk.action == Marker.DELETEALL:
                continue
            c = np.array([mk.pose.position.x, mk.pose.position.y, mk.pose.position.z])
            s = np.array([mk.scale.x, mk.scale.y, mk.scale.z])
            self.zones.append((mode, c, s))
        self._zone_ver += 1
        self.get_logger().info(f'{mode} 区更新: 共 {sum(1 for m, _, _ in self.zones if m == mode)} 块',
                               throttle_duration_sec=1.0)
        self._route = self._route_message = None

    def on_goal(self, msg: PoseStamped):
        token = _token(msg.header.stamp)
        if token <= getattr(self, '_request_epoch', -1):
            return False
        try:
            from scipy.spatial.transform import Rotation
            goal = self.point_in_map([msg.pose.position.x,msg.pose.position.y,msg.pose.position.z],
                                    msg.header.frame_id)
            q = msg.pose.orientation
            rotation = Rotation.from_quat([q.x,q.y,q.z,q.w])
            if msg.header.frame_id == self.tp['map_frame']+'_level' and self.level is not None:
                rotation = Rotation.from_matrix(self.level[:3,:3].T) * rotation
            elif msg.header.frame_id and msg.header.frame_id != self.tp['map_frame']:
                tr = self.tf_buffer.lookup_transform(self.tp['map_frame'],msg.header.frame_id,rclpy.time.Time())
                q = tr.transform.rotation
                rotation = Rotation.from_quat([q.x,q.y,q.z,q.w]) * rotation
            self.goal = goal
            self.goal_rotation = rotation.as_quat()
            self.goal_stamp = msg.header.stamp
            self._route = self._route_message = None
            self._route_waiting = False
            self._request_epoch = token
            self._mission_goals = self._mission_ends = None
            self._mission_previous_route = self._mission_message = None
            self._mission_index = 0
        except Exception as exc:
            self.get_logger().error(f'拒绝目标: 坐标变换失败 {exc}')
            return False
        self.get_logger().info(f'收到目标 {self.goal.round(2)} (frame={self.tp["map_frame"]})')
        timer = getattr(self, '_plan_timer', None)
        if timer is not None:
            self._last_plan_progress = time.monotonic()
            timer.reset()
        return True

    def on_mission(self, msg: Path):
        """One atomic request owns the complete ordered waypoint route."""
        if (msg.header.frame_id != self.tp['map_frame'] or _token(msg.header.stamp) <= 0
                or not 1 <= len(msg.poses) <= 500):
            return
        stations = np.array([[p.pose.position.x, p.pose.position.y, p.pose.position.z]
                             for p in msg.poses], dtype=float)
        if (not np.isfinite(stations).all() or any(
                p.header.frame_id not in ('', self.tp['map_frame']) for p in msg.poses)):
            return
        try:
            mission_yaws(msg.poses)
        except ValueError:
            return
        final = deepcopy(msg.poses[-1])
        final.header = deepcopy(msg.header)
        # The controller aligns each original mission quaternion. This planner
        # confirmation is spatial only; the bridge matches its position/token.
        q = final.pose.orientation
        q.x = q.y = q.z = 0.
        q.w = 1.
        if self.on_goal(final):
            self._mission_goals = stations
            self.get_logger().info(f'连续任务：{len(stations)} 个航点，共用一次路径事务')

    def on_waypoint_passed(self, msg: String):
        if self._mission_goals is None or self.goal_stamp is None:
            return
        try:
            data = json.loads(msg.data)
            token, index = data['stamp'], data['index']
            if (type(token) is not int or type(index) is not int
                    or token != _token(self.goal_stamp)
                    or not self._mission_index <= index < len(self._mission_goals)-1):
                return
        except (ValueError, TypeError, KeyError):
            return
        self._mission_index = index+1
        if self._route is not None and self._mission_ends is not None:
            self._route.progress = max(self._route.progress,
                float(self._route.s[self._mission_ends[index]]))

    def on_goal_reached(self, msg: PoseStamped):
        if (self.goal_stamp is None or msg.header.frame_id != self.tp['map_frame']
                or _token(msg.header.stamp) != _token(self.goal_stamp)):
            return
        self.goal = self.goal_stamp = self.goal_rotation = None
        self._route = self._route_message = None
        self._mission_goals = self._mission_ends = None
        self._mission_previous_route = self._mission_message = None
        self._mission_index = 0
        self._route_waiting = False

    def on_initialpose(self, msg: PoseWithCovarianceStamped):
        from scipy.spatial.transform import Rotation
        from .rviz_io import ground_seed
        try:
            point = msg.pose.pose.position
            q = msg.pose.pose.orientation
            rotation = Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix()
            frame = msg.header.frame_id or self.tp['map_frame']
            if frame == self.tp['map_frame']+'_level' and self.level is not None:
                p = np.array([point.x,point.y,point.z])
                covariance_rotation = self.level[:3,:3].T
            elif frame == self.tp['map_frame']:
                p = self.to_level([point.x,point.y,point.z])
                if self.level is not None:
                    rotation = self.level[:3,:3]@rotation
                covariance_rotation = np.eye(3)
            else:
                raise ValueError('Use the map/map_level fixed frame for initial pose')
            yaw = float(np.arctan2(rotation[1,0],rotation[0,0]))
            height = float(self.get_parameter('initial_sensor_height').value)
            if height <= 0:
                height = abs(float(self.level[2,3])) if self.level is not None else self.robot.body_height
            pose = ground_seed(self.vmap,p[:2],yaw,height,
                float(self.get_parameter('initial_body_roll').value),
                float(self.get_parameter('initial_body_pitch').value))
            out = PoseWithCovarianceStamped()
            out.header.frame_id = self.tp['map_frame']
            out.header.stamp = self.get_clock().now().to_msg()
            out.pose.pose.position.x,out.pose.pose.position.y,out.pose.pose.position.z = map(float,pose[:3,3])
            quat = Rotation.from_matrix(pose[:3,:3]).as_quat()
            out.pose.pose.orientation.x,out.pose.pose.orientation.y,out.pose.pose.orientation.z,out.pose.pose.orientation.w = map(float,quat)
            rotate = np.zeros((6,6));rotate[:3,:3]=rotate[3:,3:]=covariance_rotation
            out.pose.covariance = (rotate@np.array(msg.pose.covariance).reshape(6,6)@rotate.T).ravel().tolist()
            self.pub_initial.publish(out)
            self.pub_initial_preview.publish(out)
            self.get_logger().info(f'Estimate 已转到原 map: {pose[:3,3].round(3)}, IMU 离地高度 {height:.3f} m')
            if self.pub_initial.get_subscription_count()==0:
                self.get_logger().warning('定位节点尚未接收 /initialpose_3d; 请先启动定位')
        except (ValueError,IndexError) as exc:
            self.get_logger().error(f'拒绝 Estimate: {exc}')

    def point_in_map(self, point, frame_id):
        point = np.asarray(point,float)
        if not np.isfinite(point).all():
            raise ValueError('目标位置包含非有限数值')
        if not frame_id or frame_id == self.tp['map_frame']:
            return point
        if self.level is not None and frame_id == self.tp['map_frame']+'_level':
            return self.to_map(point)
        from scipy.spatial.transform import Rotation
        tr = self.tf_buffer.lookup_transform(self.tp['map_frame'],frame_id,rclpy.time.Time())
        q,t = tr.transform.rotation,tr.transform.translation
        return Rotation.from_quat([q.x,q.y,q.z,q.w]).apply(point)+[t.x,t.y,t.z]

    def on_replan_request(self, msg: Bool):
        if msg.data:
            self.get_logger().info('收到"立刻重规划"请求(控制器前方有障碍)',
                                   throttle_duration_sec=1.0)
            self.tick()

    # ---------- 任务约束 ----------
    def active_goal(self):
        return self.goal

    def on_cancel(self, msg):
        self._request_epoch = max(self._request_epoch, self.get_clock().now().nanoseconds)
        self.goal = None
        self.goal_stamp = None
        self.goal_rotation = None
        self._route = self._route_message = None
        self._route_waiting = False
        self._mission_goals = self._mission_ends = None
        self._mission_previous_route = self._mission_message = None
        self._mission_index = 0
        empty = Path()
        empty.header.frame_id = self.tp['map_frame']
        empty.header.stamp = self.get_clock().now().to_msg()
        self.pub_path.publish(empty)

    def _build_zone_masks(self):
        """把禁行/挖空区光栅化成整图 bool 层(只在区域变化时重算)。"""
        if self._zone_ver == getattr(self, '_zone_built_ver', None):
            return self._zone_masks
        shape = self.vmap.shape
        block = np.zeros(shape, bool)
        free = np.zeros(shape, bool)
        for mode, c, s in self.zones:
            tgt = block if mode == 'block' else free
            lo = c - s / 2.0
            hi = c + s / 2.0
            corners = np.array([[x, y, z] for x in (lo[0], hi[0])
                                for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
            lv = self.to_level(corners)                  # 地图找平过就换算到规划系
            i0 = np.floor((lv.min(0) - self.vmap.origin) / self.vmap.res).astype(int)
            i1 = np.ceil((lv.max(0) - self.vmap.origin) / self.vmap.res).astype(int) + 1
            i0 = np.clip(i0, 0, shape)
            i1 = np.clip(i1, 0, shape)
            if np.any(i1 <= i0):
                continue
            tgt[i0[0]:i1[0], i0[1]:i1[1], i0[2]:i1[2]] = True
        if getattr(self, 'boards', ()):
            block |= board_blocked_mask(
                self.vmap, self.boards, self.robot.footprint_radius + self.robot.safety_margin)
        self._zone_masks = (block if block.any() else None, free if free.any() else None)
        self._zone_built_ver = self._zone_ver
        return self._zone_masks

    def on_cloud(self, msg: PointCloud2):
        try:
            tr = self.tf_buffer.lookup_transform(
                self.tp['map_frame'], msg.header.frame_id or self.tp['local_cloud_frame'],
                rclpy.time.Time())
        except Exception:
            return
        t = tr.transform.translation
        q = tr.transform.rotation
        pts = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        if len(pts) == 0:
            return
        m = _quat_mat(q.x, q.y, q.z, q.w)
        world = pts @ m[:3, :3].T + np.array([t.x, t.y, t.z])
        world = self.to_level(world)
        idx = self.vmap.world_to_idx(world)
        ok = np.all((idx >= 0) & (idx < np.asarray(self.vmap.shape)), axis=1)
        now = time.monotonic()
        if ok.any():
            self.dyn_idx = np.vstack([self.dyn_idx, idx[ok]])
            self.dyn_t = np.concatenate([self.dyn_t, np.full(int(ok.sum()), now)])
        # 过期 + 去重(同一个体素只留最新时间戳)
        keep = (now - self.dyn_t) < self.dyn_ttl
        self.dyn_idx, self.dyn_t = self.dyn_idx[keep], self.dyn_t[keep]
        if len(self.dyn_idx):
            shape = self.vmap.shape
            key = (self.dyn_idx[:, 0] * shape[1] + self.dyn_idx[:, 1]) * shape[2] + self.dyn_idx[:, 2]
            order = np.lexsort((self.dyn_t, key))          # 先按体素, 再按时间 -> 每个体素最后一条最新
            key, order = key[order], order
            last = np.ones(len(key), bool)
            last[:-1] = key[1:] != key[:-1]
            self.dyn_idx, self.dyn_t = self.dyn_idx[order][last], self.dyn_t[order][last]

    def on_depth_cloud(self, msg):
        if msg.header.frame_id != self.tp['map_frame']:
            return
        try:
            points = point_cloud2.read_points_numpy(
                msg, field_names=('x', 'y', 'z'), skip_nans=True).reshape(-1, 3)
        except (ValueError, TypeError, AssertionError):
            return
        self._depth_points = self.to_level(points)
        self._depth_stamp = _token(msg.header.stamp) * 1e-9

    # ---------- 规划 ----------
    def robot_pose(self):
        try:
            tr = self.tf_buffer.lookup_transform(self.tp['map_frame'], self.tp['base_frame'],
                                                 rclpy.time.Time())
        except Exception as e:
            self.get_logger().warn(f'等 TF {self.tp["map_frame"]}->{self.tp["base_frame"]}: {e}',
                                   throttle_duration_sec=5.0)
            return None
        t = tr.transform.translation
        return np.array([t.x, t.y, t.z])

    def to_level(self, p):
        p = np.asarray(p, float)
        return p if self.level is None else p @ self.level[:3, :3].T + self.level[:3, 3]

    def to_map(self, p):
        p = np.asarray(p, float)
        return p if self.level is None else (p - self.level[:3, 3]) @ self.level[:3, :3]

    def ground_z(self, xy, z_hint):
        """把位姿的 z 吸附到"脚下那块地面": 取该列里**最靠近 z_hint 的那段占据的顶面**。

        为什么必须做: 规划前要按起终点裁 ROI(竖直方向只留"脚下支撑+头上净空"), 如果定位给的 z
        偏高(或这列头顶正好有货架), ROI 会把真正能走的地面那层切掉, 报"起点附近没有可通行体素",
        机器人就永远停着(真图闭环实测死锁 380 s)。
        没有占据的列就照原样返回, 不猜。
        """
        i, j = self.vmap.world_to_idx([xy[0], xy[1], z_hint])[:2]
        if not (0 <= i < self.vmap.shape[0] and 0 <= j < self.vmap.shape[1]):
            return float(z_hint)
        if self.vmap.ground_height is not None:
            ground = float(self.vmap.ground_height[i,j])
            # Unknown remains unknown; the planning layer will reject it.
            return ground if np.isfinite(ground) else float(z_hint)
        col = self.vmap.grid[i, j] > 0
        if not col.any():
            return float(z_hint)
        runs, k = [], 0
        nz = len(col)
        while k < nz:
            if col[k]:
                k0 = k
                while k < nz and col[k]:
                    k += 1
                runs.append((k0, k))
            else:
                k += 1
        tops = [self.vmap.origin[2] + k1 * self.vmap.res for _, k1 in runs]
        return float(min(tops, key=lambda t: abs(t - float(z_hint))))

    def recover_replan_schedule(self):
        """Recover an idle executor/timer without interrupting a running plan."""
        now = time.monotonic()
        if (self.goal is not None
                and now-self._last_plan_progress > max(6., 3.*self._plan_period)
                and self.default_callback_group.can_execute(self._plan_timer)):
            self._last_plan_progress = now
            self._plan_timer.reset()
            self.get_logger().warning('规划调度长时间未执行，已重新唤醒；等待新路径期间保持停车')

    def publish_route(self, pose_map, *, changed=False):
        if self._route_message is None or changed:
            msg = Path()
            msg.header.frame_id = self.tp['map_frame']
            # Bind route and all its heartbeats to exactly one Goal transaction.
            msg.header.stamp = self.goal_stamp
            for point in self.to_map(self._route.points):
                ps = PoseStamped()
                ps.header = msg.header
                ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = map(float, point)
                ps.pose.orientation.w = 1.
                msg.poses.append(ps)
            self._route_message = msg
            if self._mission_goals is not None:
                self._mission_message = String(data=json.dumps(dict(
                    stamp=_token(self.goal_stamp), frame=self.tp['map_frame'],
                    points=self.to_map(self._route.points).tolist(), ends=self._mission_ends)))
            self.pub_mark.publish(self._markers(self.to_map(self._route.points), pose_map, self.goal))
        goal = PoseStamped()
        goal.header.frame_id = self.tp['map_frame']
        goal.header.stamp = self.goal_stamp
        goal.pose.position.x, goal.pose.position.y, goal.pose.position.z = map(float, self.goal)
        if self.goal_rotation is not None:
            goal.pose.orientation.x, goal.pose.orientation.y, goal.pose.orientation.z, goal.pose.orientation.w = map(float, self.goal_rotation)
        self.pub_goal.publish(goal)
        self.pub_path.publish(self._route_message)
        if self._mission_goals is not None:
            self.pub_mission_plan.publish(self._mission_message)

    def wait_for_route(self, pose_map, info):
        empty = Path()
        empty.header.frame_id = self.tp['map_frame']
        empty.header.stamp = self.goal_stamp
        self.pub_path.publish(empty)
        if self._mission_goals is not None:
            self.pub_mission_plan.publish(String(data=json.dumps(dict(
                stamp=_token(self.goal_stamp), frame=self.tp['map_frame'], points=[], ends=[]))))
        self.pub_mark.publish(self._markers(None, pose_map, self.goal))
        self._route_waiting = True
        self.get_logger().warn(f'等待可通行路径: {info}', throttle_duration_sec=3.)

    def replan_heartbeat(self):
        with self._heartbeat_lock:
            if self._replan_heartbeat is None:
                return
            path, mission, deadline = self._replan_heartbeat
            if time.monotonic() < deadline:
                self.pub_path.publish(path)
                if mission is not None:
                    self.pub_mission_plan.publish(mission)

    def build_mission_route(self, pose, blocked, free):
        stations = self.to_level(self._mission_goals).copy()
        for station in stations:
            station[2] = self.ground_z(station[:2], station[2])
        config = self.cfg['planner']

        def plan_leg(start, goal):
            reference = self.surveyed_goal_path(start, goal, blocked, free)
            if reference is not None:
                return reference
            return plan_path(self.vmap, start, goal, self.robot, self.cost,
                extra_preblocked=blocked, extra_free=free,
                region_margin=tuple(config['region_margin']), max_nodes=config['max_nodes'])

        previous = self._route if self._route is not None else self._mission_previous_route
        route, ends, info = assemble_mission_route(stations, self._mission_index, pose, plan_leg,
            previous_route=previous, previous_ends=self._mission_ends,
            tolerance=self.cfg['controller']['goal_tolerance'],
            join_tolerance=max(.2, 2*self.vmap.res),
            height_tolerance=self.cfg['controller']['goal_height_tolerance'])
        if route is not None:
            self._route, self._mission_ends = route, ends
            self._mission_previous_route = route
            self._route_waiting = False
        return route, info

    def plan_goal_path(self, pose, goal, blocked, free):
        reference = self.surveyed_goal_path(pose, goal, blocked, free)
        if reference is not None:
            return reference
        config = self.cfg['planner']
        options = dict(extra_preblocked=blocked, extra_free=free,
                       region_margin=tuple(config['region_margin']), max_nodes=config['max_nodes'])
        length = float(config.get('straight_approach_m', 0.))
        heading = None
        if length > 0. and self.goal_rotation is not None:
            heading = Rotation.from_quat(self.goal_rotation).apply([1., 0., 0.])
            if self.level is not None:
                heading = self.level[:3, :3] @ heading
        return goal_approach(self.vmap, pose, goal, self.robot, self.cost, options, heading, length)

    def surveyed_goal_path(self, pose, goal, blocked, free):
        for xy, reference in getattr(self, 'route_references', ()):
            if np.linalg.norm(self.to_map(goal)[:2]-xy) > .02:
                continue
            if np.linalg.norm(pose[:2]-goal[:2]) < .45 and np.linalg.norm(
                    pose[:2]-reference[0, :2]) > .85:
                return None  # At S, the first goal shares the closing coordinates.
            path = enter_surveyed_route(self.vmap, pose, reference, self.robot, self.cost, blocked, free)
            if path is None:
                return None, {'reason': '现场起点或圆弧通道不可通行，等待重新确认'}
            return path, {'route': 'surveyed_arc'}
        return None

    def tick(self):
        self._last_plan_progress = time.monotonic()
        if self.goal is None:
            return
        pose_map = self.robot_pose()
        if pose_map is None:
            return
        pose = self.to_level(pose_map).copy()
        pose[2] = self.ground_z(pose[:2], pose[2])
        zone_block, free = self._build_zone_masks()
        blocked = self._dynamic_mask(pose)
        depth_stamp = getattr(self, '_depth_stamp', -float('inf'))
        if (np.isfinite(depth_stamp) and -.05 <= self.get_clock().now().nanoseconds * 1e-9 - depth_stamp <= .65
                and len(self._depth_points)):
            depth = low_obstacle_mask(
                self.vmap, self._depth_points, self.robot.footprint_radius + self.robot.safety_margin)
            blocked = depth if blocked is None else blocked | depth
        if zone_block is not None:
            blocked = zone_block if blocked is None else blocked | zone_block
        config = self.cfg['planner']
        changed = False
        try:
            if self._route is None:
                started = time.monotonic()
                if self._mission_goals is not None:
                    # Zone edits can invalidate a previously published route.
                    # Clear its live authorization before doing several searches.
                    self.wait_for_route(pose_map, '正在规划连续任务的全部剩余航点')
                    route, info = self.build_mission_route(pose, blocked, free)
                    if route is None:
                        return self.wait_for_route(pose_map, info)
                else:
                    goal = self.to_level(self.goal).copy()
                    goal[2] = self.ground_z(goal[:2], goal[2])
                    path, info = self.plan_goal_path(pose, goal, blocked, free)
                    if path is None:
                        return self.wait_for_route(pose_map, info)
                    arrival = goal_arrival_config(self.cfg['controller'], self.goal[:2],
                                                  position_only=self.goal_rotation is None)
                    if np.linalg.norm(path[-1, :2]-goal[:2]) > arrival['goal_tolerance']:
                        return self.wait_for_route(pose_map, '目标吸附过远，请把 Goal 放在可通行地面上')
                    self._route = Route(path)
                changed = True
                self.get_logger().info(f'完整路径 {self._route.length:.2f} m / {len(self._route.points)} 点，'
                                       f'耗时 {time.monotonic()-started:.2f} s')
            horizon = config['local_horizon']
            if self._mission_goals is not None:
                # Future legs may cross this location. Until the current station
                # is actually passed, neither projection nor repair can skip it.
                limit = float(self._route.s[self._mission_ends[self._mission_index]])
                self._route.project(pose[:2], search=max(3., self._plan_period*2.), end=limit)
                horizon = max(0., min(horizon, limit-self._route.progress))
            else:
                self._route.project(pose[:2], search=max(3., self._plan_period*2.))
            hits = route_hits(self._route, self.vmap, blocked, horizon)
            if len(hits):
                # Only transient observations may retain the live plan for the
                # controller's swept-path guard while waiting for a pedestrian.
                delay = float(config.get('dynamic_replan_delay', 0.))
                dynamic = delay > 0 and not len(route_hits(self._route, self.vmap, zone_block, horizon))
                keep_alive = dynamic and not self._route_waiting
                if keep_alive:
                    now = time.monotonic()
                    key = (_token(self.goal_stamp), self._mission_index)
                    if self._blocked_since is None or self._blocked_since[0] != key:
                        self._blocked_since = (key, now)
                    self.publish_route(pose_map, changed=changed)
                    if now-self._blocked_since[1] < delay:
                        return
                    with self._heartbeat_lock:
                        self._replan_heartbeat = (self._route_message, self._mission_message, now+2.)
                else:
                    self.wait_for_route(pose_map, '前方路径被挡，正在局部重规划')
                try:
                    if self._mission_goals is not None:
                        route, info = self.build_mission_route(pose, blocked, free)
                    else:
                        path, info = repair_route(self._route, self.vmap, pose, blocked, free,
                                                  self.robot, self.cost, config)
                        route = Route(path) if path is not None else None
                finally:
                    if keep_alive:
                        with self._heartbeat_lock:
                            self._replan_heartbeat = None
                if route is None:
                    return self.wait_for_route(pose_map, info)
                self._route = route
                self.get_logger().info('局部绕行完成，保留原任务目标')
                changed = True
            elif self._route_waiting:
                # If a person leaves, resume from HERE rather than the old start.
                if self._mission_goals is not None:
                    route, info = self.build_mission_route(pose, blocked, free)
                    if route is None:
                        return self.wait_for_route(pose_map, info)
                else:
                    self._route = Route(self._route.remainder())
                changed = True
            if not len(hits) or changed:
                self._blocked_since = None
        except (ValueError, MemoryError) as exc:
            return self.wait_for_route(pose_map, str(exc))
        self._route_waiting = False
        self.publish_route(pose_map, changed=changed)

    def _dynamic_mask(self, pose):
        if len(self.dyn_idx) == 0:
            return None
        now = time.monotonic()
        if len(self.dyn_t):
            valid = now-self.dyn_t < self.dyn_ttl
            self.dyn_idx, self.dyn_t = self.dyn_idx[valid], self.dyn_t[valid]
        if not len(self.dyn_idx):
            return None
        idx = self.dyn_idx
        world = self.vmap.idx_to_world(idx)
        keep = np.linalg.norm(world[:, :2]-pose[:2], axis=1) < 15.
        limit = float(self.cfg['controller']['traversal_height'])
        if self.ground_rule is not None and limit > 0:
            # Only local protrusion height is dynamic. The static planning graph
            # checks each stair rise, without accumulating the entire flight.
            keep &= self.ground_rule.blocking(world, limit)
        if not keep.any():
            return None
        return inflate_dynamic(idx[keep], self.vmap.shape, self.vmap.res, self.robot)

    # ---------- 可视化 ----------
    def publish_static_markers(self):
        """发锁存的显示层；内部规划地图不做抽稀。"""
        self.publish_terrain_layers()
        if bool(self.get_parameter('surface_mesh').value):
            pose = self.robot_pose()
            if pose is not None and self._last_mesh_xy is not None and \
                    float(np.hypot(*(pose[:2] - self._last_mesh_xy))) < 1.0:
                if self._static_cache is not None and time.time() - self._static_t > 9.0:
                    self.pub_mark.publish(self._static_cache)
                    self._static_t = time.time()
                return
            if pose is not None:
                self._last_mesh_xy = pose[:2].copy()
            self._publish_surface_mesh()
            return
        if self._static_cache is not None:
            return
        from .display import surface_voxels
        pts,size = surface_voxels(self.vmap,float(self.get_parameter('display_voxel_size').value))
        m = Marker()
        m.header.frame_id = self.tp['map_frame']+'_level' if self.level is not None else self.tp['map_frame']
        m.ns = 'nav3d_map'
        m.id = 0
        style = str(self.get_parameter('display_style').value)
        if style not in ('squares','cubes'):
            raise ValueError('display_style must be squares or cubes')
        m.type = Marker.POINTS if style == 'squares' else Marker.CUBE_LIST
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = size*0.92
        m.color = ColorRGBA(r=0.85, g=0.85, b=0.9, a=1.)
        m.points = [Point(x=float(x), y=float(y), z=float(z)) for x, y, z in pts]
        # 按高度着色(低=蓝 → 高=红), 否则 200 m 赛场在俯视里就是一条灰带, 看不出障碍
        zs = pts[:, 2]
        lo, hi = np.percentile(zs,[2,99.5]) if len(zs) else (0.,1.)
        t = np.clip((zs - lo) / max(1e-6, hi - lo), 0, 1)
        for k in range(len(pts)):
            m.colors.append(ColorRGBA(r=float(0.15 + 0.85 * t[k]), g=float(0.35 * (1 - abs(2 * t[k] - 1))),
                                      b=float(0.9 * (1 - t[k])), a=1.))
        arr = MarkerArray()
        arr.markers.append(m)
        self._static_cache, self._static_t = arr, time.time()
        self.pub_voxels.publish(arr)
        self.get_logger().info(f'静态显示 {len(pts)} 个表面格点 ({size:.2f} m, {style}); '
                               f'规划仍使用 {self.vmap.res:.2f} m 完整地图')

    def publish_terrain_layers(self):
        if self.vmap.ground_height is None:
            return
        if self._terrain_messages is None:
            from .terrain import project_terrain
            grid,_ = project_terrain(self.vmap)
            frame = self.tp['map_frame']+'_level' if self.level is not None else self.tp['map_frame']
            msg = OccupancyGrid()
            msg.header.frame_id = frame
            msg.info.resolution = self.vmap.res
            msg.info.width,msg.info.height = grid.shape[1],grid.shape[0]
            msg.info.origin.position.x,msg.info.origin.position.y = map(float,self.vmap.origin[:2])
            msg.info.origin.orientation.w = 1.
            data = np.full(grid.shape,-1,np.int8);data[grid==254]=0;data[grid==0]=100
            msg.data = data.ravel().tolist()
            from .display import ground_points
            pts,size = ground_points(self.vmap,float(self.get_parameter('display_voxel_size').value))
            mk = Marker();mk.header.frame_id=frame;mk.ns='nav3d_ground';mk.id=0
            mk.type=Marker.POINTS;mk.action=Marker.ADD;mk.pose.orientation.w=1.
            mk.scale.x=mk.scale.y=size*.92;mk.scale.z=.02
            mk.color=ColorRGBA(r=.05,g=.7,b=.95,a=1.)
            mk.points=[Point(x=float(x),y=float(y),z=float(h)) for x,y,h in pts]
            self._terrain_messages=(msg,MarkerArray(markers=[mk]))
        msg,markers=self._terrain_messages
        if not getattr(self,'_terrain_published',False):
            msg.header.stamp=self.get_clock().now().to_msg()
            self.pub_map2d.publish(msg);self.pub_ground.publish(markers)
            self._terrain_published = True

    def _publish_surface_mesh(self):
        """逐列取最高占据面 -> 三角带网格, 看起来是实心地形(和 matplotlib 的实体图一致)。"""
        # 台阶踏面 0.3 m / 高 0.15 m, 抽稀到 0.1 m 以上就会把台阶抹成斜坡,
        # 所以分两级: 机器人附近高精度(默认 0.1 m) + 整图粗网格给全局上下文。
        max_vertices = 60000
        window = float(self.get_parameter('mesh_window').value)
        window_fine = float(self.get_parameter('mesh_window_fine').value)
        occ = self.vmap.grid > 0
        nx, ny, nz = occ.shape
        has = occ.any(axis=2)
        # 只取"每列最低占据之上 <= mesh_band"里的最高面: 室内图有天花板时, 直接取全列最高
        # 会把天花板画成地面(踩过), 于是 RViz 看上去像一片红色的山。
        k_low = np.argmax(occ, axis=2)
        band = max(2, int(round(float(self.get_parameter('mesh_band').value) / self.vmap.res)))
        zz = np.arange(nz)[None, None, :]
        win = occ & (zz <= (k_low + band)[:, :, None])
        top = nz - 1 - np.argmax(win[:, :, ::-1], axis=2)
        res = self.vmap.res
        x = self.vmap.origin[0] + (np.arange(nx) + 0.5) * res
        y = self.vmap.origin[1] + (np.arange(ny) + 0.5) * res
        z = self.vmap.origin[2] + (top + 1) * res
        pose = self.robot_pose()
        center = float(pose[0]) if pose is not None else float((x[0] + x[-1]) / 2)
        lo, hi = np.percentile(z[has], [2, 99.5])
        arr = MarkerArray()
        for mid, (lo_i, hi_i, stride) in enumerate(
                self._mesh_spans(nx, ny, center, window, window_fine, res, max_vertices)):
            grid = self._make_mesh(x, y, z, has, lo_i, hi_i, stride, lo, hi)
            if grid is None:
                continue
            marker = Marker()
            marker.header.frame_id = self.tp['map_frame']
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = 'nav3d_surface'
            marker.id = mid
            marker.type = Marker.TRIANGLE_LIST
            marker.action = Marker.ADD
            marker.pose.orientation.w = 1.0
            marker.scale.x = marker.scale.y = marker.scale.z = 1.0
            marker.points, marker.colors = grid
            arr.markers.append(marker)
        stale = Marker()
        stale.header.frame_id = self.tp['map_frame']
        stale.ns = 'nav3d_map'
        stale.action = Marker.DELETEALL
        arr.markers.append(stale)
        self._static_cache, self._static_t = arr, time.time()
        self.pub_mark.publish(arr)

    @staticmethod
    def _mesh_spans(nx, ny, center, window, window_fine, res, max_vertices):
        """返回 [(i0, i1, stride)]: 近处高精度 → 中精度 → 整图粗网格。

        stride 按"顶点数 ≤ max_vertices"自动定, 保证单个 Marker 不被 RViz 丢掉。
        """
        def stride_for(n):
            return max(1, int(np.ceil(np.sqrt(max(1, n) * ny * 6.0 / max_vertices))))

        out = []
        c = int(center / res)
        for win in (window_fine, window):
            if win <= 0:
                continue
            half = int(win / res)
            i0, i1 = max(1, c - half), min(nx - 1, c + half)
            out.append((i0, i1, stride_for(i1 - i0)))
        out.append((1, nx - 1, stride_for(nx - 2)))
        return out

    def _make_mesh(self, x, y, z, has, i0, i1, stride, lo, hi):
        ny = has.shape[1]
        ii = np.arange(i0, max(i0 + 1, i1 - stride + 1), stride)   # 保证 i+stride 不越界
        jj = np.arange(0, max(1, ny - stride), stride)
        if len(ii) < 2 or len(jj) < 2:
            return None
        I, J = np.meshgrid(ii, jj, indexing='ij')
        ok = has[I, J] & has[I + stride, J] & has[I, J + stride] & has[I + stride, J + stride]
        I, J = I[ok], J[ok]
        if len(I) == 0:
            return None
        di = np.tile((0, stride, stride, 0, stride, 0), len(I))
        dj = np.tile((0, 0, stride, 0, stride, stride), len(I))
        pi, pj = np.repeat(I, 6) + di, np.repeat(J, 6) + dj
        px, py, pz = x[pi], y[pj], z[pi, pj]
        t = np.clip((pz - lo) / max(1e-6, hi - lo), 0, 1)
        pts = [Point(x=float(a), y=float(b), z=float(c)) for a, b, c in zip(px, py, pz)]
        cols = [ColorRGBA(r=float(0.15 + 0.85 * k), g=float(0.45 * (1 - abs(2 * k - 1))),
                          b=float(0.9 * (1 - k)), a=1.0) for k in t]
        return pts, cols

    def _markers(self, path, pose, goal=None):
        """只发会变的: 路径 + 起终点(静态体素图由 publish_static_markers 发一次)。"""
        arr = MarkerArray()
        base = Marker()
        base.header.frame_id = self.tp['map_frame']
        base.header.stamp = self.get_clock().now().to_msg()
        base.ns = 'nav3d_path'
        base.id = 1
        line = Marker()
        line.header = base.header
        line.ns = 'nav3d_path'
        line.id = 1
        line.type = Marker.LINE_STRIP
        line.action = Marker.ADD if path is not None else Marker.DELETE
        line.scale.x = 0.06
        line.color = ColorRGBA(r=0.1, g=0.35, b=1.0, a=1.0)
        if path is not None:
            line.points = [Point(x=float(x), y=float(y), z=float(z)) for x, y, z in path]
        arr.markers.append(line)
        endp = [(pose, (0.1, 0.9, 0.1, 1.0))]
        gp = self.active_goal() if goal is None else goal
        if gp is not None:
            endp.append((gp, (0.9, 0.1, 0.1, 1.0)))
        for i, (p, col) in enumerate(endp):
            s = Marker()
            s.header = base.header
            s.ns = 'nav3d_endpoint'
            s.id = 2 + i
            s.type = Marker.SPHERE
            s.action = Marker.ADD
            s.scale.x = s.scale.y = s.scale.z = 0.3
            s.color.r, s.color.g, s.color.b, s.color.a = col
            s.pose.position.x, s.pose.position.y, s.pose.position.z = (float(v) for v in p)
            s.pose.orientation.w = 1.0
            arr.markers.append(s)
        return arr


def _quat_mat(x, y, z, w):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def main():
    rclpy.init()
    node = Planner3D()
    # TF subscriptions use their own reentrant group; let them run while the
    # mutually-exclusive planner callbacks calculate a new route.
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        # A bounded wait also rechecks timer readiness after concurrent TF/Goal
        # callbacks, rather than relying on one DDS wakeup indefinitely.
        while rclpy.ok():
            executor.spin_once(timeout_sec=.1)
            node.recover_replan_schedule()
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
