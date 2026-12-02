"""Stage waypoints without moving; dispatch fresh goals only after Start."""
import json
from copy import deepcopy
from collections import deque
import math
import time
import uuid
from pathlib import Path as FilePath

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped, Twist
from nav_msgs.msg import Path, Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from std_msgs.msg import Empty, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from .params import load_config
from .traversal import GroundReference
from .waypoints import WaypointQueue, read_mission, save_mission
from .audio import audio_duration, audio_name
from .stationary import StationaryObserver
from .tour_contract import TourGate


def stamp_key(stamp):
    return stamp.sec * 1000000000 + stamp.nanosec


class WaypointManager(Node):
    def __init__(self):
        super().__init__('nav3d_waypoints')
        self.declare_parameter('map_file', '')
        self.declare_parameter('accept_clicks', True)
        self.declare_parameter('config_file', '')
        self.declare_parameter('duplex_control', False)
        self.declare_parameter('mission_file', str(FilePath.home()/'nav_ws/missions/waypoints.yaml'))
        config = self.get_parameter('config_file').value or None
        if config and config.startswith('package://g1_nav3d'):
            from ament_index_python.packages import get_package_share_directory
            config = config.replace('package://g1_nav3d', get_package_share_directory('g1_nav3d'))
        self.cfg = load_config(config)
        self.continuous = bool(self.cfg.get('mission', {}).get('continuous', True))
        self.duplex_control = self.get_parameter('duplex_control').value
        tour = self.cfg.get('tour', {})
        station_voice = self.duplex_control or tour.get('station_only')
        self.station_tour = TourGate(True) if not self.continuous and tour.get('enabled') and station_voice else None
        self.stop_dwell = float(self.cfg.get('mission', {}).get('stop_dwell_seconds', 0.))
        if not math.isfinite(self.stop_dwell) or self.stop_dwell < 0.:
            raise ValueError('stop_dwell_seconds must be finite and nonnegative')
        self._mission_token = None
        self._last_goal_stamp = 0
        self.duplex_owner = None
        self.terminal_stamp = None
        self._duplex_results = {}
        self._draft_snapshot = None
        self.draft_revision = None
        self.route_ids = []
        self.skipped_ids = set()
        self._tour_requests = deque(maxlen=200)
        self.stationary = StationaryObserver(speed_limit=self.cfg['controller']['terminal_settle_speed'],
                                             yaw_rate_limit=self.cfg['controller']['terminal_yaw_settle_speed'])
        self.frame = self.cfg['topics']['map_frame']
        self.ground = GroundReference.load(self.get_parameter('map_file').value)
        self.queue = WaypointQueue()
        self.active_goal = None
        self.owned_goals = deque(maxlen=1000)
        self.bridge_disabled = False
        self.message = '用“航点方向”拖出朝向加入草稿，点击面板开始执行'
        self.velocity = self.hardware_velocity = None
        self.velocity_time = self.hardware_time = 0.
        self.stable_since = None
        self.hold_deadline = None
        self.audio_request = None
        self.audio_ready_time = 0.
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        latch = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.policy_pub = self.create_publisher(String, '/nav3d/waypoint_policy', latch)
        self.goal_pub = self.create_publisher(PoseStamped, self.cfg['topics']['goal_topic'], 10)
        self.mission_pub = self.create_publisher(Path, '/nav3d/mission', 10)
        self.cancel_pub = self.create_publisher(Empty, '/nav3d/cancel', 10)
        self.state_pub = self.create_publisher(String, '/nav3d/waypoint_state', latch)
        self.tour_result = self.create_publisher(String, '/nav3d/tour/command_result', 10)
        self.status_pub = self.create_publisher(String, '/nav3d/mission_status', latch)
        self.mark_pub = self.create_publisher(MarkerArray, '/nav3d/waypoint_markers', latch)
        self.audio_pub = self.create_publisher(String, '/nav3d/audio/request', 10)
        if self.get_parameter('accept_clicks').value:
            self.create_subscription(PointStamped, '/nav3d/waypoint_click', self.on_click, 10)
        self.create_subscription(PoseStamped, '/nav3d/waypoint_pose', self.on_pose, 10)
        # Volatile also receives live publications from transient-local publishers;
        # do not replay an old task on startup or subscribe twice to one draft.
        self.create_subscription(Path, '/nav3d/waypoints', self.on_path, 10)
        self.create_subscription(String, '/nav3d/waypoint_draft', self.on_draft, 10)
        self.create_subscription(String, '/nav3d/tour/command', self.on_tour_command, 10)
        if self.station_tour is not None:
            self.station_tour_pub = self.create_publisher(String, '/nav3d/tour/station_navigation', 10)
            self.create_subscription(String, '/nav3d/tour/control', self.on_station_tour_control, 10)
            self.create_timer(.2, self.publish_station_tour)
        self.create_subscription(String, '/nav3d/audio/status', self.on_audio,
                                 QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Odometry, '/nav/odom', self.on_velocity, qos_profile_sensor_data)
        self.create_subscription(Twist, '/nav/hardware_cmd_vel', self.on_hardware, 10)
        self.create_subscription(PoseStamped, '/nav3d/goal_reached', self.on_reached, 10)
        self.create_subscription(String, '/nav3d/waypoint_passed', self.on_passed, 10)
        self.create_subscription(PoseStamped, self.cfg['topics']['goal_topic'], self.on_external_goal, 10)
        self.create_subscription(String, '/nav/bridge_status', self.on_bridge, 10)
        self.create_subscription(String, '/nav3d/controller_status', self.on_controller, 10)
        for name in ('start', 'cancel', 'clear', 'undo', 'save', 'load'):
            self.create_service(Trigger, '/nav3d/waypoints/'+name,
                                lambda req, res, action=name: self.action(action, res))
        path = self.filename()
        if path and FilePath(path).expanduser().is_file():
            try:
                self.queue.replace([self.support(w) for w in read_mission(path, self.frame)])
                self.message = '已载入航点草稿；点击开始才会执行'
            except Exception as exc:
                self.message = f'航点载入失败：{exc}'
                self.get_logger().error(self.message)
        self.publish()
        self.create_timer(.05, self.tick)

    def filename(self):
        path = self.get_parameter('mission_file').value
        if path.startswith('package://g1_nav3d'):
            from ament_index_python.packages import get_package_share_directory
            path = path.replace('package://g1_nav3d', get_package_share_directory('g1_nav3d'))
        return path

    def support(self, waypoint):
        level = self.ground.to_level(waypoint['position'])
        height = self.ground.at(level[:2])[0]
        if not np.isfinite(height):
            raise ValueError('航点没有已验证地面支撑，请选在可通行地面上')
        level[2] = height
        position = (level-self.ground.level[:3, 3]) @ self.ground.level[:3, :3]
        result = deepcopy(waypoint)
        result.update(position=position.tolist(), orientation=waypoint['orientation'],
                      audio=waypoint.get('audio', ''))
        return result

    def convert(self, point, frame, orientation=None):
        point = np.asarray(point, float)
        if not np.isfinite(point).all():
            raise ValueError('坐标包含非有限数值')
        rotation = None if orientation is None else Rotation.from_quat(orientation)
        if frame == self.ground.frame and frame != self.frame:
            R = Rotation.from_matrix(self.ground.level[:3, :3].T)
            point = (point-self.ground.level[:3, 3]) @ self.ground.level[:3, :3]
            rotation = None if rotation is None else R*rotation
        elif frame and frame != self.frame:
            tr = self.tf.lookup_transform(self.frame, frame, rclpy.time.Time())
            q, t = tr.transform.rotation, tr.transform.translation
            R = Rotation.from_quat([q.x, q.y, q.z, q.w])
            point = R.apply(point)+[t.x, t.y, t.z]
            rotation = None if rotation is None else R*rotation
        return self.support(dict(position=point.tolist(),
                                 orientation=None if rotation is None else rotation.as_quat().tolist()))

    def pose_waypoint(self, pose, frame):
        p, q = pose.position, pose.orientation
        quaternion = np.array([q.x, q.y, q.z, q.w])
        if not np.isfinite(quaternion).all():
            raise ValueError('朝向包含非有限数值')
        orientation = quaternion if np.linalg.norm(quaternion) > 1e-6 else None
        return self.convert([p.x, p.y, p.z], frame, orientation)

    def edit(self, callback):
        try:
            callback()
            self.message = f'草稿 {len(self.queue.draft)} 个航点；尚未执行'
        except Exception as exc:
            self.message = str(exc)
            self.get_logger().warning(self.message)
        self.publish()

    def on_click(self, msg):
        self.edit(lambda: self.queue.replace(self.queue.draft+[
            self.convert([msg.point.x, msg.point.y, msg.point.z], msg.header.frame_id)]))

    def on_pose(self, msg):
        self.edit(lambda: self.queue.replace(self.queue.draft+[
            self.pose_waypoint(msg.pose, msg.header.frame_id)]))

    def on_path(self, msg):
        self.edit(lambda: self.queue.replace([
            self.pose_waypoint(p.pose, p.header.frame_id or msg.header.frame_id) for p in msg.poses]))

    def on_draft(self, msg):
        def replace():
            from .waypoints import validate_waypoints
            data = json.loads(msg.data)
            if data.get('frame_id') != self.frame:
                raise ValueError(f'航点必须在 {self.frame} 坐标系')
            values = validate_waypoints(data['waypoints'])
            self.queue.replace([self.support(w) for w in values])
        self.edit(replace)

    def set_dispatch_stamp(self, header):
        header.stamp = self.get_clock().now().to_msg()
        token = stamp_key(header.stamp)
        if self.duplex_control:
            # Keep visits ordered if the ROS clock steps back between dispatches.
            token = max(token, self._last_goal_stamp + 1)
            header.stamp.sec, header.stamp.nanosec = divmod(token, 1_000_000_000)
            self._last_goal_stamp = token
        return token

    def dispatch(self):
        if self.continuous:
            return self.dispatch_mission()
        self.stationary.reset()
        w = self.queue.route[self.queue.index]
        goal = PoseStamped()
        goal.header.frame_id = self.frame
        token = self.set_dispatch_stamp(goal.header)
        goal.pose.position.x, goal.pose.position.y, goal.pose.position.z = map(float, w['position'])
        orientation = w['orientation']
        if orientation is None:
            if self.queue.index+1 < len(self.queue.route):
                delta = np.array(self.queue.route[self.queue.index+1]['position'])-w['position']
                delta = self.ground.level[:3, :3] @ delta
                yaw = math.atan2(delta[1], delta[0])
            else:
                # At the final point keep the approach heading instead of turning to zero.
                source = self.queue.route[self.queue.index-1]['position'] if self.queue.index else None
                if source is None:
                    tr = self.tf.lookup_transform(self.frame, self.cfg['topics']['base_frame'], rclpy.time.Time())
                    source = [tr.transform.translation.x, tr.transform.translation.y, tr.transform.translation.z]
                delta = self.ground.level[:3, :3] @ (np.array(w['position'])-source)
                yaw = math.atan2(delta[1], delta[0])
            orientation = (Rotation.from_matrix(self.ground.level[:3, :3].T)*
                           Rotation.from_euler('z', yaw)).as_quat()
        q = goal.pose.orientation
        q.x, q.y, q.z, q.w = map(float, orientation)
        self.queue.token = token
        if self.station_tour is not None:
            self.station_tour.reset(token)
            if self.duplex_control:
                self.station_tour.last = time.monotonic()
        self.active_goal = goal
        self.owned_goals.append((self.queue.token, deepcopy(goal.pose)))
        # Every mission waypoint now stands still; an explicit heading aligns first.
        mode = 'align' if w['orientation'] is not None else 'stop'
        self.policy_pub.publish(String(data=json.dumps(dict(stamp=self.queue.token, mode=mode))))
        self.goal_pub.publish(goal)
        self.message = f'执行航点 {self.queue.index+1}/{len(self.queue.route)}'
        self.publish()

    def dispatch_mission(self):
        mission = Path()
        mission.header.frame_id = self.frame
        token = self.set_dispatch_stamp(mission.header)
        for waypoint in self.queue.route:
            pose = PoseStamped(); pose.header = deepcopy(mission.header)
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(float, waypoint['position'])
            orientation = waypoint['orientation'] or [0., 0., 0., 0.]
            q = pose.pose.orientation; q.x, q.y, q.z, q.w = map(float, orientation)
            mission.poses.append(pose)
        self._mission_token = token
        self.queue.token = self._mission_token
        self.active_goal = deepcopy(mission.poses[-1])
        self.stationary.reset()
        self.hold_deadline = self.stable_since = None
        self.mission_pub.publish(mission)
        dwell = self.cfg.get('mission', {}).get('waypoint_dwell_seconds', 5.)
        self.message = f'前往航点 1/{len(self.queue.route)}；每站停车{dwell:g}秒后继续'
        self.publish()

    def on_tour_command(self, msg):
        """Explicit route edits get a fresh atomic mission; old receipts cannot act."""
        try:
            data = json.loads(msg.data)
            if not isinstance(data, dict):
                return
            if self.duplex_control:
                if data.get('source') == 'duplex':
                    self.on_duplex_command(data)
                return
            if (not self.continuous or not self.queue.active
                    or data.get('stamp') != self._mission_token
                    or not isinstance(data.get('id'), str) or not data['id']
                    or data['id'] in self._tour_requests):
                return
            action = data['action']
            if action not in ('next', 'skip'):
                return
            self._tour_requests.append(data['id'])
            if action == 'skip':
                target = data.get('target')
                if type(target) is not int or target not in self.route_ids[self.queue.index:]:
                    raise ValueError('只能跳过当前任务尚未完成的站点')
                self.skipped_ids.add(target)
                if target != self.route_ids[self.queue.index]:
                    self.message = f'已标记跳过站点 {target+1}'
                    self.publish()
                    return
            self.dispatch_remaining()
        except (ValueError, TypeError, KeyError) as exc:
            self.message = str(exc)
            self.publish()

    def dispatch_remaining(self):
        remaining = list(zip(self.route_ids, self.queue.route))[self.queue.index+1:]
        remaining = [(i, w) for i, w in remaining if i not in self.skipped_ids]
        if not remaining:
            self.cancel('completed', '导览已结束，保持停车')
            return
        self.route_ids = [i for i, _ in remaining]
        self.queue.route = [deepcopy(w) for _, w in remaining]
        self.queue.index, self.queue.token, self.queue.state = 0, None, 'running'
        self.dispatch_mission()

    def on_duplex_command(self, data):
        request_id, owner = data.get('id'), data.get('session')
        if not all(isinstance(item, str) and 0 < len(item) <= 80 for item in (request_id, owner)):
            return
        key = (owner, request_id)
        if key in self._duplex_results:
            self.tour_result.publish(String(data=self._duplex_results[key]))
            return
        action = data.get('action')
        previous_stamp = self.queue.token
        reason = ''
        try:
            if not self.cfg.get('tour', {}).get('enabled', False):
                raise ValueError('请在当前导航配置中开启导览控制。')
            if action == 'start':
                if self.queue.active or data.get('draft_revision') != self.draft_revision:
                    raise ValueError('航点草稿已经变更或正有任务执行。')
                response = self.action('start', Trigger.Response(), owner=owner)
                if not response.success:
                    raise ValueError(response.message)
            else:
                index = self.queue.index
                if (not self.queue.active or not previous_stamp or self.duplex_owner != owner
                        or type(data.get('stamp')) is not int or data['stamp'] != previous_stamp
                        or type(data.get('index')) is not int or data['index'] != index
                        or type(data.get('route_id')) is not int or data['route_id'] != self.route_ids[index]):
                    raise ValueError('命令不属于当前执行中的任务和航点。')
                if action == 'cancel':
                    self.cancel('cancelled', '导览任务已取消，保持停车')
                elif action == 'skip' and self.continuous and index + 1 < len(self.route_ids):
                    self.skipped_ids.add(self.route_ids[index])
                    self.dispatch_remaining()
                else:
                    raise ValueError('当前航点不支持此命令。')
        except (ValueError, KeyError, TypeError) as exc:
            reason = str(exc)
        result = json.dumps(dict(id=request_id, session=owner, action=action, accepted=not reason,
                                 reason=reason, previous_stamp=previous_stamp, resulting_stamp=self.queue.token))
        self._duplex_results[key] = result
        if len(self._duplex_results) > 256:
            del self._duplex_results[next(iter(self._duplex_results))]
        self.tour_result.publish(String(data=result))

    def on_passed(self, msg):
        if not self.continuous or not self.queue.active or self._mission_token is None:
            return
        try:
            data = json.loads(msg.data)
            index = data['index']
            if (data['stamp'] != self._mission_token or type(index) is not int
                    or not self.queue.index <= index < len(self.queue.route)-1):
                return
        except (ValueError, TypeError, KeyError):
            return
        # Feedback is cumulative, so a delayed progress event cannot hold the
        # UI behind a later event or cause a duplicate passage to skip a point.
        while self.queue.index <= index:
            self.queue.reached(self._mission_token)
            self.queue.token = self._mission_token
        self.message = f'前往航点 {self.queue.index+1}/{len(self.queue.route)}'
        self.publish()

    def on_reached(self, msg):
        # A delayed completion or identical repeated waypoint must not skip a goal.
        if self.active_goal is None or msg.header.frame_id != self.frame:
            return
        if msg.pose != self.active_goal.pose:
            return
        if self.continuous:
            if (not self.queue.active or stamp_key(msg.header.stamp) != self._mission_token):
                return
            # This receipt confirms the entire ordered mission. Progress and
            # completion use different ROS topics and may arrive out of order.
            while self.queue.active:
                self.queue.token = self._mission_token
                self.queue.reached(self._mission_token)
            self.active_goal = None
            self.terminal_stamp = self._mission_token
            self._mission_token = None
            self.duplex_owner = None
            self.message = '全部航点已完成，机器人保持停车'
            self.publish()
            return
        if self.queue.arrive(stamp_key(msg.header.stamp)):
            self.stationary.reset()
            self.stable_since = None
            self.hold_deadline = time.monotonic()+10.+getattr(self, 'stop_dwell', 0.)
            self.message = f'航点 {self.queue.index+1} 已到达，等待站稳'
            self.publish()

    def on_velocity(self, msg):
        v = msg.twist.twist
        self.velocity = np.array([v.linear.x, v.linear.y, v.angular.z])
        self.velocity_time = time.monotonic()
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        stamp = stamp_key(msg.header.stamp)
        self.stationary.add(self.velocity_time, [p.x, p.y], yaw, self.velocity,
                            source_stamp=stamp if stamp else None)

    def on_hardware(self, msg):
        self.hardware_velocity = np.array([msg.linear.x, msg.linear.y, msg.angular.z])
        self.hardware_time = time.monotonic()
        if not np.isfinite(self.hardware_velocity).all() or np.any(self.hardware_velocity != 0.):
            self.stationary.reset()
            self.stable_since = None

    def standing(self, now):
        stable = (self.velocity is not None and self.hardware_velocity is not None
                  and now-self.velocity_time < .6 and now-self.hardware_time < .6
                  and np.isfinite(self.velocity).all() and np.isfinite(self.hardware_velocity).all()
                  and self.stationary.stable(now)
                  and np.max(np.abs(self.hardware_velocity)) < 1e-5)
        if not stable:
            self.stable_since = None
            if (now-self.velocity_time >= .6 or now-self.hardware_time >= .6
                    or self.hardware_velocity is None or not np.isfinite(self.hardware_velocity).all()
                    or np.any(self.hardware_velocity != 0.)):
                self.stationary.reset()
            return False
        if self.stable_since is None:
            self.stable_since = now
        return now-self.stable_since >= .35

    def publish_station_tour(self):
        arrived = self.queue.active and self.queue.state in ('playing', 'audio_settling')
        self.station_tour_pub.publish(String(data=json.dumps(dict(
            stamp=self.queue.token, index=self.queue.index, active=self.queue.active,
            enabled=self.station_tour.enabled, state=self.queue.state, seq=self.station_tour.seq,
            arrived=arrived))))

    def on_station_tour_control(self, msg):
        if not self.queue.active or (not self.duplex_control and self.queue.state != 'playing'):
            return
        try:
            receipt = json.loads(msg.data)
            if (not isinstance(receipt, dict)
                    or (self.duplex_control and receipt.get('session') != self.duplex_owner)):
                return
            now = time.monotonic()
            if not self.station_tour.receive(receipt, self.queue.index, now):
                return
            if not receipt['release']:
                self.station_tour.released = -1
            elif self.duplex_control and self.queue.state == 'playing' and not receipt['paused']:
                self.audio_finished(now)
        except (ValueError, TypeError, AttributeError):
            return

    def tick(self):
        if self.continuous:
            return  # Passage/completion events advance the mission without stop/audio waits.
        if not self.queue.active:
            return
        now = time.monotonic()
        station_tour = getattr(self, 'station_tour', None)
        station_hold = station_tour.hold(now) if station_tour is not None else ''
        if self.queue.state == 'running':
            if self.duplex_control and station_hold == 'tour_connection_lost':
                self.cancel('tour_connection_lost', 'Duplex 导览失联，已取消当前导航并请求停车')
            return
        if self.hold_deadline is not None and now > self.hold_deadline:
            if self.queue.state != 'playing':
                return self.cancel('stationary_timeout', '到站后无法确认持续站稳，任务已停车')
            return self.cancel('audio_error', '停车或播放超时，任务已停车')
        if self.queue.state == 'playing':
            if station_tour is None:
                if now-self.audio_ready_time > 2.:
                    self.cancel('audio_error', '音频节点失联，任务已停车')
                return
            if self.duplex_control or station_hold or station_tour.released != self.queue.index:
                return
        if self.duplex_control and self.queue.state == 'audio_settling':
            if station_hold or station_tour.released != self.queue.index:
                return
        if not self.standing(now):
            return
        w = self.queue.route[self.queue.index]
        if self.queue.state == 'settling' and self.duplex_control:
            self.queue.state = 'playing'
            self.hold_deadline = None
            self.message = f'航点 {self.queue.index+1} 已停稳，等待 Duplex 放行'
            self.publish()
            return
        if self.queue.state == 'settling' and w.get('audio'):
            if station_tour is not None:
                self.queue.state = 'playing'
                self.hold_deadline = None
                self.message = f'航点 {self.queue.index+1} 语音讲解：{audio_name(w["audio"])}'
                self.publish()
                return
            try:
                duration = audio_duration(w['audio'])
                if now-self.audio_ready_time > 2.:
                    raise ValueError('音频节点未就绪')
                self.audio_request = uuid.uuid4().hex
                self.queue.state = 'playing'
                self.hold_deadline = now+duration+15.
                self.audio_pub.publish(String(data=json.dumps(dict(action='play',
                    request_id=self.audio_request, token=self.queue.token,
                    file=str(FilePath(w['audio']).expanduser().resolve())))))
                self.message = f'航点 {self.queue.index+1} 播放：{audio_name(w["audio"])}'
                self.publish()
            except Exception as exc:
                self.cancel('audio_error', f'音频播放失败，任务已停车：{exc}')
            return
        dwell = getattr(self, 'stop_dwell', 0.)
        if dwell and self.queue.state == 'settling' and now-self.stable_since < .35+dwell:
            return
        token = self.queue.token
        if self.queue.finish_stop(token):
            self.hold_deadline = None
            if self.queue.active:
                try:
                    self.dispatch()
                except Exception as exc:
                    self.cancel('dispatch_error', f'下一航点失败，任务已停车：{exc}')
            else:
                self.active_goal = None
                self.terminal_stamp = token
                self.duplex_owner = None
                self.message = '全部航点及音频已完成，机器人保持停车'
                self.publish()

    def audio_finished(self, now):
        self.audio_request = None
        self.queue.state = 'audio_settling'
        self.stable_since = None
        self.hold_deadline = now + 10.
        self.message = f'航点 {self.queue.index+1} 播放完成，准备下一点'
        self.publish()

    def on_audio(self, msg):
        try:
            event = json.loads(msg.data)
            if not isinstance(event, dict): return
            if event.get('event') == 'ready':
                self.audio_ready_time = time.monotonic()
                return
            if (not self.queue.active or self.queue.state != 'playing'
                    or self.audio_request is None or event.get('request_id') != self.audio_request
                    or event.get('token') != self.queue.token):
                return
            if event.get('event') == 'finished':
                self.audio_finished(time.monotonic())
            elif event.get('event') in ('error', 'stopped'):
                self.cancel('audio_error', '音频未完成，任务已停车：'+str(event.get('message', '播放中断')))
        except (ValueError, TypeError):
            return

    def stop_audio(self):
        self.stationary.reset()
        if self.audio_request is not None:
            self.audio_pub.publish(String(data=json.dumps(dict(action='stop',
                request_id=self.audio_request, token=self.queue.token))))
        self.audio_request = None
        self.stable_since = self.hold_deadline = None

    def on_external_goal(self, msg):
        if (self.continuous and self.queue.active and self._mission_token is not None
                and stamp_key(msg.header.stamp) <= self._mission_token):
            return  # Planner/controller also reject stale requests; keep task state in sync.
        own = any(stamp_key(msg.header.stamp)==key and msg.pose==pose for key,pose in self.owned_goals)
        if self.queue.active and not own:
            self.stop_audio()
            self.terminal_stamp = self.queue.token
            self.duplex_owner = None
            self.queue.cancel('single_goal')
            self._mission_token = None
            self.active_goal = None
            self.message = '单目标接管，航点任务已结束'
            self.publish()

    def on_bridge(self, msg):
        reason = msg.data.split()[1:2]
        self.bridge_disabled = bool(reason and reason[0] in ('disabled', 'sdk_error', 'trial_limit'))
        if self.queue.active and self.bridge_disabled:
            self.cancel('bridge_disabled', '速度桥已停车，航点任务取消')
        elif self.queue.active and reason == ['sdk_timeout_recovering']:
            self.message = f'航点 {self.queue.index+1}/{len(self.queue.route)}：SDK通信超时，保持零速并自动恢复中'
            self.publish()

    def on_controller(self, msg):
        if self.queue.active and msg.data == 'board_clearance_violation':
            return self.cancel('board_clearance_violation', '展板净空不足，任务已停车')
        if self.queue.active and msg.data == 'terminal_drift':
            self.cancel('terminal_drift', '终点姿态调整发生位移，任务已停车')
        elif self.queue.active and msg.data == 'terminal_turn_unresponsive':
            self.cancel('terminal_turn_unresponsive', '已到点但机器人未响应转向，任务已停车；请检查原厂步态')
        elif self.queue.active and msg.data == 'terminal_turn_wrong_direction':
            self.cancel('terminal_turn_wrong_direction', '终点转向偏离目标，任务已停车；请检查本机转向正负号')
        elif self.queue.active and msg.data == 'terminal_settle_timeout':
            self.cancel('terminal_settle_timeout', '到点后持续运动，无法确认站稳，任务已停车')
        elif self.queue.active and msg.data == 'waypoint_heading_timeout':
            self.cancel('waypoint_heading_timeout', '站点朝向未能在规定时间内对齐，任务已停车；请检查原厂步态与定位')
        elif self.queue.active and self.queue.state == 'running':
            labels = {'waiting_path': '等待新路径', 'stale_path': '路径更新超时，等待重规划',
                      'tour_connection_lost': '导览节点未连接，保持停车',
                      'tour_conversation': '对话已暂停行走，说“继续”恢复导览',
                      'sdk_timeout_recovering': 'SDK通信恢复中，保持零速并保留任务',
                      'navigation_unhealthy': '导航数据暂不可用，保持零速等待恢复',
                      'waypoint_dwell': f'到站停车{self.cfg.get("mission", {}).get("waypoint_dwell_seconds", 5.):g}秒',
                      'waiting_tf': '等待定位', 'waiting_odometry': '等待里程计速度',
                      'blocked_obstacle': '前方被挡，等待局部绕行',
                      'obstacle_cloud_stale': '等待雷达障碍数据',
                      'obstacle_resume_hold': '确认障碍已离开',
                      'path_end_unreached': '路径端点未到目标，等待有效路径',
                      'following': '沿路径行走', 'turning_to_path': '调整行进方向',
                      'correcting_goal_position': '低速修正终点位置',
                      'braking_goal': '已到点，等待站稳',
                      'aligning_goal_yaw': '对齐指定朝向',
                      'settling_goal_yaw': '等待终点朝向稳定',
                      'goal_height_mismatch': '等待实际高度与目标地面一致'}
            if msg.data in labels:
                self.message = f'航点 {self.queue.index+1}/{len(self.queue.route)}：{labels[msg.data]}'
                self.publish()

    def cancel(self, state, message):
        self.stop_audio()
        if self.queue.active:
            self.terminal_stamp = self.queue.token
        self.duplex_owner = None
        self.queue.cancel(state)
        self._mission_token = None
        self.active_goal = None
        self.cancel_pub.publish(Empty())
        self.message = message
        self.publish()

    def action(self, name, response, *, owner=None):
        started_here = False
        try:
            if name == 'start':
                if self.duplex_control and owner is None:
                    raise ValueError('请通过当前 Duplex 会话开始导览。')
                if self.queue.active:
                    raise ValueError('任务已在执行')
                if self.bridge_disabled:
                    raise ValueError('速度桥已停用，请重新启动导航后执行')
                # Validate TF before committing the task or publishing a goal.
                self.tf.lookup_transform(self.frame, self.cfg['topics']['base_frame'], rclpy.time.Time())
                if not self.continuous and not self.duplex_control:
                    for filename in {w.get('audio', '') for w in self.queue.draft} - {''}:
                        audio_duration(filename)
                        if time.monotonic()-self.audio_ready_time > 2.:
                            raise ValueError('音频节点未就绪，请检查导航启动日志')
                self.queue.replace([self.support(w) for w in self.queue.draft])
                self.queue.start()
                self.duplex_owner = owner
                self.terminal_stamp = None
                self.route_ids = list(range(len(self.queue.route)))
                self.skipped_ids.clear()
                started_here = True
                self.dispatch()
            elif name == 'cancel':
                self.cancel('cancelled', '任务取消，已请求停车')
            elif name in ('clear', 'undo'):
                self.queue.replace([] if name == 'clear' else self.queue.draft[:-1])
                self.message = f'草稿 {len(self.queue.draft)} 个航点'
            elif name == 'save':
                if not self.filename():
                    raise ValueError('没有设置 mission_file')
                save_mission(self.filename(), self.queue.draft, self.frame)
                self.message = f'已保存到 {self.filename()}'
            elif name == 'load':
                self.queue.replace([self.support(w) for w in read_mission(self.filename(), self.frame)])
                self.message = '已载入草稿；点击开始才会执行'
            response.success, response.message = True, self.message
        except Exception as exc:
            if started_here and self.queue.active:
                self.cancel('start_error', '任务启动失败，已停车')
            response.success, response.message = False, str(exc)
            self.message = str(exc)
        self.publish()
        return response

    def publish(self):
        snapshot = (self.queue.draft, self.queue.active)
        if self._draft_snapshot != snapshot:
            self._draft_snapshot = deepcopy(snapshot)
            self.draft_revision = uuid.uuid4().hex
        self.state_pub.publish(String(data=json.dumps(dict(
            state=self.queue.state, active=self.queue.active, index=self.queue.index,
            waypoints=self.queue.draft, message=self.message, file=self.filename(),
            continuous=self.continuous,
            token=self.queue.token if self.station_tour is not None else self._mission_token, route=self.queue.route,
            route_ids=self.route_ids, skipped_ids=sorted(self.skipped_ids),
            draft_revision=self.draft_revision, duplex_control=self.duplex_control,
            duplex_owner=self.duplex_owner, terminal_stamp=self.terminal_stamp,
            tour_enabled=self.cfg.get('tour', {}).get('enabled', False),
            waypoint_align_heading=self.cfg.get('mission', {}).get('waypoint_align_heading', True),
            waypoint_yaw_tolerance=self.cfg.get('mission', {}).get('waypoint_yaw_tolerance', math.radians(10)),
            waypoint_dwell_seconds=self.cfg.get('mission', {}).get('waypoint_dwell_seconds', 5.)), ensure_ascii=False)))
        self.status_pub.publish(String(data=self.message))
        arr = MarkerArray()
        clear = Marker(); clear.action = Marker.DELETEALL; arr.markers.append(clear)
        for i, w in enumerate(self.queue.draft):
            m = Marker(); m.header.frame_id = self.frame; m.ns = 'waypoints'; m.id = i*3
            m.type = Marker.SPHERE; m.action = Marker.ADD; m.pose.orientation.w = 1.
            m.pose.position.x, m.pose.position.y, m.pose.position.z = w['position']
            m.pose.position.z += .12
            m.scale.x = m.scale.y = m.scale.z = .20
            current = self.queue.active and i == self.queue.index
            m.color.r, m.color.g, m.color.b, m.color.a = (1., .65, 0., 1.) if current else (.1, 1., .5, 1.)
            arr.markers.append(m)
            label = Marker(); label.header = m.header; label.ns = m.ns; label.id = i*3+1
            label.type = Marker.TEXT_VIEW_FACING; label.pose = deepcopy(m.pose); label.pose.position.z += .18
            label.scale.z = .25; label.color.r = label.color.g = label.color.b = label.color.a = 1.
            label.text = str(i+1)+(' ♫' if w.get('audio') else ''); arr.markers.append(label)
            if w['orientation'] is not None:
                arrow = Marker(); arrow.header = m.header; arrow.ns = m.ns; arrow.id = i*3+2
                arrow.type = Marker.ARROW; arrow.pose = deepcopy(m.pose)
                q = arrow.pose.orientation; q.x, q.y, q.z, q.w = w['orientation']
                arrow.scale.x, arrow.scale.y, arrow.scale.z = .7, .10, .15
                arrow.color = deepcopy(m.color); arr.markers.append(arrow)
        self.mark_pub.publish(arr)


def main():
    rclpy.init(); node = WaypointManager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok(): node.stop_audio()
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
