"""Translate a leased Duplex tour to the configured ROS 2 waypoint protocol."""

from dataclasses import dataclass
import json
import math
import os
import threading
import time
from uuid import uuid4
from urllib.parse import urlsplit

import rclpy
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import String


LEASE_SECONDS = 1.0
NAV_SECONDS = 0.55


@dataclass(frozen=True)
class Scope:
    stamp: int
    index: int
    route_id: int

    @property
    def station_id(self):
        return f'wp-{self.route_id}'


@dataclass
class Leg:
    scope: Scope
    navigation_id: str
    request_id: str
    arrived: bool = False
    paused: bool = False
    motion_sent: bool = False
    motion_seq: int = 0


@dataclass
class Pending:
    command: dict
    deadline: float
    stamp: int | None = None


class DuplexBridge(Node):
    def __init__(self):
        super().__init__('nav3d_duplex_bridge')
        self.manager = {}
        self.nav = {}
        self.nav_at = self.odom_at = self.still_since = float('-inf')
        self.moving = False
        self.owner = None
        self.leg = None
        self.pending = None
        self.seq = 0
        self.in_lock = threading.Lock()
        self.in_owner = None
        self.in_at = float('-inf')
        self.in_changed = False
        self.in_commands = []
        self.out_lock = threading.Lock()
        self.out_results, self.out_events = [], []
        self.out_snapshot = {}
        self.out_at = float('-inf')
        self.stop = threading.Event()
        self.worker = None
        self.control = self.create_publisher(String, '/nav3d/tour/control', 10)
        self.command = self.create_publisher(String, '/nav3d/tour/command', 10)
        latch = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/nav3d/waypoint_state', self.on_manager, latch)
        self.create_subscription(String, '/nav3d/tour/navigation', self.on_nav, 10)
        self.create_subscription(String, '/nav3d/tour/station_navigation',
                                 lambda msg: self.on_nav(msg, continuous=False), 10)
        self.create_subscription(String, '/nav3d/tour/command_result', self.on_result, 10)
        self.create_subscription(Odometry, '/nav/odom', self.on_odom, qos_profile_sensor_data)
        self.create_timer(0.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_manager(self, message):
        manager = json.loads(message.data)
        if manager.get('continuous') != self.manager.get('continuous'):
            self.nav = {}
        self.manager = manager

    def on_nav(self, message, *, continuous=True):
        if self.manager.get('continuous') is not continuous:
            return
        self.nav = json.loads(message.data)
        self.nav_at = time.monotonic()

    def on_odom(self, message):
        now = time.monotonic()
        velocity = message.twist.twist
        linear = math.hypot(velocity.linear.x, velocity.linear.y)
        angular = abs(velocity.angular.z)
        if not math.isfinite(linear + angular):
            self.odom_at = float('-inf')
            return
        moving = linear > 0.035 or angular > 0.07
        if moving or self.moving or now - self.odom_at > NAV_SECONDS:
            self.still_since = now
        self.moving, self.odom_at = moving, now

    def supports_duplex(self):
        return bool(self.manager.get('duplex_control') and self.manager.get('tour_enabled')
                    and self.nav.get('enabled')
                    and time.monotonic() - self.nav_at < NAV_SECONDS)

    def scope(self):
        manager, nav = self.manager, self.nav
        stamp, index = nav.get('stamp'), nav.get('index')
        route_ids = manager.get('route_ids') or []
        if (not self.supports_duplex() or not nav.get('active') or not manager.get('active')
                or manager.get('duplex_owner') != self.owner or not stamp or stamp != manager.get('token')
                or type(index) is not int or index != manager.get('index') or not 0 <= index < len(route_ids)):
            return None
        return Scope(stamp, index, route_ids[index])

    def receipt(self, command, accepted, reason=''):
        item = dict(owner=self.owner, id=command['id'], accepted=accepted, reason=reason)
        with self.out_lock:
            self.out_results.append(item)

    def emit(self, event, *, detail=None, correlated=True):
        leg = self.leg
        if leg is None:
            return
        item = dict(owner=self.owner, id=uuid4().hex, event=event,
                    navigation_id=leg.navigation_id, station_id=leg.scope.station_id,
                    request_id=leg.request_id if correlated else None, detail=detail)
        with self.out_lock:
            self.out_events.append(item)

    def publish_control(self, scope, *, paused, release=False):
        self.seq += 1
        value = dict(stamp=scope.stamp, index=scope.index, session=self.owner,
                     seq=self.seq, paused=paused, release=release)
        self.control.publish(String(data=json.dumps(value)))

    def revoke(self, reason):
        if self.leg or self.pending:
            self.get_logger().warning(reason)
        if self.leg and self.scope() == self.leg.scope:
            self.publish_control(self.leg.scope, paused=True)
        self.emit('failed', detail=reason, correlated=False)
        if self.pending:
            self.receipt(self.pending.command, False, reason)
        self.owner = self.leg = self.pending = None

    def issue_manager(self, cmd, action, scope=None):
        value = dict(source='duplex', id=cmd['id'], session=self.owner, action=action)
        if scope:
            value.update(stamp=scope.stamp, index=scope.index, route_id=scope.route_id)
        else:
            value.update(draft_revision=cmd.get('draft_revision'))
        self.command.publish(String(data=json.dumps(value)))

    def on_result(self, message):
        result = json.loads(message.data)
        pending = self.pending
        if not pending or result.get('session') != self.owner or result.get('id') != pending.command['id']:
            return
        if not result.get('accepted'):
            self.receipt(pending.command, False, result.get('reason', '航点管理器拒绝指令。'))
            # A rejected cancellation keeps the existing hold.
            self.pending = None
        elif pending.command['operation'] == 'cancel':
            self.receipt(pending.command, True)
            self.pending = self.leg = None
        else:
            pending.stamp = result.get('resulting_stamp')

    def receive_command(self, cmd, now):
        if (not isinstance(cmd, dict) or not all(isinstance(cmd.get(key), str) and cmd[key]
                for key in ('id', 'operation', 'navigation_id', 'station_id'))):
            return
        op = cmd['operation']
        leg, scope = self.leg, self.scope()
        if self.pending or not self.supports_duplex():
            self.receipt(cmd, False, '已有指令待核对，或 ROS 2 导览状态无效。')
        elif not self.manager['continuous'] and op in ('pause', 'resume', 'skip'):
            self.receipt(cmd, False, '逐站导览支持按顺序放行或取消任务。')
        elif op == 'start':
            if (leg or self.manager.get('active') or cmd.get('draft_revision') != self.manager.get('draft_revision')
                    or cmd['station_id'] != 'wp-0'):
                self.receipt(cmd, False, 'ROS 2 首站或航点草稿已经变更。')
                return
            self.pending = Pending(cmd, now + 2.6)
            self.issue_manager(cmd, 'start')
        elif not leg or scope != leg.scope:
            self.receipt(cmd, False, '指令不属于当前导航行程。')
        elif op in ('pause', 'resume', 'cancel', 'finish'):
            if (cmd['navigation_id'] != leg.navigation_id or cmd['station_id'] != scope.station_id
                    or (op in ('pause', 'resume') and (leg.arrived or self.nav.get('arrived')))):
                self.receipt(cmd, False, '行程已换代或已到站。')
            elif op in ('pause', 'resume'):
                leg.paused, leg.request_id = op == 'pause', cmd['id']
                leg.motion_sent, leg.motion_seq = False, self.seq + 1
                self.receipt(cmd, True)
            elif op == 'cancel':
                leg.paused = True
                self.pending = Pending(cmd, now + 2.6)
                self.issue_manager(cmd, 'cancel', scope)
            elif leg.arrived and scope.index + 1 == len(self.manager['route_ids']):
                self.pending = Pending(cmd, now + 8.0, scope.stamp)
            else:
                self.receipt(cmd, False, '只有末站到站后可以结束当前 ROS 2 路线。')
        elif op in ('next', 'skip'):
            ids = self.manager['route_ids']
            if (not leg.arrived or cmd.get('from_navigation_id') != leg.navigation_id
                    or cmd.get('from_station_id') != scope.station_id or scope.index + 1 >= len(ids)
                    or cmd['station_id'] != f'wp-{ids[scope.index + 1]}'):
                self.receipt(cmd, False, '出发指令和当前站或下一站不匹配。')
            elif op == 'skip':
                leg.paused = True
                self.pending = Pending(cmd, now + 2.6)
                self.issue_manager(cmd, 'skip', scope)
            else:
                self.pending = Pending(cmd, now + 8.0, scope.stamp)
                self.receipt(cmd, True)  # Only acceptance of this release, not movement.
        else:
            self.receipt(cmd, False, 'ROS 2 导航指令无效。')

    def advance_pending(self, scope, now):
        pending = self.pending
        if not pending:
            return
        cmd, op = pending.command, pending.command['operation']
        dispatched = bool(scope and pending.stamp and scope.stamp == pending.stamp)
        if scope and pending.stamp and op == 'next' and not self.manager['continuous']:
            dispatched = scope.stamp > pending.stamp
        if op == 'finish' and self.manager.get('terminal_stamp') == pending.stamp and self.manager.get('state') == 'completed':
            self.receipt(cmd, True)
            self.pending = self.leg = None
        elif op in ('start', 'next', 'skip') and dispatched and scope.station_id == cmd['station_id']:
            self.leg = Leg(scope, cmd['navigation_id'], cmd['id'], motion_seq=self.seq + 1)
            if op != 'next':
                self.receipt(cmd, True)
            self.pending = None
        elif now > pending.deadline:
            self.revoke('ROS 2 指令或站间放行结果待核对。')

    def snapshot(self):
        manager, nav = self.manager, self.nav
        waypoints = []
        for waypoint in manager.get('waypoints', []):
            name = waypoint.get('name', '')
            item = dict(name=name, narration=waypoint.get('narration', ''),
                        has_audio=bool(waypoint.get('audio')))
            if name.split(maxsplit=1)[:1] == ['S前等待点']:
                item['navigation_only'] = True
            waypoints.append(item)
        return dict(enabled=self.supports_duplex(), draft_revision=manager.get('draft_revision'),
                    active=bool(manager.get('active')), stamp=str(manager['token']) if manager.get('token') else None,
                    index=manager.get('index'), route_ids=manager.get('route_ids', []),
                    state=manager.get('state'), nav_state=nav.get('state'), arrived=nav.get('arrived', False),
                    waypoints=waypoints)

    def refresh_lease(self, owner, commands):
        if ((owner is not None and (not isinstance(owner, str) or not owner))
                or not isinstance(commands, list) or (owner is None and commands)):
            raise ValueError('无效的导航租约')
        now = time.monotonic()
        with self.in_lock:
            if owner != self.in_owner or now - self.in_at > LEASE_SECONDS:
                self.in_changed = True
                self.in_commands.clear()
            if len(self.in_commands) + len(commands) > 16:
                raise ValueError('导航指令积压')
            self.in_owner, self.in_at = owner, now
            self.in_commands.extend((now, command) for command in commands)

    def tick(self):
        now = time.monotonic()
        with self.in_lock:
            owner, received_at, changed = self.in_owner, self.in_at, self.in_changed
            commands, self.in_commands = self.in_commands, []
            self.in_changed = False
        if self.owner and now - received_at > LEASE_SECONDS:
            self.revoke('演示端的导航租约已过期。')
        elif self.owner and (changed or owner != self.owner):
            self.revoke('演示端已撤销本次导航租约。')
        if owner and now - received_at <= LEASE_SECONDS:
            self.owner = owner
            for command_at, command in commands:
                if now - command_at <= LEASE_SECONDS:
                    self.receive_command(command, now)
        scope = self.scope() if self.owner else None
        self.advance_pending(scope, now)
        leg = self.leg
        if leg and scope == leg.scope:
            release = bool(self.pending and self.pending.command['operation'] in ('next', 'finish'))
            self.publish_control(scope, paused=leg.paused, release=release)
            if now - self.odom_at < NAV_SECONDS:
                stationary = not self.moving and now - self.still_since >= 0.18
                if not leg.arrived and self.nav.get('arrived') and stationary:
                    leg.arrived = True
                    self.emit('arrived', correlated=False)
                elif not leg.motion_sent and self.nav.get('seq', -1) >= leg.motion_seq:
                    if leg.paused and stationary:
                        self.emit('stopped')
                        leg.motion_sent = True
                    elif not leg.paused and self.moving and not leg.arrived:
                        self.emit('moving')
                        leg.motion_sent = True
        elif (leg and not self.pending and self.manager.get('terminal_stamp') == leg.scope.stamp
              and not self.manager.get('active')):
            self.revoke('ROS 2 已取消或终止当前航点任务。')
        with self.out_lock:
            self.out_snapshot = self.snapshot()
            self.out_at = now

    def exchange(self, endpoint, token):
        from websockets.sync.client import connect
        from websockets.exceptions import WebSocketException

        while not self.stop.is_set():
            try:
                with connect(endpoint, additional_headers={'Authorization': f'Bearer {token}'},
                             open_timeout=2, close_timeout=0.3, ping_interval=None,
                             compression=None, proxy=None) as socket:
                    while not self.stop.is_set():
                        with self.out_lock:
                            snapshot = self.out_snapshot
                            if time.monotonic() - self.out_at > NAV_SECONDS:
                                snapshot = dict(snapshot, enabled=False)
                            payload = dict(snapshot=snapshot, results=self.out_results, events=self.out_events)
                            self.out_results, self.out_events = [], []
                        socket.send(json.dumps(payload, ensure_ascii=False))
                        response = json.loads(socket.recv(timeout=1.5))
                        if not isinstance(response, dict):
                            raise ValueError('无效的导航租约响应')
                        self.refresh_lease(response.get('owner'), response.get('commands'))
                        self.stop.wait(0.08)
            except (OSError, TimeoutError, ValueError, WebSocketException) as exc:
                self.refresh_lease(None, [])
                if not self.stop.is_set():
                    self.get_logger().warning(f'Duplex 导航连接等待重建（{type(exc).__name__}）',
                                              throttle_duration_sec=5.0)
                self.stop.wait(0.45)

    def start_link(self, endpoint, token):
        parsed = urlsplit(endpoint)
        if parsed.scheme != 'wss' and not (parsed.scheme == 'ws' and parsed.hostname in ('localhost', '127.0.0.1', '::1')):
            raise ValueError('Duplex 导航桥本机使用 ws，跨机连接需要 wss。')
        if not token:
            raise ValueError('请在启动环境设置 DUPLEX_ROBOT_TOKEN。')
        self.worker = threading.Thread(target=self.exchange, args=(endpoint, token), daemon=True)
        self.worker.start()

    def destroy_node(self):
        self.stop.set()
        if self.worker:
            self.worker.join(timeout=3.0)
        return super().destroy_node()


def main():
    rclpy.init()
    node = DuplexBridge()
    try:
        node.start_link(os.environ.get('DUPLEX_ROBOT_URL', 'ws://127.0.0.1:18768/api/robot/navigation'),
                        os.environ.get('DUPLEX_ROBOT_TOKEN'))
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
