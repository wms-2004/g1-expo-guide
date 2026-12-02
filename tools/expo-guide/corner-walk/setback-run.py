"""Run the 13 checked exhibition stops with local departure authorization."""
from collections import deque
from datetime import datetime
import json
import math
import os
from pathlib import Path
import re
import select
import signal
import subprocess
import sys
import time
from urllib.request import urlopen

from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, Empty, String
from std_srvs.srv import SetBool, Trigger
import yaml


RUN = Path(sys.argv[1])
MAP = RUN.parent / 'guide-expo-20261121-fixed/localization-expo-a1-a2-candidate.pcd'
BRIDGE_DISABLED = 'live disabled fsm=501 mode=0 sdk_ret=0'
DUPLEX = bool(os.environ.get('G1_EXPO_DUPLEX_STAGE'))


def load(path):
    return yaml.safe_load(path.read_text(encoding='utf-8'))


def info(event, **fields):
    message = {'event': event, 'time': datetime.now().astimezone().isoformat(), **fields}
    with (RUN/'trial.jsonl').open('a', encoding='utf-8') as stream:
        stream.write(json.dumps(message, ensure_ascii=False, allow_nan=False)+'\n')
    if event != 'sample':
        print(json.dumps(message, ensure_ascii=False), flush=True)


def duplex_ready(*, idle=False):
    try:
        with urlopen('http://127.0.0.1:18848/api/robot/status', timeout=.4) as response:
            status = json.load(response)
        audio = status.get('body_audio') or {}
        return (status.get('connected') and status.get('ready') and audio.get('ready')
                and audio.get('clock_source') == 'g1_sdk_guard' and audio.get('capture_mode') == 'ptt'
                and (not idle or (not status.get('active') and not status.get('owned')
                                  and not audio.get('owned'))))
    except (OSError, ValueError):
        return False


def initialize():
    audit = json.loads((RUN/'route-plan.json').read_text(encoding='utf-8'))
    mission = load(RUN/'waypoints-preview.yaml')
    seed = json.loads((RUN/'initialpose-01-d1.json').read_text(encoding='utf-8'))
    names = ['S', 'A1', 'A2', 'B1', 'B2', 'C1', 'C2', 'D1', 'D2', 'E1', 'E2', 'F1', 'F2']
    waypoints = mission['waypoints']
    if ([item['name'].split()[0] for item in waypoints] != names
            or [item['id'] for item in audit['stations']] != names
            or waypoints[0]['position'][:2] != [seed['x'], seed['y']]
            or {item['name'].split()[0] for item in waypoints if item.get('orientation') is not None}
               != {'A2', 'C2', 'F1'}
            or any(item['position'][:2] != review['proposed_nominal_xy']
                   for item, review in zip(waypoints, audit['stations']))
            or len(mission.get('route_references', [])) != 12 or len(audit['legs']) != 12
            or any(leg['min_guard_surplus_m'] < .20 for leg in audit['legs'])
            or any(ref['goal_xy'] != item['position'][:2] or ref['path_xyz'] != leg['path_xyz_map']
                   for ref, item, leg in zip(mission['route_references'],waypoints[1:],audit['legs']))):
        raise ValueError('示教航点与离线净空复核不一致')
    params = load(RUN/'bridge-live.yaml')['nav_velocity_bridge']['ros__parameters']
    (RUN/'abort.request').touch()
    mission_file, config_file = RUN/'waypoints-preview.yaml', RUN/'nav3d-live.yaml'
    if DUPLEX:
        config = load(config_file)
        if config['mission']['continuous'] is not False:
            raise ValueError('本次现场包须使用 main 已验证的逐站模式')
        config['tour']['enabled'] = True
        config_file = RUN/'nav3d-duplex.yaml'
        config_file.write_text(yaml.safe_dump(config, allow_unicode=True, sort_keys=False), encoding='utf-8')
        voice_mission = RUN/'waypoints-duplex.yaml'
        voice_rows = load(voice_mission)
        if (len(voice_rows['waypoints']) != len(waypoints)
                or any(dict(a, narration=b['narration']) != b for a, b in zip(waypoints, voice_rows['waypoints']))
                or dict(mission, waypoints=voice_rows['waypoints']) != voice_rows):
            raise ValueError('Duplex 任务的站点或导航数据与现场包不一致')
        mission_file = voice_mission
    return [
        'ros2', 'launch', 'g1_nav3d', 'navigation_ui.launch.py',
        f'map:={RUN/"terrain3d.yaml"}', f'pcd:={MAP}',
        f'config_file:={config_file}', f'g1_nav_params:={RUN/"nav2-live.yaml"}',
        f'mission_file:={mission_file}', f'bridge_config:={RUN/"bridge-live.yaml"}',
        f'localization_config:={RUN/"localization-structural.yaml"}',
        f'fastlio_config:={RUN/"mid360-localization.yaml"}', f'yaw_sign:={params["yaw_sign"]}',
        f'bag_directory:={RUN/"walk-bag"}', 'dry_run:=false', 'audio_enabled:=false',
        'auto_enable_motion:=false', 'prepare_walkrun_on_enable:=false',
        'start_lidar_bridge:=true', 'rviz:=false',
    ] + (['tour_backend:=duplex'] if DUPLEX else [])


def run(launch):
    node = rclpy.create_node('walk_full_loop_supervisor')
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    state = {}
    poses = deque(maxlen=100)
    seed = json.loads((RUN/'initialpose-01-d1.json').read_text(encoding='utf-8'))
    stations = load(RUN/'waypoints-preview.yaml')['waypoints']
    names = [item['name'].split()[0] for item in stations]
    target = stations[-1]
    arrivals = []
    navigation = load(RUN/'nav3d-live.yaml')['controller']
    from g1_nav3d.path_tracking import goal_arrival_config
    ready_to_stop = False
    started = False
    voice_client = None
    peak = {'hardware_max_mps': 0., 'odometry_max_mps': 0.}

    def set_state(name, value):
        state[name] = value
        state[name+'_at'] = time.monotonic()

    def on_pose(msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        sample = p.x, p.y, yaw
        if all(map(math.isfinite, sample)):
            set_state('pose', sample)
            poses.append((time.monotonic(), sample))

    def on_speed(name, twist):
        if all(map(math.isfinite, (twist.linear.x, twist.linear.y, twist.angular.z))):
            set_state(name, (twist.linear.x, twist.linear.y, twist.angular.z))
            if started:
                peak[name+'_max_mps'] = max(peak[name+'_max_mps'], abs(twist.linear.x))

    node.create_subscription(String, '/nav/bridge_status', lambda m: set_state('bridge', m.data), latched)
    node.create_subscription(String, '/localization/status',
                             lambda m: set_state('localization', json.loads(m.data)), latched)
    node.create_subscription(Odometry, '/localization', on_pose, qos_profile_sensor_data)
    node.create_subscription(Odometry, '/nav/odom',
                             lambda m: on_speed('odometry', m.twist.twist), qos_profile_sensor_data)
    node.create_subscription(Twist, '/nav/hardware_cmd_vel',
                             lambda m: on_speed('hardware', m), qos_profile_sensor_data)
    node.create_subscription(Bool, '/nav/healthy', lambda m: set_state('healthy', m.data),
                             qos_profile_sensor_data)
    node.create_subscription(PointCloud2, '/nav/obstacles',
                             lambda m: set_state('obstacles', m.width > 0 and bool(m.header.frame_id)),
                             qos_profile_sensor_data)
    node.create_subscription(String, '/nav3d/waypoint_state',
                             lambda m: set_state('waypoints', json.loads(m.data)), latched)
    node.create_subscription(String, '/nav3d/controller_status',
                             lambda m: set_state('controller', m.data), latched)
    node.create_subscription(Empty, '/nav3d/cancel', lambda m: set_state('cancelled', True), 10)
    initial = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    cancel = node.create_publisher(Empty, '/nav3d/cancel', 10)
    motion = node.create_client(SetBool, '/nav/enable_motion')
    start = node.create_client(Trigger, '/nav3d/waypoints/start')

    def fresh(name, maximum_age=.8):
        return time.monotonic()-state.get(name+'_at', -float('inf')) < maximum_age

    def check_wait(test, seconds, detail, *, allow_stop=False):
        deadline = time.monotonic()+seconds
        while time.monotonic() < deadline and rclpy.ok():
            if not allow_stop and (launch.poll() is not None or (RUN/'stop.request').exists()):
                raise RuntimeError('收到停车请求或导航进程退出')
            rclpy.spin_once(node, timeout_sec=.10)
            if test():
                return
        raise RuntimeError(detail)

    def service(client, request):
        if not client.wait_for_service(timeout_sec=2.):
            raise RuntimeError(f'服务不可用 {client.srv_name}')
        receipt = client.call_async(request)
        check_wait(receipt.done, 3., '服务回执超时', allow_stop=True)
        response = receipt.result()
        if response is None or not response.success:
            raise RuntimeError(response.message if response else '服务未返回有效回执')
        return response.message

    def valid_start():
        if not (fresh('pose') and fresh('healthy', .4) and state.get('healthy')
                and fresh('obstacles', .6) and state.get('obstacles')
                and fresh('bridge', 1.2) and state.get('bridge', '').startswith(BRIDGE_DISABLED)
                and fresh('hardware') and max(map(abs, state['hardware'])) < .001
                and fresh('odometry') and max(map(abs, state['odometry'])) < .12):
            return False
        recent = [pose for stamp, pose in poses if time.monotonic()-stamp < 1.5]
        return (len(recent) >= 5 and all(
            math.hypot(x-seed['x'], y-seed['y']) <= .30
            and abs(math.remainder(yaw-seed['yaw'], 2*math.pi)) <= math.radians(25.)
            for x, y, yaw in recent))

    result = 'preflight_failed'
    try:
        info('starting', stations=names, cruise_ceiling_mps=.30, dwell_seconds=None if DUPLEX else 3.,
             departure_gate='g1_sdk_guard' if DUPLEX else 'fixed_dwell',
             heading_alignment_stations=[name for name, item in zip(names, stations) if item.get('orientation')],
             path=str(RUN))
        check_wait(lambda: initial.get_subscription_count() >= 2 and fresh('odometry')
                   and state.get('localization', {}).get('state') == 'waiting_initial_pose'
                   and state.get('bridge', '').startswith(BRIDGE_DISABLED)
                   and (RUN/'walk-bag/walk-bag_0.db3').is_file(), 30.,
                   '501 / mode 0、里程计、定位或录包未就绪')
        pose = PoseWithCovarianceStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = node.get_clock().now().to_msg()
        pose.pose.pose.position.x, pose.pose.pose.position.y = seed['x'], seed['y']
        pose.pose.pose.orientation.z = math.sin(seed['yaw']/2)
        pose.pose.pose.orientation.w = math.cos(seed['yaw']/2)
        pose.pose.covariance[0] = pose.pose.covariance[7] = .04
        pose.pose.covariance[35] = .0685
        initial.publish(pose)
        check_wait(lambda: state.get('localization', {}).get('state') in ('initializing','accepted'),
                   8., '定位节点未收到 S 点初值')
        with (RUN/'stationary-preflight.log').open('w', encoding='utf-8') as log:
            preflight = subprocess.Popen(
                [sys.executable, '-u', str(RUN/'d1-stationary-preview.py'), str(RUN)],
                stdout=log, stderr=subprocess.STDOUT)
            try:
                check_wait(lambda: preflight.poll() is not None, 180., '全程静止预检超时')
            finally:
                if preflight.poll() is None:
                    preflight.terminate()
                    preflight.wait(timeout=5.)
        report = json.loads((RUN/'d1-stationary-preview.json').read_text(encoding='utf-8'))
        if preflight.returncode != 0 or report.get('state') != 'ok' or report.get('stations') != names or not (
                report.get('independent_structure') or {}).get('accepted'):
            raise RuntimeError('路线、转身或结构定位预检未通过')
        endpoint_errors = report['endpoint_errors_m']
        if len(endpoint_errors) != len(stations) or any(
                distance > goal_arrival_config(navigation, station['position'][:2],
                                               position_only=not station['orientation'])['goal_tolerance']
                for station, distance in zip(stations, endpoint_errors)):
            raise RuntimeError('实时路线的航点吸附超出对应位置容差')
        check_wait(valid_start, 6., 'S 点定位、停稳状态或 501 回执已失效')
        if DUPLEX:
            check_wait(lambda: duplex_ready(idle=True), 30., 'Duplex 导航、遥控器或机身播放回执未就绪')
        recent_pose = state['pose']
        info('preflight_passed', route_m=report['route_length_m'],
             start_position_error_m=math.dist(recent_pose[:2], [seed['x'], seed['y']]),
             start_yaw_error_deg=math.degrees(abs(math.remainder(recent_pose[2]-seed['yaw'],2*math.pi))),
             min_guard_surplus_m=report['min_guard_surplus_m'])
        print('确认全程通道可用并手持 R3 后，输入 START 发车。', flush=True)
        check_wait(lambda: bool(select.select([sys.stdin], [], [], 0.)[0]),
                   120., '现场发车确认超时')
        if sys.stdin.readline().strip() != 'START':
            raise RuntimeError('现场取消发车')
        if not valid_start() or time.time()-report['time'] > 120.:
            raise RuntimeError('发车确认时定位或健康检查已失效')
        if DUPLEX and not duplex_ready(idle=True):
            raise RuntimeError('发车确认时 Duplex 连接已失效')
        state.pop('cancelled', None)
        # A failed reply does not prove the arm request failed to reach the bridge.
        ready_to_stop = True
        service(motion, SetBool.Request(data=True))
        check_wait(lambda: fresh('bridge', 1.2) and state.get('bridge', '').startswith('live ')
                   and 'disabled' not in state['bridge'] and 'error' not in state['bridge'],
                   5., '速度桥未返回启用回执')
        started = True
        if DUPLEX:
            key = re.search(r'^DUPLEX_API_KEY=(\S+)$', Path('/run/duplex-api.env').read_text(encoding='utf-8'),
                            re.MULTILINE)
            if not key:
                raise RuntimeError('本地 Duplex API Key 缺失')
            with (RUN/'duplex-events.jsonl').open('w', encoding='utf-8') as out, \
                    (RUN/'duplex-client.err.log').open('w', encoding='utf-8') as err:
                voice_client = subprocess.Popen(
                    [os.environ['G1_EXPO_NODE'], str(Path(__file__).with_name('duplex-tour.cjs'))],
                    stdout=out, stderr=err, env=dict(os.environ, DUPLEX_API_KEY=key[1]))
        else:
            service(start, Trigger.Request())
        info('moving', bridge=state.get('bridge'))
        deadline = time.monotonic()+1200.
        last_sample = 0.
        last_passed = 0
        last_audio_check = 0.
        running_states = ('running', 'settling', 'draft', 'completed')
        if DUPLEX:
            running_states += ('playing', 'audio_settling')
        while time.monotonic() < deadline and launch.poll() is None and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.10)
            now = time.monotonic()
            waypoints = state.get('waypoints', {})
            index = waypoints.get('index', 0) if fresh('waypoints', 1.5) else last_passed
            if fresh('pose') and type(index) is int and index == last_passed+1 and index <= len(stations):
                item = stations[index-1]
                xy_yaw = state['pose']
                yaw_error = None
                if item.get('orientation') is not None:
                    x, y, z, w = item['orientation']
                    goal_yaw = math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
                    yaw_error = abs(math.degrees(math.remainder(xy_yaw[2]-goal_yaw, 2*math.pi)))
                arrival = dict(station=names[index-1], completed=index, total=len(stations),
                               position_error_m=math.dist(xy_yaw[:2], item['position'][:2]),
                               heading_deg=math.degrees(xy_yaw[2]),
                               yaw_error_deg=yaw_error)
                arrivals.append(arrival)
                info('station_completed', **arrival)
                last_passed = index
            if fresh('waypoints', 1.5) and waypoints.get('state') == 'completed':
                if last_passed != len(stations):
                    raise RuntimeError('任务结束时缺少全部航点回执')
                result = 'completed'
                break
            if (RUN/'stop.request').exists() or state.get('cancelled'):
                raise RuntimeError('收到停车或取消请求')
            if not fresh('healthy', 1.) or not state.get('healthy', True) or not fresh('pose', 1.):
                raise RuntimeError('定位或导航健康失效')
            if not fresh('bridge', 1.8) or any(
                    word in state.get('bridge', '') for word in ('disabled','sdk_error','trial_limit')):
                raise RuntimeError('速度桥已停止或失去状态回执')
            if waypoints.get('state') not in running_states:
                raise RuntimeError(waypoints.get('message') or '航点任务中止')
            if voice_client is not None and now-last_audio_check >= 1.:
                last_audio_check = now
                if voice_client.poll() not in (None, 0) or not duplex_ready():
                    raise RuntimeError('Duplex 播放或导航连接异常，已停止导览')
            if now-last_sample >= .5:
                info('sample', pose=state.get('pose'), controller=state.get('controller'),
                     station=waypoints.get('index'), bridge=state.get('bridge'),
                     hardware=state.get('hardware'), odometry=state.get('odometry'))
                last_sample = now
        if result != 'completed':
            raise RuntimeError('闭环任务超时或导航进程提前结束')
    except (Exception, KeyboardInterrupt) as err:
        result = 'stopped' if ready_to_stop else 'preflight_failed'
        info(result, reason=str(err) or '现场中断', bridge=state.get('bridge'),
             controller=state.get('controller'), localization=state.get('localization'))
    finally:
        cancel.publish(Empty())
        confirmed = False
        try:
            if ready_to_stop:
                service(motion, SetBool.Request(data=False))
            check_wait(lambda: fresh('bridge', 1.2) and 'live disabled' in state.get('bridge', '')
                       and fresh('hardware') and max(map(abs, state['hardware'])) < .001,
                       4., '未收到速度桥禁用及零速回执', allow_stop=True)
            confirmed = True
        except RuntimeError as err:
            info('stop_receipt_missing', reason=str(err))
        if voice_client is not None:
            if result == 'completed':
                try:
                    if voice_client.wait(timeout=8.) != 0:
                        result = 'stopped'
                except subprocess.TimeoutExpired:
                    result = 'stopped'
                if result != 'completed':
                    info('duplex_finish_missing', reason='缺少 F2 播完后的 Duplex 完成回执')
            if voice_client.poll() is None:
                voice_client.terminate()
                try:
                    voice_client.wait(timeout=3.)
                except subprocess.TimeoutExpired:
                    voice_client.kill()
                    voice_client.wait()
        endpoint = state.get('pose')
        summary = {
            'state': result, 'stop_confirmed': confirmed, 'last_pose': endpoint, **peak,
            'controller': state.get('controller'), 'waypoint': target['name'],
            'distance_to_finish_m': math.dist(endpoint[:2], target['position'][:2]) if endpoint else None,
            'station_arrivals': arrivals,
        }
        (RUN/'trial-result.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2)+'\n',
                                             encoding='utf-8')
        info('finished', **summary)
        node.destroy_node()
    return result == 'completed' and confirmed


def main():
    with (RUN/'navigation.log').open('w', encoding='utf-8') as output:
        launch = subprocess.Popen(initialize(), stdout=output, stderr=subprocess.STDOUT, start_new_session=True)
        # Keep the ROS context open long enough to confirm zero after Ctrl+C.
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        try:
            return 0 if run(launch) else 1
        finally:
            rclpy.shutdown()
            if launch.poll() is None:
                os.killpg(launch.pid, signal.SIGINT)
            try:
                launch.wait(timeout=18.)
            except subprocess.TimeoutExpired:
                os.killpg(launch.pid, signal.SIGTERM)
                launch.wait(timeout=8.)


if __name__ == '__main__':
    raise SystemExit(main())
