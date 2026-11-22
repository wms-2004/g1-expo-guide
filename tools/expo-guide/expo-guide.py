#!/usr/bin/env python3
"""PC2 launcher for the fixed exhibition guide. The manual session owns audio only."""
import argparse
from contextlib import contextmanager
from datetime import datetime
import json
import math
from pathlib import Path
import shutil
import subprocess
import sys
import time
import uuid
import wave

import yaml


DIAGNOSTICS = Path.home() / 'g1-humble-20261117-d4911f/nav_ws/diagnostics'
TEMPLATE = DIAGNOSTICS / 'guide-expo-20261122-broadcast050-fixed-s'
STATE = Path.home() / '.local/state/g1-expo-guide'
IMAGE = 'g1-humble-pc2:f5839eb-20261117'
LEGACY = 'guide-expo-20261122-broadcast050'
AUTO_FILES = (
    'bridge-live.yaml', 'clearance-review.json', 'd1-stationary-preview.py', 'entry.sh',
    'guide_mission_check.py', 'guide-preview.launch.py', 'guide-preview.rviz',
    'initialpose-01-d1.json', 'localization-structural.yaml', 'nav2-live.yaml',
    'nav3d-fixed.launch.py', 'nav3d-live.yaml', 'offline-route.json', 'path_tracking.py',
    'run.sh', 'supervisor.py', 'terrain3d.npz', 'terrain3d.yaml',
)
PLAY_ORDER = ['S'] + [f'{letter}{number}' for letter in 'ABCDEF' for number in (1, 2)]
RETURN = 'S前等待点'


def read_json(path):
    return json.loads(path.read_text(encoding='utf-8'))


def write_json(path, data):
    temp = path.with_name(f'.{path.name}.{uuid.uuid4().hex}.tmp')
    temp.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) + '\n', encoding='utf-8')
    temp.replace(path)


def events(path, tail=None):
    if not path.is_file():
        return []
    out = []
    with path.open('rb') as file:
        if tail and file.seek(0, 2) > tail:
            file.seek(-tail, 2)
            file.readline()
        else:
            file.seek(0)
        for row in file:
            try:
                out.append(json.loads(row))
            except ValueError:
                continue
    return out


def mission_at(path):
    return yaml.safe_load((path / 'waypoints-preview.yaml').read_text(encoding='utf-8'))


def station_id(point):
    return point['name'].split()[0]


def check_template(template, automatic=True):
    mission = mission_at(template)
    if [station_id(point) for point in mission['waypoints']] != PLAY_ORDER + [RETURN]:
        raise ValueError('固定版站点顺序不一致')
    seed = None
    if automatic:
        for name in AUTO_FILES:
            if not (template / name).is_file():
                raise ValueError(f'固定版缺少 {name}')
        seed = read_json(template / 'initialpose-01-d1.json')
        if mission['waypoints'][0]['position'][:2] != [seed['x'], seed['y']]:
            raise ValueError('开场航点和定位初值需要使用同一个 S 点')
    for stage in mission['waypoints'][:-1]:
        name = station_id(stage)
        if Path(stage.get('audio', '')).name != f'{name}.wav':
            raise ValueError(f'{name} 音频与站点不匹配')
        with wave.open(str(template / 'audio' / f'{name}.wav')) as audio:
            if (audio.getframerate(), audio.getsampwidth(), audio.getnchannels()) != (16000, 2, 1) or not audio.getnframes():
                raise ValueError(f'{name} WAV 格式不符合 G1 扬声器要求')
    return mission, seed


def dock(*args, capture=False):
    return subprocess.run(['sudo', 'docker', *args], capture_output=capture, text=True, check=True)


def running_names():
    return set(dock('ps', '--format', '{{.Names}}', capture=True).stdout.splitlines())


def is_auto(run):
    return run.name == LEGACY or run.name.startswith('guide-expo-broadcast050-auto-')


def current_run():
    pointer = STATE / 'current.json'
    if not pointer.exists():
        return None
    name = read_json(pointer)['run']
    if Path(name).name != name or not name.startswith('guide-expo-broadcast050-'):
        raise ValueError('运行指针无效')
    return DIAGNOSTICS / name


@contextmanager
def session_lock(name, blocking):
    import fcntl
    STATE.mkdir(parents=True, exist_ok=True)
    with (STATE / name).open('a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | (0 if blocking else fcntl.LOCK_NB))
        except BlockingIOError as exc:
            raise ValueError('已有启动或切换指令在执行') from exc
        yield


def container(run):
    return f'g1-{run.name}'


def cancel_launch(run):
    with session_lock('departure.lock', blocking=True):
        (run / 'handoff-block.request').touch()
        (run / 'abort.request').touch()
        for name in ('d1-depart.request', 'd1-preflight-approved'):
            (run / name).unlink(missing_ok=True)


def disable(run):
    """Get a fresh disabled acknowledgement before handing control to the R3 operator."""
    log = run / 'telemetry.jsonl'
    bridge = [row for row in events(log, 90000) if row.get('event') == 'bridge']
    last_seen = bridge[-1].get('t', -1.) if bridge else -1.
    cancel_launch(run)
    if container(run) not in running_names():
        return
    deadline = time.monotonic() + 10.
    while time.monotonic() < deadline:
        (run / 'abort.request').touch()
        bridge = [row for row in events(log, 90000) if row.get('event') == 'bridge']
        if (bridge and time.time() - log.stat().st_mtime < 2.
                and bridge[-1].get('t', -1.) > last_seen
                and bridge[-1]['status'].startswith('live disabled ')):
            print('已收到自动速度桥关闭回执。', flush=True)
            (run / 'stop.request').touch()
            if container(run) in running_names():
                try:
                    dock('stop', '-t', '8', container(run), capture=True)
                except subprocess.CalledProcessError:
                    if container(run) in running_names():
                        raise
            return
        time.sleep(.25)
    # A wedged subscriber can leave the process alive; terminate the known container
    # while retaining the abort marker. Never treat a missing receipt as safe handoff.
    dock('stop', '-t', '5', container(run), capture=True)
    raise ValueError('自动容器已停止，但未收到速度桥回执。请先用 R3 确认机器人停稳，再单独重进手动模式。')


def stop_previous(previous, allow_active):
    names = running_names()
    if previous and container(previous) in names:
        if is_auto(previous):
            if not allow_active and not (previous / 'abort.request').exists():
                raise ValueError('已有自动任务正在运行。可先用 stop 停车，或用 manual 接管。')
            disable(previous)
        else:
            dock('stop', '-t', '8', container(previous), capture=True)
    names = running_names()
    legacy = DIAGNOSTICS / LEGACY
    if container(legacy) in names:
        if not (legacy / 'abort.request').exists():
            raise ValueError('历史导览任务仍在运行，请先停车。')
        disable(legacy)
    foreign = [name for name in running_names() if name.startswith(('g1-guide-expo-', 'g1-expo-voice'))]
    if foreign:
        raise ValueError('请先关闭另一个导览会话：' + ', '.join(sorted(foreign)))


def auto_played(run):
    records = events(run / 'telemetry.jsonl')
    finished = {row.get('request_id') for row in records if row.get('event') == 'audio_status'
                and row.get('state') == 'finished' and row.get('dry_run') is False}
    started = [row for row in records if row.get('event') == 'audio_status'
               and row.get('state') == 'playing' and row.get('dry_run') is False]
    played = set()
    for row in records:
        if row.get('event') != 'waypoints' or row.get('state') != 'playing':
            continue
        nearby = [audio for audio in started if abs(audio['t'] - row['t']) <= 2.]
        if nearby and min(nearby, key=lambda audio: abs(audio['t'] - row['t'])).get('request_id') in finished:
            played.add(Path(row['message'].rsplit('：', 1)[-1]).stem)
    return played.intersection(PLAY_ORDER)


def unplayed(previous):
    if not previous:
        return list(PLAY_ORDER)
    if is_auto(previous):
        done = auto_played(previous)
        if not ((previous / 'actual-depart.consumed').exists() or any(
                row.get('event') == 'drive_started'
                for row in events(previous / 'd1-resume-checkpoints.jsonl'))):
            return list(PLAY_ORDER)
    else:
        session = read_json(previous / 'manual-session.json')
        done = {row['station'] for row in events(previous / 'manual-progress.jsonl') if row.get('event') == 'finished'}
        return [station for station in session['order'] if station not in done]
    return [station for station in PLAY_ORDER if station not in done]


def stage(kind, mission):
    stamp = datetime.now().strftime('%Y%m%d-%H%M%S')
    run = DIAGNOSTICS / f'guide-expo-broadcast050-{kind}-{stamp}-{uuid.uuid4().hex[:5]}'
    run.mkdir()
    (run / 'abort.request').touch()
    if kind == 'auto':
        for name in AUTO_FILES:
            shutil.copy2(TEMPLATE / name, run / name)
    shutil.copytree(TEMPLATE / 'audio', run / 'audio')
    for point in mission['waypoints']:
        if point.get('audio'):
            clip = Path(point['audio']).name
            point['audio'] = f'/home/unitree/nav_ws/diagnostics/{run.name}/audio/{clip}'
    (run / 'waypoints-preview.yaml').write_text(
        yaml.safe_dump(mission, sort_keys=False, allow_unicode=True), encoding='utf-8')
    if kind == 'manual':
        shutil.copy2(Path(__file__), run / 'expo-guide.py')
    return run


def point_margin(x, y, review):
    margins = []
    for (a, b), limit in zip(review['rails'], review['per_rail_center_guard_m']):
        dx, dy = b[0]-a[0], b[1]-a[1]
        fraction = min(1., max(0., ((x-a[0])*dx+(y-a[1])*dy)/(dx*dx+dy*dy)))
        margins.append(math.hypot(x-a[0]-fraction*dx, y-a[1]-fraction*dy)-limit)
    return min(margins)


def authorize(run):
    receipt = read_json(run / 'd1-stationary-preview.json')
    seed = read_json(run / 'initialpose-01-d1.json')
    data = events(run / 'telemetry.jsonl', 170000)
    bridge = [row for row in data if row.get('event') == 'bridge']
    poses = [row for row in data if row.get('event') == 'pose']
    review = read_json(run / 'clearance-review.json')
    recent = poses[-20:]
    coherent = receipt['state'] == 'ok' and 0. <= time.time()-receipt['time'] < 120.
    coherent &= receipt.get('independent_structure', {}).get('accepted') is True
    coherent &= receipt.get('last_accepted', {}).get('state') == 'accepted'
    coherent &= receipt['stations'] == PLAY_ORDER + [RETURN] and len(receipt['turn_clearance']) == 13
    coherent &= all(item['accepted'] for item in receipt['turn_clearance'].values())
    coherent &= receipt['min_guard_surplus_m'] >= 0. and receipt['route_start_error_m'] <= .20
    coherent &= math.dist(receipt['pose_xy'], [seed['x'], seed['y']]) <= .30
    coherent &= bool(bridge and bridge[-1]['status'].startswith('live disabled fsm=501 mode=0 sdk_ret=0'))
    coherent &= (len(recent) == 20 and time.time()-(run / 'telemetry.jsonl').stat().st_mtime < 2.
                 and all(math.dist([row['x'], row['y']], receipt['pose_xy']) < .15
                         and point_margin(row['x'], row['y'], review) > .15 for row in recent))
    with session_lock('departure.lock', blocking=True):
        coherent &= ((run / 'abort.request').is_file() and not (run / 'stop.request').exists()
                     and not (run / 'handoff-block.request').exists())
        if not coherent:
            raise ValueError('本次预检已过期，或 S 点位姿、入口净空发生变化。保持原地检查后重跑 auto。')
        (run / 'd1-preflight-approved').open('x').close()
        (run / 'd1-depart.request').open('x').close()


def auto(preview_only):
    mission, _ = check_template(TEMPLATE)
    subprocess.run(['sudo', '-v'], check=True)
    with session_lock('startup.lock', blocking=False):
        stop_previous(current_run(), allow_active=False)
        run = stage('auto', mission)
        write_json(STATE / 'current.json', {'run': run.name})
        armed = False
        try:
            subprocess.run(['bash', str(run / 'run.sh')], check=True)
            runtime = f'/home/unitree/nav_ws/diagnostics/{run.name}'
            # Source the same ROS environment that produced the validated field run.
            dock('exec', '-i', container(run), '/bin/bash', '-c',
                 'set -e; cd /home/unitree/nav_ws; source ./localization_env.sh; '
                 'exec python3 -u "$1/d1-stationary-preview.py" "$1"', 'bash', runtime)
            if preview_only:
                print('预检通过，速度桥关闭。', flush=True)
                return
            print('预检通过。观众可留在观展区。请确认通道、S 点转身范围留空，R3 在手。')
            if input('输入 START 开始这轮导览，直接回车退出预检：').strip() != 'START':
                return
            authorize(run)
            deadline = time.monotonic()+12.
            while time.monotonic() < deadline:
                records = events(run / 'd1-resume-checkpoints.jsonl')
                if records and records[-1]['event'] == 'drive_started':
                    armed = True
                    print(f'导览已启动。运行记录：{run}')
                    return
                if records and records[-1]['event'] == 'drive_stopped':
                    raise ValueError(f"发车失败：{records[-1].get('reason')}")
                time.sleep(.15)
            raise ValueError('等待发车回执超时。已请求停车。')
        finally:
            if not armed:
                cancel_launch(run)


def ack_record(run, record):
    with (run / 'manual-progress.jsonl').open('a', encoding='utf-8') as file:
        file.write(json.dumps(dict(record, time=time.time()), ensure_ascii=False) + '\n')


def manual(first):
    mission, _ = check_template(TEMPLATE, automatic=False)
    subprocess.run(['sudo', '-v'], check=True)
    with session_lock('startup.lock', blocking=False):
        previous = current_run()
        stop_previous(previous, allow_active=True)
        order = PLAY_ORDER[PLAY_ORDER.index(first):] if first in PLAY_ORDER else (
            [] if first == RETURN else unplayed(previous))
        run = stage('manual', mission)
        write_json(run / 'manual-session.json', {'order': order})
        write_json(STATE / 'current.json', {'run': run.name})
        run_manual_container(run, order)


def run_manual_container(run, order):
    if not order:
        print('各站已经播完。请用 R3 沿返程通道到 S 前等待点并停车。')
        return
    workspace = str(DIAGNOSTICS.parent)
    runtime = f'/home/unitree/nav_ws/diagnostics/{run.name}'
    dock('run', '--rm', '--pull', 'never', '--init', '-it', '--network', 'host',
         '--shm-size=128m', '--security-opt', 'no-new-privileges', '--cap-drop', 'ALL',
         '--user', '1000:1000', '--env', 'HOME=/home/unitree', '--env', 'ROS_DOMAIN_ID=186',
         '--env', 'ROS_LOCALHOST_ONLY=1', '--env', 'PYTHONDONTWRITEBYTECODE=1',
         '--mount', f'type=bind,src={workspace},dst=/home/unitree/nav_ws',
         '--name', container(run), '--workdir', '/home/unitree/nav_ws', '--entrypoint',
         '/bin/bash', IMAGE, '-c',
         'set -e; source ./localization_env.sh; '
         './install/g1_velocity_bridge/lib/g1_velocity_bridge/nav_waypoint_audio '
         '--ros-args -p network_interface:=eth0 -p dry_run:=false >"$1/audio-node.log" 2>&1 & '
         'player=$!; trap \'kill -TERM "$player" 2>/dev/null || true; wait "$player" || true\' EXIT; '
         'python3 -u "$1/expo-guide.py" _audio "$1"', 'bash', runtime)


def audio_only(run):
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import String

    mission = {station_id(p): p for p in mission_at(run)['waypoints']}
    order = read_json(run / 'manual-session.json')['order']
    rclpy.init()
    node = rclpy.create_node('g1_expo_manual_audio')
    pub = node.create_publisher(String, '/nav3d/audio/request', 10)
    ready, response = 0., {}
    request = None

    def register(msg):
        nonlocal ready
        item = json.loads(msg.data)
        if item.get('event') == 'ready' and item.get('dry_run') is False:
            ready = time.monotonic()
        elif (request and item.get('request_id') == request['request_id']
              and item.get('token') == request['token'] and item.get('dry_run') is False):
            response.update(item)

    qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(String, '/nav3d/audio/status', register, qos)
    try:
        for station in order:
            info = mission[station]
            while True:
                pos = info['position']
                q = info['orientation']
                yaw = math.degrees(math.atan2(2*(q[3]*q[2]+q[0]*q[1]), 1-2*(q[1]**2+q[2]**2)))
                print(f"\n{info['name']}  参考站位 ({pos[0]:.2f}, {pos[1]:.2f})  朝向 {yaw:.0f}°")
                key = input('请用 R3 到站、面向观众、停稳后按 Enter 播放。输入 q 退出：').strip().lower()
                if key == 'q':
                    return
                if key:
                    continue
                deadline = time.monotonic()+5.
                while time.monotonic() < deadline and (time.monotonic()-ready > 2. or not pub.get_subscription_count()):
                    rclpy.spin_once(node, timeout_sec=.15)
                if time.monotonic()-ready > 2. or not pub.get_subscription_count():
                    print('音频节点未就绪。本站未记为完成，确认后重试。', flush=True)
                    continue
                filename = info['audio']
                with wave.open(filename) as wav:
                    duration = wav.getnframes()/wav.getframerate()
                request = dict(action='play', token=time.time_ns(), request_id=uuid.uuid4().hex, file=filename)
                response.clear()
                pub.publish(String(data=json.dumps(request)))
                deadline = time.monotonic()+duration+12.
                while rclpy.ok() and time.monotonic() < deadline and response.get('event') not in ('finished','error','stopped'):
                    rclpy.spin_once(node, timeout_sec=.15)
                if response.get('event') == 'finished':
                    ack_record(run, dict(event='finished', station=station, request_id=request['request_id']))
                    request = None
                    print(f'{station} 播放完成。', flush=True)
                    break
                pub.publish(String(data=json.dumps(dict(request, action='stop'))))
                ack_record(run, dict(event='incomplete', station=station, receipt=response.get('event')))
                request = None
                print('未收到播放完成回执。本站未记为完成，确认后重试。', flush=True)
        print('\n所有剩余讲解均已播完。请用 R3 回到 S 前等待点并停稳。')
    finally:
        if request and rclpy.ok():
            pub.publish(String(data=json.dumps(dict(request, action='stop'))))
            rclpy.spin_once(node, timeout_sec=.2)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def status():
    run = current_run()
    if not run:
        print('尚无通过快捷入口启动的导览。')
        return
    print(f'会话：{run}')
    telemetry = events(run / 'telemetry.jsonl', 250000)
    for key in ('bridge', 'waypoints'):
        rows = [row for row in telemetry if row.get('event') == key]
        if rows:
            print(rows[-1].get('status') or rows[-1].get('message'))
    checkpoints = events(run / 'd1-resume-checkpoints.jsonl')
    if checkpoints:
        print('最近执行回执：', checkpoints[-1].get('reason', checkpoints[-1]['event']))
    if not is_auto(run):
        print('手动模式无自动运控进程。')
    print('未播站点：', '、'.join(unplayed(run)) or '全部播完')


def main():
    parser = argparse.ArgumentParser(description='G1 展厅固定版导览')
    commands = parser.add_subparsers(dest='command', required=True)
    commands.add_parser('check', help='检查固定配置和 13 份音频')
    run = commands.add_parser('auto', help='预检后启动完整固定播报')
    run.add_argument('--preview-only', action='store_true', help='预检结束后继续保持停车')
    fallback = commands.add_parser('manual', help='关闭自动链路，R3 到站后顺序播报')
    fallback.add_argument('--from', dest='first', choices=PLAY_ORDER+[RETURN])
    commands.add_parser('status', help='查看当前航点和播报进度')
    commands.add_parser('stop', help='结束运行并关闭自动速度桥')
    worker = commands.add_parser('_audio', help=argparse.SUPPRESS)
    worker.add_argument('folder', type=Path)
    args = parser.parse_args()
    if args.command == 'check':
        _, seed = check_template(TEMPLATE)
        print('固定版配置和 13 份语音通过检查。S 点', seed)
    elif args.command == 'auto':
        auto(args.preview_only)
    elif args.command == 'manual':
        manual(args.first)
    elif args.command == 'status':
        status()
    elif args.command == 'stop':
        run = current_run()
        if run:
            subprocess.run(['sudo', '-v'], check=True)
            if is_auto(run):
                disable(run)
            elif container(run) in running_names():
                dock('stop', '-t', '8', container(run), capture=True)
        print('快捷导览会话已结束。')
    else:
        audio_only(args.folder)


if __name__ == '__main__':
    try:
        main()
    except (ValueError, OSError, subprocess.SubprocessError, EOFError) as exc:
        print(f'未完成：{exc}', file=sys.stderr)
        sys.exit(1)
    except KeyboardInterrupt:
        print('\n已退出。')
        sys.exit(130)
