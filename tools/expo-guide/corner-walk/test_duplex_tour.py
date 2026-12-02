"""Run the integrated headless tour with ROS, recorded station text and a fake speaker."""

from contextlib import ExitStack
import json
import os
from pathlib import Path
import subprocess
import sys
import threading
from unittest.mock import Mock

import pytest
import yaml


ROOT = Path(__file__).resolve().parents[3]
RELEASE = Path(__file__).resolve().parent
pytestmark = pytest.mark.skipif(
    not (os.environ.get('G1_EXPO_OFFLINE_VOICE_STAGE') and os.environ.get('G1_EXPO_OFFLINE_MISSION')
         and os.environ.get('ROS_LOCALHOST_ONLY') == '1' and os.environ.get('ROS_DOMAIN_ID', '0') != '0'),
    reason='Requires an isolated ROS domain and the offline voice fixtures')


@pytest.mark.parametrize('fail_at', [None, 6], ids=['all-13-stops', 'speaker-failure-at-c2'])
def test_duplex_rolling_tour(tmp_path, monkeypatch, fail_at):
    stage = Path(os.environ['G1_EXPO_OFFLINE_VOICE_STAGE'])
    for folder in (ROOT/'src/g1_nav3d/test', stage/'duplex', stage/'duplex/tools'):
        monkeypatch.syspath_prepend(str(folder))
    from test_continuous_route_ros import MissionHarness
    from g1_nav3d.duplex_bridge_node import DuplexBridge
    from g1_nav3d.duplex_media import SoftwareMediaClient
    from g1_nav3d.duplex_native_audio import NativePcmDevice
    from breakpoint_diagnostics import DIAGNOSTICS
    from g1_ros_lab import create_server
    from robot_audio import RobotAudioHub
    from route_finish import ROUTE_FINISH_TEXT
    from sentence_audio import cache_name, profile, sentences
    from test_g1_headless_ros import ReplayUpstream, reply, server

    rows = yaml.safe_load(Path(os.environ['G1_EXPO_OFFLINE_MISSION']).read_text(encoding='utf-8'))['waypoints']
    assert len(rows) == 13 and rows[-1]['name'].split()[0] == 'F2'
    (tmp_path/'mission.yaml').write_text(yaml.safe_dump(dict(frame_id='map', waypoints=rows)), encoding='utf-8')
    cache = tmp_path/'pcm'
    cache.mkdir()
    for row in rows:
        for sentence in sentences(row['narration']):
            (cache/cache_name(sentence, profile({}))).write_bytes(b'\x12\x00' * 4800)

    class FieldReplay(ReplayUpstream):
        def recv_text(self):
            # Precomposed narration needs no cloud events between welcome and F2.
            return self.incoming.get(timeout=180)

    monkeypatch.setattr(server, 'STATE', server.DemoState())
    monkeypatch.setattr(server, 'AsyncWebSocketClient', FieldReplay)
    monkeypatch.setattr(DIAGNOSTICS, 'path', tmp_path/'breakpoint.jsonl')
    robot = MissionHarness(tmp_path, monkeypatch, continuous=False, tour_enabled=True, duplex_control=True)
    client = None
    try:
        with ExitStack() as stack:
            robot.manager.stop_dwell = 3.
            robot.velocity[:] = 0.
            bridge = DuplexBridge()
            robot.executor.add_node(bridge)
            robot.nodes += (bridge,)
            http = stack.enter_context(create_server(robot, 0))
            http.robot_audio = RobotAudioHub(g1_live=True)
            http.sentence_audio_cache = cache
            thread = threading.Thread(target=http.serve_forever, daemon=True)
            thread.start()
            stack.callback(http.shutdown)
            address = f'127.0.0.1:{http.server_port}'
            bridge.start_link(f'ws://{address}/api/robot/navigation', http.robot_token)
            speaker = Mock(dry_run=False)
            device = NativePcmDevice(speaker, tail_ms=200)
            stack.enter_context(SoftwareMediaClient(f'ws://{address}/api/robot/audio', http.robot_token,
                device=device, capture_ready=lambda: True, read_ptt_events=lambda _limit: []))
            robot.wait(lambda: http.robot_navigation.status()['ready'] and http.robot_audio.status()['ready'])
            assert not robot.action('start').success

            events = tmp_path/'events.jsonl'
            errors = tmp_path/'client.err'
            with events.open('wb') as out, errors.open('wb') as err:
                client = subprocess.Popen([os.environ['G1_EXPO_OFFLINE_NODE'], str(RELEASE/'duplex-tour.cjs')],
                    stdout=out, stderr=err, env=dict(os.environ, DUPLEX_API_KEY='offline-replay',
                        G1_EXPO_DUPLEX_STAGE=str(stage), G1_EXPO_DUPLEX_HTTP=f'http://{address}'))
            robot.wait(lambda: bool(server.STATE.sessions))
            session = next(iter(server.STATE.sessions.values()))
            robot.wait(lambda: session.tour_start_prompt is not None)
            assert not robot.single_goals
            reply(session.ws, 'welcome')
            for i, waypoint in enumerate(rows):
                robot.wait(lambda: len(robot.single_goals) == i + 1)
                if i == fail_at:
                    speaker.write.side_effect = OSError('offline speaker failure')
                robot.reached_pub.publish(robot.single_goals[i])
                robot.wait(lambda: (session.guide_arrival or {}).get('material', {}).get('station') == waypoint['name'])
                assert len(robot.single_goals) == i + 1
                if i == fail_at:
                    robot.wait(lambda: client.poll() is not None)
                    assert client.returncode == 1 and 'G1 播放失败' in errors.read_text(encoding='utf-8')
                    robot.spin(1.)
                    assert len(robot.single_goals) == i + 1
                    assert robot.manager.queue.index == i and robot.manager.queue.state == 'playing'
                    assert robot.action('cancel').success
                    robot.wait(lambda: not robot.manager.queue.active)
                    return
                robot.wait(lambda: f'wp-{i}' in session.tour.state.snapshot().completed_station_ids)
            robot.wait(lambda: client.poll() is not None)
            assert client.returncode == 0, errors.read_text(encoding='utf-8')
            trace = [json.loads(line) for line in events.read_text(encoding='utf-8').splitlines()]
            assert trace[-1]['type'] == 'full_route_passed'
            assert len(robot.single_goals) == 13 and not robot.manager.queue.active
            assert robot.manager.queue.state == 'completed'
            assert session.tour.state.snapshot().current_station.id == 'wp-12'
            assert ROUTE_FINISH_TEXT not in session.ws.spoken_texts
            assert [entry['station'] for entry in trace if entry['type'] == 'local.tour_arrival'] == [
                row['name'] for row in rows]
            assert sum(entry.get('playback') == 'tail_elapsed' for entry in trace) == 62  # welcome + 61 clips
            for left, right in zip(rows, rows[1:]):
                done = next(entry for entry in trace if entry['type'] == 'local.tour_state'
                            and entry.get('phase') == 'waiting_next' and entry.get('station') == left['name'])
                travel = next(entry for entry in trace if entry['type'] == 'local.tour_state'
                              and entry.get('phase') == 'travelling' and entry.get('target') == right['name'])
                assert trace.index(done) < trace.index(travel)
    finally:
        if client is not None and client.poll() is None:
            client.terminate()
            client.wait(timeout=8)
        robot.close()
