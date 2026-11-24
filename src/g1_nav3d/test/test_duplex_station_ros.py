"""Exercise the Duplex bridge and per-waypoint stop gate in isolated ROS 2."""

import json

import pytest
import yaml

from test_continuous_route_ros import MissionHarness, pytestmark


@pytest.fixture
def station_lab(tmp_path, monkeypatch):
    route = [dict(position=[x, 3., 0.], orientation=[0., 0., 0., 1.],
                  name=name, narration='测试讲稿')
             for x, name in [(2.5, '第一站'), (4., '第二站')]]
    (tmp_path / 'mission.yaml').write_text(
        yaml.safe_dump(dict(frame_id='map', waypoints=route)), encoding='utf-8')
    robot = MissionHarness(tmp_path, monkeypatch, tour_enabled=True,
                           continuous=False, duplex_control=True)
    from g1_nav3d.duplex_bridge_node import DuplexBridge

    bridge = DuplexBridge()
    robot.executor.add_node(bridge)
    robot.nodes += (bridge,)
    original_feed = robot.feed
    connected = [True]
    owner = 'test-duplex-owner'

    def feed():
        if connected[0]:
            bridge.refresh_lease(owner, [])
        original_feed()

    robot.feed = feed
    try:
        robot.wait(bridge.supports_duplex)
        yield robot, bridge, owner, connected
    finally:
        robot.close()


def request(bridge, owner, operation, station, navigation, **fields):
    command_id = f'{operation}-{navigation}'
    bridge.refresh_lease(owner, [dict(
        id=command_id, operation=operation, station_id=station,
        navigation_id=navigation, **fields)])
    return command_id


def result_for(bridge, command_id, accepted):
    return any(r['id'] == command_id and r['accepted'] is accepted for r in bridge.out_results)


def begin(robot, bridge, owner):
    assert not robot.action('start').success
    stale = request(bridge, owner, 'start', 'wp-0', 'stale', draft_revision='old')
    robot.wait(lambda: result_for(bridge, stale, False))
    assert not robot.single_goals

    command = request(bridge, owner, 'start', 'wp-0', 'first',
                      draft_revision=bridge.manager['draft_revision'])
    robot.wait(lambda: len(robot.single_goals) == 1 and result_for(bridge, command, True))
    assert not robot.missions


def arrive(robot, bridge, index):
    robot.reached_pub.publish(robot.single_goals[index])
    robot.wait(lambda: robot.manager.queue.state == 'settling')
    assert not bridge.leg.arrived
    robot.velocity[:] = 0
    robot.wait(lambda: bridge.leg.arrived)
    assert robot.manager.queue.state == 'playing'
    assert not robot.audio


def test_two_station_releases_match_the_current_visit_and_wait_for_stop(station_lab):
    robot, bridge, owner, _ = station_lab
    begin(robot, bridge, owner)
    arrive(robot, bridge, 0)
    first_stamp = robot.manager.queue.token

    wrong = request(bridge, owner, 'next', 'wp-1', 'wrong',
                    from_navigation_id='old', from_station_id='wp-0')
    robot.wait(lambda: result_for(bridge, wrong, False))
    assert len(robot.single_goals) == 1

    robot.velocity[0] = .2
    robot.spin(.15)
    advance = request(bridge, owner, 'next', 'wp-1', 'second',
                      from_navigation_id='first', from_station_id='wp-0')
    robot.wait(lambda: result_for(bridge, advance, True))
    robot.wait(lambda: robot.manager.queue.state == 'audio_settling')
    assert len(robot.single_goals) == 1

    robot.velocity[:] = 0
    robot.wait(lambda: len(robot.single_goals) == 2 and bridge.leg.navigation_id == 'second')
    assert robot.manager.queue.token > first_stamp
    arrive(robot, bridge, 1)

    control = robot.io.create_publisher(robot.String, '/nav3d/tour/control', 10)
    robot.wait(lambda: control.get_subscription_count() > 0)
    for stamp, session in ((first_stamp, owner), (robot.manager.queue.token, 'retired-owner')):
        control.publish(robot.String(data=json.dumps(dict(
            stamp=stamp, index=1, session=session, seq=bridge.seq + 1000,
            release=True, paused=False))))
    robot.spin(.6)
    assert robot.manager.queue.state == 'playing'

    finish = request(bridge, owner, 'finish', 'wp-1', 'second')
    robot.wait(lambda: result_for(bridge, finish, True))
    assert robot.manager.queue.state == 'completed'
    assert not robot.manager.queue.active
    assert len(robot.single_goals) == 2


def test_disconnected_sequential_tour_cancels_the_current_goal(station_lab):
    robot, bridge, owner, connected = station_lab
    begin(robot, bridge, owner)
    connected[0] = False
    bridge.refresh_lease(None, [])

    robot.wait(lambda: robot.manager.queue.state == 'tour_connection_lost')
    assert not robot.manager.queue.active
    assert robot.manager.active_goal is None
    assert len(robot.single_goals) == 1
