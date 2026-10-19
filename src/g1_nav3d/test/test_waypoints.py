"""Mission isolation, stale feedback and persistence contracts."""
import math
import sys
from pathlib import Path

import pytest
import yaml

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from g1_nav3d.waypoints import WaypointQueue, read_mission, save_mission, validate_waypoints


def test_loaded_draft_never_executes_and_route_is_snapshot():
    q = WaypointQueue(); q.replace([[1.,2.,3.], [4.,5.,6.,math.pi]])
    assert not q.active and q.token is None
    q.start(); q.draft[0]['position'][0] = 99
    assert q.route[0]['position'][0] == 1
    with pytest.raises(ValueError,match='取消'): q.replace([])


def test_repeat_identical_waypoints_require_distinct_current_goal_receipts():
    q = WaypointQueue(); q.replace([[1.,2.,0.], [1.,2.,0.]])
    q.start(); q.token = 100
    assert not q.reached(99) and q.index == 0
    assert q.reached(100) and q.index == 1 and q.active
    assert not q.reached(100)
    q.token = 101
    assert not q.reached(100)
    assert q.reached(101) and not q.active and q.state == 'completed'
    assert not q.reached(101)


def test_cancel_rejects_delayed_completion_and_restart_requires_start():
    q = WaypointQueue(); q.replace([[1,2,0]]); q.start(); q.token = 9
    q.cancel('bridge_disabled')
    assert not q.reached(9) and not q.active
    assert q.draft and q.state == 'bridge_disabled'
    q.start(); assert q.active and q.token is None


@pytest.mark.parametrize('values', [[[0,1,float('nan')]], [[1,2]],
    [{'position':[1,2,3],'orientation':[0,0,0,0]}], [[1,2,3,float('inf')]], {}])
def test_invalid_waypoints_are_atomic(values):
    q = WaypointQueue(); q.replace([[0,0,0]])
    with pytest.raises((ValueError,TypeError)): q.replace(values)
    assert len(q.draft) == 1 and not q.active


def test_save_reload_keeps_zone_constraints_and_no_execution(tmp_path):
    path = tmp_path/'mission.yaml'
    path.write_text(yaml.safe_dump(dict(blocked_zones=[dict(center=[1,2,3],size=[1,1,1])],waypoints=[])))
    values = validate_waypoints([[1,2,3], [2,3,4,.5]])
    save_mission(path,values)
    assert read_mission(path) == values
    assert len(yaml.safe_load(path.read_text())['blocked_zones']) == 1
    assert not list(tmp_path.glob('mission.yaml.*'))
    q = WaypointQueue(); q.replace(read_mission(path)); assert not q.active
    with pytest.raises(ValueError,match='坐标系'): read_mission(path,'odom')


def test_controller_completion_is_bound_to_request_and_cancel_clears_it():
    from types import SimpleNamespace
    from geometry_msgs.msg import PoseStamped
    from std_msgs.msg import Empty
    from g1_nav3d.controller_node import Controller3D, _report_state
    from g1_nav3d.path_tracking import PathFollower
    from g1_nav3d.stationary import StationaryObserver
    from g1_nav3d.params import load_config
    events=[]; states=[]
    request=PoseStamped(); request.header.stamp.sec=42; request.pose.position.x=1.
    fake=SimpleNamespace(_goal_request=request, completion_pub=SimpleNamespace(publish=events.append),
        state_pub=SimpleNamespace(publish=states.append),_last_state=None,
        follower=PathFollower(load_config()['controller']),stationary=StationaryObserver(),
        _waypoint_policies={},stop=lambda r:None)
    _report_state(fake,'goal_reached'); _report_state(fake,'goal_reached')
    assert events == [request]
    Controller3D.on_goal_request(fake,request)
    assert fake.follower.goal is None and fake.follower.route is None
    old=PoseStamped(); old.header.frame_id='map'; old.header.stamp.sec=41
    fake.tp={'map_frame':'map'}
    Controller3D.on_goal(fake,old)
    assert fake.follower.goal is None  # Old confirmation cannot complete the new request.
    fake.stop=lambda reason:states.append(reason)
    Controller3D.on_cancel(fake,Empty())
    assert fake._goal_request is None and fake.follower.route is None and states[-1]=='cancelled'
