"""Ordered mission plans retain station identity through continuous replans."""
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from g1_nav3d.local_replan import inflate_dynamic, route_hits
from g1_nav3d.mission_route import assemble_mission_route
from g1_nav3d.params import load_config
from g1_nav3d.planner3d import plan_path
from g1_nav3d.scenes import Scene


def direct(start, goal):
    count = max(2, int(np.linalg.norm(goal[:2]-start[:2])*10)+1)
    return np.linspace(start, goal, count), dict(route='direct_fixture')


def assert_boundaries(route, ends, stations):
    assert len(ends) == len(stations)
    assert all(0 <= index < len(route.points) for index in ends)
    assert all(a <= b for a, b in zip(ends, ends[1:]))
    assert ends[-1] == len(route.points)-1
    assert np.allclose(route.points[ends], stations)


def test_ordered_loop_repeated_stations_keep_valid_distinct_receipts():
    stations = np.array([[2., 0., 0.], [2., 2., 0.], [0., 0., 0.], [0., 0., 0.]])
    route, ends, _ = assemble_mission_route(stations, 0, np.zeros(3), direct)
    assert_boundaries(route, ends, stations)
    assert ends[2] == ends[3]
    assert ends[0] < ends[1] < ends[2]


def test_raw_duplicate_path_samples_do_not_corrupt_end_indices():
    stations = np.array([[1., 0., 0.], [2., 0., 0.]])

    def repeated(start, goal):
        return np.array([start, start, goal, goal]), {}

    route, ends, _ = assemble_mission_route(stations, 0, np.zeros(3), repeated)
    assert_boundaries(route, ends, stations)
    assert ends == [1, 2]


def test_planner_obstacle_horizon_cannot_project_into_a_later_crossing_leg(monkeypatch):
    from types import SimpleNamespace
    import g1_nav3d.planner_node as module
    from g1_nav3d.path_tracking import Route
    route = Route([[0., 0., .05], [1., 0., .05], [0., 1., .05]])
    observed = []
    monkeypatch.setattr(module, 'route_hits',
                        lambda current, vm, blocked, horizon: observed.append((current.progress, horizon)) or [])
    node = SimpleNamespace(goal=np.array([0., 1., .05]),
        robot_pose=lambda:np.array([.4, .3, .05]), to_level=lambda p:np.asarray(p),
        ground_z=lambda xy,z:z, _build_zone_masks=lambda:(None,None), _dynamic_mask=lambda p:None,
        cfg=load_config(), _route=route, _plan_period=2., _route_waiting=False,
        _mission_goals=np.array([[1.,0.,.05],[0.,1.,.05]]), _mission_ends=[1,2],
        _mission_index=0, vmap=object(), publish_route=lambda *args,**kwargs:None)
    module.Planner3D.tick(node)
    assert observed == [pytest.approx((.4, .6))]


def test_replan_preserves_passed_prefix_and_starts_at_current_pose():
    stations = np.array([[3., 0., 0.], [6., 0., 0.], [8., 0., 0.]])
    old, old_ends, _ = assemble_mission_route(stations, 0, np.zeros(3), direct)
    old.progress = 4.
    calls = []

    def recording(start, goal):
        calls.append((start.copy(), goal.copy()))
        return direct(start, goal)

    pose = np.array([4., .2, 0.])
    route, ends, _ = assemble_mission_route(stations, 1, pose, recording,
                                           previous_route=old, previous_ends=old_ends)
    assert_boundaries(route, ends, stations)
    assert ends[0] == old_ends[0]
    assert np.array_equal(route.points[:ends[0]+1], old.points[:old_ends[0]+1])
    assert np.allclose(route.point(route.progress), pose)
    assert np.array_equal(calls[0][0], pose)
    assert np.array_equal(np.array([goal for _, goal in calls]), stations[1:])


def test_late_passed_receipt_cannot_make_replan_prefix_backtrack():
    stations = np.array([[3., 0., 0.], [6., 0., 0.]])
    old, ends, _ = assemble_mission_route(stations, 0, np.zeros(3), direct)
    old.progress = 2.5
    route, new_ends, _ = assemble_mission_route(stations, 1, np.array([3.1, 0., 0.]), direct,
                                               previous_route=old, previous_ends=ends)
    assert_boundaries(route, new_ends, stations)
    assert route.progress >= route.s[new_ends[0]]
    assert np.all(np.diff(route.points[:, 0]) >= 0.)


def test_real_voxel_obstacle_replan_keeps_every_remaining_station_in_order():
    vm = Scene((14., 6.), res=.1).voxelmap()
    vm.ground_height = np.zeros(vm.shape[:2], dtype=np.float32)
    cfg = load_config()
    stations = np.array([[3.05, 3.05, .05], [7.05, 3.05, .05], [11.05, 3.05, .05]])
    blocked = None

    def leg(start, goal):
        return plan_path(vm, start, goal, cfg['robot_model'], cfg['cost_model'],
                         extra_preblocked=blocked, region_margin=(1.5,))

    old, old_ends, info = assemble_mission_route(stations, 0, [1.05, 3.05, .05], leg)
    assert old is not None, info
    old.progress = old.s[old_ends[0]]+1.
    blocked = inflate_dynamic(vm.world_to_idx([[5.05, 3.05, .85]]), vm.shape,
                              vm.res, cfg['robot_model'])
    route, ends, info = assemble_mission_route(stations, 1, [4.05, 3.05, .05], leg,
                                               previous_route=old, previous_ends=old_ends)
    assert route is not None, info
    assert_boundaries(route, ends, stations)
    assert ends[0] == old_ends[0]
    assert np.array_equal(route.points[:ends[0]+1], old.points[:old_ends[0]+1])
    assert np.max(np.abs(route.points[:, 1]-3.05)) > .35
    assert not len(route_hits(route, vm, blocked, route.length-route.progress))


@pytest.mark.parametrize('bad_path', [
    [[0., 0., 0.], [3., 0., 0.]],  # Goal snapped outside the arrival band.
    [[.5, 0., 0.], [1., 0., 0.]],  # Disconnected start.
    [[0., 0., 1.], [1., 0., 0.]],  # Start snapped to another floor.
    [[0., 0., 0.], [1., 0., 1.]],  # Goal snapped to another floor.
])
def test_disconnected_or_wrong_floor_plans_are_safely_rejected(bad_path):
    route, ends, info = assemble_mission_route([[1., 0., 0.]], 0, [0., 0., 0.],
                                               lambda start, goal: (np.array(bad_path), {}))
    assert route is None and ends is None and info['checkpoint'] == 0


def test_missing_later_leg_never_returns_a_partial_mission():
    def missing(start, goal):
        return (None, dict(reason='blocked')) if goal[0] == 2. else direct(start, goal)

    route, ends, info = assemble_mission_route([[1., 0., 0.], [2., 0., 0.]],
                                               0, [0., 0., 0.], missing)
    assert route is None and ends is None and info['checkpoint'] == 1


@pytest.mark.parametrize('ends', [[-1, 2], [1, 99], [2, 1], [1], [True, 2]])
def test_invalid_retained_boundaries_cannot_reuse_a_mission(ends):
    old, _, _ = assemble_mission_route([[1., 0., 0.], [2., 0., 0.]], 0, [0., 0., 0.], direct)
    with pytest.raises(ValueError):
        assemble_mission_route([[1., 0., 0.], [2., 0., 0.]], 1, [1., 0., 0.], direct,
                               previous_route=old, previous_ends=ends)
