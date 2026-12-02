from types import SimpleNamespace

import numpy as np
import pytest

from g1_nav3d.planner3d import CostModel, RobotModel
from g1_nav3d.scenes import Scene
from g1_nav3d.surveyed_route import checked_route, circular_fillet, enter_surveyed_route


def test_corner_samples_follow_one_circle_between_two_tangents():
    arc, radius = circular_fillet([0., 0.], [2., 0.], [2., 2.], .55)
    center = [2.-radius, radius]
    assert np.allclose(np.linalg.norm(arc-center, axis=1), radius)
    assert np.allclose(arc[0], [2.-radius, 0.])
    assert np.allclose(arc[-1], [2., radius])
    assert circular_fillet([0., 0.], [1., 0.], [2., 0.], .5) is None


def test_surveyed_route_checks_current_ground_and_obstacles():
    vmap = Scene((6., 5.), res=.1).voxelmap()
    vmap.ground_height = np.zeros(vmap.shape[:2], dtype=np.float32)
    reference = np.array([[1., 2., 0.], [2., 2., 0.], [3., 2., 0.]])
    robot, cost = RobotModel(), CostModel()
    assert checked_route(vmap, reference, robot, cost) is not None
    assert enter_surveyed_route(vmap, [1.2, 2., 0.], reference, robot, cost, None, None) is not None
    assert enter_surveyed_route(vmap, [1.2, 3.2, 0.], reference, robot, cost, None, None) is None
    blocked = np.zeros(vmap.shape, bool)
    i, j, _ = vmap.world_to_idx([2.1, 2., 0.])
    blocked[i, j, :] = True
    assert checked_route(vmap, reference, robot, cost, blocked) is None


def test_mission_loads_surveyed_samples_and_preserves_source_filename(tmp_path):
    pytest.importorskip('rclpy')
    from g1_nav3d.planner_node import Planner3D

    mission = tmp_path/'walking.yaml'
    mission.write_text(
        'route_references:\n'
        '  - goal_xy: [2, 1]\n'
        '    path_xyz: [[1, 1, 0], [2, 1, 0]]\n',
        encoding='utf-8')
    messages = []
    planner = SimpleNamespace(
        zones=[], boards=[], route_references=[], _zone_ver=0,
        to_level=lambda samples: samples, _share=lambda: '',
        get_logger=lambda: SimpleNamespace(info=messages.append))

    Planner3D.load_mission(planner, str(mission))

    goal, samples = planner.route_references[0]
    assert np.array_equal(goal, [2., 1.])
    assert np.array_equal(samples, [[1., 1., 0.], [2., 1., 0.]])
    assert 'walking.yaml' in messages[0]
