"""Physical height boundaries, tilted sensor coordinates, and requested goal yaw."""
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from g1_nav3d.traversal import GroundReference
from g1_nav3d.planner3d import CostModel, RobotModel, _graph, plan_path
from g1_nav3d.params import load_config
from g1_nav3d.scenes import Scene


def test_low_points_pass_but_boundary_tall_and_unknown_block():
    surface = np.zeros((20, 20))
    surface[8, 8] = np.nan
    ground = GroundReference(surface, [0, 0, 0], .1, 'map_level')
    points = [[.3,.3,.10],[.3,.3,.299],[.3,.3,.30],[.3,.3,.8],[.8,.8,.1]]
    assert ground.blocking(points,.3,[.2,.2]).tolist() == [False,False,True,True,True]
    assert ground.blocking(points,.3,[.8,.8]).all()


def test_platform_cannot_use_its_top_to_hide_its_height():
    surface = np.zeros((20,20))
    surface[5:, :] = .4
    ground = GroundReference(surface, [0,0,0], .1, 'map_level')
    assert ground.blocking([[.8,.5,.4]],.3,[.2,.5])[0]
    # Already standing on that support surface: its floor is harmless.
    assert not ground.blocking([[.8,.5,.4]],.3,[.8,.6])[0]


def test_graph_checks_real_support_height_not_rounded_voxel_height():
    trav = np.zeros((2,1,8),bool)
    trav[0,0,1] = trav[1,0,4] = True
    robot = RobotModel(step_up=.3,step_down=.3,step_height_limit=.3)
    for height, expected in ((.29, True),(.3,False),(.31,False)):
        graph, _ = _graph(trav,np.zeros_like(trav,float),.1,robot,CostModel(),
                          np.array([[0.],[height]]))
        assert bool(graph.nnz) is expected


def test_platform_route_and_tall_wall():
    cfg = load_config()
    for height, expected in ((.2,True),(.29,True),(.3,False),(.31,False),(.6,False)):
        scene = Scene((5.,2.),res=.1)
        scene.corridor(-.1,2.1)
        scene.box(2.,3.,0.,2.,height)
        vm = scene.voxelmap()
        vm.ground_height = np.zeros(vm.shape[:2],np.float32)
        vm.ground_height[20:30,:] = height
        path, info = plan_path(vm,[.7,1.,0.],[4.3,1.,0.],
                               cfg['robot_model'],cfg['cost_model'],region_margin=(1.5,))
        assert (path is not None) is expected, info
        if expected:
            assert path[:,2].max() >= height


def test_planner_preserves_goal_orientation_from_level_frame():
    pytest.importorskip('rclpy')
    from types import SimpleNamespace
    from scipy.spatial.transform import Rotation
    from geometry_msgs.msg import PoseStamped
    from g1_nav3d.planner_node import Planner3D
    level_rotation = Rotation.from_euler('y',.07)
    level = np.eye(4);level[:3,:3] = level_rotation.as_matrix()
    fake = SimpleNamespace(tp={'map_frame':'map'},level=level,
                           point_in_map=lambda p,f: np.asarray(p),
                           get_logger=lambda: SimpleNamespace(info=lambda *a:None,error=lambda *a:None))
    goal = PoseStamped();goal.header.frame_id = 'map_level'
    q = Rotation.from_euler('z',.4).as_quat()
    goal.pose.orientation.x,goal.pose.orientation.y,goal.pose.orientation.z,goal.pose.orientation.w = map(float,q)
    Planner3D.on_goal(fake,goal)
    expected = level_rotation.inv()*Rotation.from_quat(q)
    assert np.allclose(Rotation.from_quat(fake.goal_rotation).as_matrix(),expected.as_matrix())


@pytest.mark.parametrize('heading, expected_turn', [(.4, 0.), (.8, .8)])
def test_controller_uses_goal_yaw_at_arrival(heading, expected_turn):
    pytest.importorskip('rclpy')
    from types import SimpleNamespace
    from geometry_msgs.msg import PoseStamped
    from g1_nav3d.controller_node import Controller3D
    from g1_nav3d.path_tracking import PathFollower
    goal = PoseStamped();goal.header.frame_id='map';goal.header.stamp.sec=42
    goal.pose.orientation.z=float(np.sin(heading/2));goal.pose.orientation.w=float(np.cos(heading/2))
    f=PathFollower(load_config()['controller'])
    fake=SimpleNamespace(tp={'map_frame':'map'},_goal_request=goal,follower=f,_mission_points=None)
    Controller3D.on_goal(fake,goal)
    assert f.goal_yaw == pytest.approx(heading)
    f.set_path([[0,0,0],[.01,0,0]])
    assert f.command([0,0,1.3],0.,np.zeros(3),0.).state=='braking_goal'
    assert f.command([0,0,1.3],0.,np.zeros(3),.4).angular==pytest.approx(expected_turn)
    assert f.command([0,0,1.3],.4,np.zeros(3),.5).state=='settling_goal_yaw'
    assert f.command([0,0,1.3],.4,np.zeros(3),.9).state=='goal_reached'
    Controller3D.on_goal(fake,goal)  # A heartbeat must not re-arm arrival.
    assert f.phase=='done'
