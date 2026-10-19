"""Rounded tracking geometry must retain support and clearance constraints."""
from pathlib import Path
import sys
import numpy as np
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from g1_nav3d.planner3d import tracking_path, _seg_ok, RobotModel


@pytest.mark.parametrize('lead',[1.5,.14])
def test_open_corner_rounds_with_dense_tangent_continuity(lead):
    trav=np.ones((40,40,8),bool);origin=np.array([-2.,-2.,-.4])
    raw=np.array([[0.,0.,.05],[lead,0.,.05],[lead,1.5,.05]])
    path=tracking_path(raw,trav,.1,origin)
    assert len(path)>15
    assert np.allclose(path[[0,-1]],raw[[0,-1]])
    segments=np.diff(path[:,:2],axis=0)
    assert np.linalg.norm(segments,axis=1).max()<=.1+1e-6
    headings=np.unwrap(np.arctan2(segments[:,1],segments[:,0]))
    assert np.abs(np.diff(headings)).max()<.2
    assert path[:,2].ptp()<1e-8


def test_rounding_never_cuts_blocked_inside_corner():
    trav=np.ones((40,40,8),bool);origin=np.array([-2.,-2.,-.4])
    trav[:35,21:,:]=False
    raw=np.array([[0.,0.,.05],[1.55,0.,.05],[1.55,1.5,.05]])
    assert all(_seg_ok(p,q,trav,.1,origin) for p,q in zip(raw[:-1],raw[1:]))
    path=tracking_path(raw,trav,.1,origin)
    assert all(_seg_ok(p,q,trav,.1,origin) for p,q in zip(path[:-1],path[1:]))
    assert not _seg_ok([-2.1,0.,.05],raw[0],trav,.1,origin)


def test_step_transition_does_not_invent_midair_support():
    trav=np.zeros((20,20,8),bool);trav[0,0,0]=True;trav[1:,0,2]=True
    raw=np.array([[.05,.05,.05],[.15,.05,.25],[.85,.05,.25]])
    path=tracking_path(raw,trav,.1)
    assert set(np.round(path[:,2],6))=={.05,.25}
    idx=np.floor(path/.1).astype(int)
    assert trav[tuple(idx.T)].all()


def test_lookahead_is_invariant_to_waypoint_density():
    pytest.importorskip('rclpy')
    from g1_nav3d.controller_node import _point_at
    sparse=np.array([[0.,0.,0.],[2.,0.,0.],[2.,2.,0.]])
    dense=np.array([[x,0.,0.] for x in np.linspace(0.,2.,21)]+[[2.,y,0.] for y in np.linspace(.1,2.,20)])
    for distance in (.6,2.2,5.):
        assert np.allclose(_point_at(sparse,0,distance),_point_at(dense,0,distance))


def test_uneven_supported_floor_keeps_round_xy_and_discrete_safe_heights():
    trav=np.zeros((40,40,8),bool)
    ground=np.zeros((40,40))
    ground[:,25:]=.2
    trav[:,:25,0]=True;trav[:,25:,2]=True
    raw=np.array([[1.,1.,.05],[2.,1.,.05],[2.,3.,.25]])
    robot=RobotModel(step_up=.3,step_down=.3,step_height_limit=.3)
    path=tracking_path(raw,trav,.1,robot=robot,ground=ground)
    idx=np.floor(path/.1).astype(int)
    assert trav[tuple(idx.T)].all()
    assert set(np.round(path[:,2],6))=={.05,.25}
    segments=np.diff(path[:,:2],axis=0)
    assert np.linalg.norm(segments,axis=1).max()<=.1+1e-6
    angles=np.unwrap(np.arctan2(segments[:,1],segments[:,0]))
    assert abs(np.diff(angles)).max()<.2
