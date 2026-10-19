"""Swept collision geometry, physical braking, and native deadzone regression."""
from pathlib import Path
import math
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from g1_nav3d.obstacle_guard import braking_cap, swept_distances


def test_pillar_in_front_but_outside_right_turn_does_not_suppress_steering():
    # Live capture: pillar x=1.355m,y=0.221m; original command curvature -1.68.
    point = [[1.3555641, .2209584]]
    assert np.isfinite(swept_distances(point, 1., 0., 2.2, .4)[0])
    assert np.isinf(swept_distances(point, .47619, -.8, 2.2, .4)[0])


@pytest.mark.parametrize('sign', [-1., 1.])
def test_column_on_curved_path_is_detected_even_outside_old_forward_box(sign):
    k = sign*1.5
    distance = 1.1
    point = [[math.sin(k*distance)/k, (1-math.cos(k*distance))/k]]
    assert abs(point[0][1]) > .4
    collision = swept_distances(point, .5, k*.5, 2.2, .4)[0]
    assert 0. < collision < distance


def test_sampling_cannot_jump_over_a_thin_point_between_steps():
    collision = swept_distances([[.519, .399]], 1., 0., 1.5, .4)[0]
    assert np.isfinite(collision) and collision < .519


@pytest.mark.parametrize('curvature',[-5.,-1.7,-.01,.01,1.7,5.])
def test_analytic_sweep_matches_dense_arc_reference(curvature):
    random=np.random.default_rng(31)
    points=random.uniform([-2.,-2.],[2.5,2.],size=(80,2))
    samples=np.linspace(0.,2.2,22001)
    centers=np.c_[np.sin(curvature*samples)/curvature,
                  (1.-np.cos(curvature*samples))/curvature]
    hit=np.linalg.norm(centers[:,None,:]-points[None,:,:],axis=2)<=.4
    analytic=swept_distances(points,.5,curvature*.5,2.2,.4)
    assert np.array_equal(np.isfinite(analytic),hit.any(axis=0))
    first=samples[np.argmax(hit,axis=0)]
    assert np.allclose(analytic[np.isfinite(analytic)],first[np.isfinite(analytic)],atol=.00011)


def test_obstacle_beyond_lookahead_and_behind_robot_does_not_slow_forward():
    assert np.isinf(swept_distances([[3.,0.],[-1.,0.]],1.,0.,2.2,.4)).all()


def test_rotation_has_no_forward_sweep_and_empty_cloud_is_valid():
    assert np.isinf(swept_distances([[1.,0.]],0.,.8,2.2,.4)[0])
    assert swept_distances([],1.,0.,2.2,.4).size == 0


@pytest.mark.parametrize('distance', [0., .05, .4, .95, 1.8])
def test_cap_respects_reaction_plus_stopping_distance(distance):
    cap = braking_cap(distance,.35,.5)
    assert cap*.5+cap**2/(2*.35) == pytest.approx(distance)
    assert cap >= 0.


def test_clear_path_has_no_artificial_cap():
    assert math.isinf(braking_cap(float('inf'),.35,.5))


def test_real_obstacle_ahead_still_slows_for_braking():
    collision = swept_distances([[1.35,0.]],1.,0.,2.2,.4)[0]
    cap = braking_cap(collision,.35,.5)
    assert .5 < cap < .8


@pytest.mark.parametrize('points,linear', [([[float('nan'),0]],1.), ([[1.,0]],-1.)])
def test_invalid_sweep_is_rejected(points,linear):
    with pytest.raises(ValueError):
        swept_distances(points,linear,0.,2.2,.4)


def guard_fixture(monkeypatch):
    from types import SimpleNamespace
    from g1_nav3d.controller_node import Controller3D
    from g1_nav3d.params import load_config
    monkeypatch.setattr('g1_nav3d.controller_node.time.monotonic',lambda:100.)
    c=load_config()['controller'].copy()
    c['traversal_height']=0.  # These geometry tests use already-filtered obstacles.
    requests=[]
    fake=SimpleNamespace(c=c,obstacles=np.array([[1.3555641,.2209584,1.]]),
        obstacles_frame='nav_base',tp={'base_frame':'nav_base'},ground=None,
        _obstacle_time=100.,_blocked_until=0.,_replan_time=0.,
        _replan_req=SimpleNamespace(publish=requests.append),
        _velocity=None,_velocity_time=0.,_smoothed_motion=None,_smoothed_motion_time=0.)
    return fake,lambda motion=None:Controller3D.guard_tripped(fake,motion),requests


def test_live_pillar_shape_is_clear_on_turn_and_does_not_spam_replans(monkeypatch):
    fake,guard,requests=guard_fixture(monkeypatch)
    assert guard() == (False,float('inf'),'')
    assert guard((.47619,-.8)) == (False,float('inf'),'')
    assert requests == []


@pytest.mark.parametrize('source',['measured','smoothed'])
def test_previous_straight_motion_is_not_ignored_during_a_new_turn(monkeypatch,source):
    fake,guard,requests=guard_fixture(monkeypatch)
    if source=='measured':
        fake._velocity=np.array([.8,0.,0.]);fake._velocity_time=100.
    else:
        fake._smoothed_motion=np.array([.8,0.]);fake._smoothed_motion_time=100.
    blocked,cap,_=guard((.47619,-.8))
    assert not blocked and .4<cap<.8 and requests


def test_emergency_stop_remains_at_40cm_even_when_turning_away(monkeypatch):
    fake,guard,_=guard_fixture(monkeypatch)
    fake.obstacles=np.array([[.39,0.,1.]])
    assert guard()[0] and guard((0.,-.8))[0]


def test_unknown_height_and_stale_cloud_still_stop(monkeypatch):
    fake,guard,_=guard_fixture(monkeypatch)
    fake.c['traversal_height']=.3
    assert guard((1.,0.))[2]=='obstacle_transform_unavailable'
    fake._obstacle_time=90.
    assert guard((1.,0.))[2]=='obstacle_cloud_stale'
