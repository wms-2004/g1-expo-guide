"""Ground-map regressions: unknown gaps, steps, obstacles and frame round trips."""
import os
import sys
import tempfile

import numpy as np
import pytest

sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from g1_nav3d.terrain import (bounded_ground_fill,local_ground,add_ground_support,
                             project_terrain,validate_level_transform)
from g1_nav3d.voxelmap import VoxelMap
from g1_nav3d.planner3d import RobotModel,CostModel,build_layers,crop


def test_small_hole_filled_but_open_unknown_large_gap_and_step_remain():
    g = np.zeros((30,30))
    g[5,5] = np.nan
    g[10:20,10:20] = np.nan
    g[:4,25:] = np.nan
    g[25:,5:] = .4
    g[24,10] = np.nan
    fixed,mask = bounded_ground_fill(g,.1,.15,.1)
    assert mask[5,5] and fixed[5,5] == 0
    assert np.isnan(fixed[10:20,10:20]).all()
    assert np.isnan(fixed[:4,25:]).all()
    assert np.isnan(fixed[24,10])


def test_local_sloping_floor_outside_global_band_and_large_hole():
    x,y = np.meshgrid(np.arange(.025,3.,.025),np.arange(.025,3.,.025),indexing='ij')
    keep = ~((x>1.)&(x<2.)&(y>1.)&(y<2.))
    z = -.60+.04*x+.02*y
    pts = np.c_[x[keep],y[keep],z[keep]]
    vm = VoxelMap.from_points(pts,.1,z_min=-1.,z_max=2.)
    original = vm.grid.copy()
    height,info = local_ground(pts,vm)
    i,j = vm.world_to_idx([.5,.5,-.55])[:2]
    assert np.isfinite(height[i,j]) and height[i,j] < -.3
    i,j = vm.world_to_idx([1.5,1.5,-.5])[:2]
    assert np.isnan(height[i,j]), 'A 1 m unobserved hole must not be inferred as ground'
    assert info['observed_columns'] > 100
    add_ground_support(vm,height,.2)
    assert np.all(vm.grid[original>0] == 1), 'Original occupied evidence must be retained'
    grid,stats = project_terrain(vm)
    assert grid[j,i] == 205 and stats['free_cells'] > 100


def test_projection_preserves_wall_and_unknown_and_height_survives_crop():
    vm = VoxelMap(np.zeros((30,30,30),np.uint8),.1,[0.,0.,-.5])
    transform = np.eye(4)
    transform[2,3] = 1.4
    vm.meta['level_transform'] = transform.tolist()
    h = np.zeros((30,30),np.float32)
    h[12:18,12:18] = np.nan
    add_ground_support(vm,h)
    vm.grid[5,:,8:22] = 1
    grid,_ = project_terrain(vm)
    assert (grid[:,5] == 0).all()
    assert (grid[12:18,12:18] == 205).all()
    with tempfile.TemporaryDirectory() as d:
        m = VoxelMap.load(vm.save(os.path.join(d,'ground')))
        assert np.allclose(m.ground_height,vm.ground_height,equal_nan=True)
        bare = VoxelMap.load(os.path.join(d,'ground.npz'))
        assert np.array_equal(bare.meta['level_transform'],transform)
        with pytest.raises(ValueError):
            vm.to_octomap(os.path.join(d,'ground.bt'))
        c = crop(m,[.4,.4,-.4],[2.5,2.5,2.3],margin_cells=0)
        assert c.ground_height.shape == c.shape[:2]
    r = RobotModel(edge_margin=.1)
    l = build_layers(vm,r,CostModel(risk_radius=0,edge_weight=0,clear_weight=0))
    assert not l.traversable[12:18,12:18].any(), 'Unknown terrain cannot support navigation'
    assert not l.traversable[5].any(), 'Wall remains blocked'
    assert l.traversable[24,24].any()


def test_level_transform_round_trip_and_reflection_rejection():
    angle = .06
    t = np.eye(4)
    t[:3,:3] = [[np.cos(angle),0,np.sin(angle)],[0,1,0],[-np.sin(angle),0,np.cos(angle)]]
    t[2,3] = 1.4
    t = validate_level_transform(t)
    p = np.array([[5.,-20.,-1.5],[-2.,4.,.3]])
    level = p@t[:3,:3].T+t[:3,3]
    back = (level-t[:3,3])@t[:3,:3]
    assert np.allclose(back,p,atol=1e-12)
    bad = np.diag([1.,1.,-1.,1.])
    with pytest.raises(ValueError):
        validate_level_transform(bad)
