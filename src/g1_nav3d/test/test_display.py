"""Display simplification must preserve planning occupancy and unknown ground."""
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from g1_nav3d.display import ground_points,surface_voxels
from g1_nav3d.voxelmap import VoxelMap


def test_hidden_interior_is_removed_without_mutating_the_map():
    vm=VoxelMap(np.ones((5,5,5),np.uint8),.1,[0,0,0])
    original=vm.grid.copy()
    pts,size=surface_voxels(vm,.1)
    assert len(pts)==125-27
    assert size==.1
    assert np.allclose(pts.min(axis=0),.05)
    assert np.allclose(pts.max(axis=0),.45)
    assert np.array_equal(vm.grid,original)
    vm.grid[2,2,2]=0
    pts,_=surface_voxels(vm,.1)
    assert len(pts)==104  # six faces newly exposed around the internal hole


def test_sparse_coarse_surface_is_deterministic_and_keeps_each_region():
    grid=np.zeros((8,8,8),np.uint8)
    grid[0,0,0]=grid[1,1,1]=grid[7,7,7]=1
    vm=VoxelMap(grid,.1,[-1,-2,-3])
    before=vm.grid.copy()
    pts,size=surface_voxels(vm,.2)
    assert size==.2
    assert np.allclose(pts,[[-.9,-1.9,-2.9],[-.3,-1.3,-2.3]])
    assert np.array_equal(pts,surface_voxels(vm,.2)[0])
    assert np.array_equal(before,vm.grid)


def test_ground_display_only_aggregates_observed_cells():
    height=np.full((8,8),np.nan)
    height[0,0]=.2; height[1,1]=.4; height[7,7]=.8
    vm=VoxelMap(np.zeros((8,8,8),np.uint8),.1,[0,0,-1],ground_height=height)
    before=vm.ground_height.copy()
    pts,size=ground_points(vm,.2)
    assert size==.2 and len(pts)==2
    assert np.allclose(pts,[[.1,.1,.3],[.7,.7,.8]])
    assert np.array_equal(vm.ground_height,before,equal_nan=True)
