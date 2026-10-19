"""Sparse static-map sampling must not become a checkerboard of no-ground cells."""
import sys
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from g1_nav3d.terrain import local_ground,add_ground_support,triangulated_ground_fill
from g1_nav3d.voxelmap import VoxelMap
from g1_nav3d.planner3d import plan_path,RobotModel,CostModel,_supported_segment


def test_sparse_fifteen_cm_floor_is_connected_at_ten_cm_resolution():
    x,y=np.meshgrid(np.arange(.075,4.,.15),np.arange(.075,3.,.15),indexing='ij')
    pts=np.c_[x.ravel(),y.ravel(),np.zeros(x.size)]
    vm=VoxelMap.from_points(pts,.1,z_min=-.5,z_max=2.,pad_xy=0)
    h,info=local_ground(pts,vm)
    add_ground_support(vm,h)
    region=h[5:-5,5:-5]
    assert np.isfinite(region).mean()>.95
    assert info['interpolated_columns']>0
    robot=RobotModel(edge_margin=.1)
    path,result=plan_path(vm,[.65,.65,0],[3.35,2.35,0],robot,CostModel(),region_margin=(1.,))
    assert path is not None,result
    assert result['route']=='direct'
    assert result['length']<=np.linalg.norm(path[-1,:2]-path[0,:2])+1e-6


def test_interpolation_does_not_cross_open_edge_large_pit_or_step():
    h=np.full((40,40),np.nan)
    h[2:38:2,2:38:2]=0
    h[10:25,10:25]=np.nan
    h[30:,2:38:2]=.4
    fixed,filled=triangulated_ground_fill(h,.1)
    assert np.isnan(fixed[0,:]).all()
    assert np.isnan(fixed[17,17])
    assert not filled[29,20]


def test_supported_straight_line_rejects_unknown_and_thirty_cm_step():
    trav=np.zeros((50,30,10),bool);trav[:,:,1]=True
    ground=np.zeros((50,30))
    robot=RobotModel(step_up=.3,step_down=.3,step_height_limit=.3)
    p,q=np.array([.55,1.55,.15]),np.array([4.35,1.55,.15])
    assert _supported_segment(p,q,trav,.1,[0,0,0],robot,ground) is not None
    trav[20:25,:,:]=False
    assert _supported_segment(p,q,trav,.1,[0,0,0],robot,ground) is None
    trav[20:25,:,:]=False;trav[20:25,:,4]=True;ground[20:25]=.3
    assert _supported_segment(p,q,trav,.1,[0,0,0],robot,ground) is None
