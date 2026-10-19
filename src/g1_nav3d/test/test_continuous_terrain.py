"""Actual sparse-PCD conversion and control, including continuous elevation."""
import sys
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from g1_nav3d.terrain import local_ground,add_ground_support,preserve_up_transform
from g1_nav3d.voxelmap import VoxelMap
from g1_nav3d.params import load_config
from g1_nav3d.planner3d import plan_path,_graph,RobotModel,CostModel
from g1_nav3d.traversal import GroundReference


def terrain(fn):
    x,y=np.meshgrid(np.arange(.075,6.,.15),np.arange(.075,3.,.15),indexing='ij')
    z=fn(x);p=np.c_[x.ravel(),y.ravel(),z.ravel()]
    p=p[np.isfinite(p).all(1)]
    vm=VoxelMap.from_points(p,.1,z_min=-.5,z_max=float(p[:,2].max()+2),pad_xy=0)
    h,info=local_ground(p,vm)
    original=vm.grid.copy();add_ground_support(vm,h)
    assert np.all(vm.grid[original>0]==1)
    return vm,info


@pytest.mark.parametrize('steps',[5,10])
def test_sparse_stair_treads_preserved_and_planned_both_directions(steps):
    vm,info=terrain(lambda x:.15*np.clip(np.floor((x-1.5)/.3)+1,0,steps))
    assert info['algorithm_version']==4
    cfg=load_config();a=[.65,1.55,0.];b=[5.35,1.55,.15*steps]
    for start,goal in [(a,b),(b,a)]:
        path,result=plan_path(vm,start,goal,cfg['robot_model'],cfg['cost_model'],region_margin=(1.,))
        assert path is not None,result
        assert path[:,2].max()>.15*steps-.1
        assert result['route']=='direct','Straight continuous stairs must not detour for their cumulative height'
    g=GroundReference(vm.ground_height,vm.origin,vm.res,'map')
    points=np.array([[i*vm.res+.05,1.55,vm.ground_height[i,15]] for i in range(8,54)])
    assert not g.blocking(points,.3,a[:2]).any(),'Total stair rise is not an obstacle'
    assert not g.blocking(points,.3,b[:2]).any(),'Descending small steps is also non-cumulative'
    elevated=points.copy();elevated[:,2]+=.35
    assert g.blocking(elevated,.3,a[:2]).all(),'Objects above the tread remain obstacles'
    # The diagonal rays to the side of the next tread must not hit sampling holes.
    assert not g.blocking([[1.85,1.25,.3],[1.85,1.75,.3]],.3,[1.35,1.55]).any()


@pytest.mark.parametrize('height,allowed',[(.2,True),(.29,True),(.3,False),(.4,False)])
def test_platform_true_height_boundary_in_full_conversion(height,allowed):
    vm,_=terrain(lambda x:np.where(x>=3.,height,0.))
    cfg=load_config()
    path,result=plan_path(vm,[.65,1.55,0],[5.35,1.55,height],
        cfg['robot_model'],cfg['cost_model'],region_margin=(1.,))
    assert (path is not None)==allowed,result
    g=GroundReference(vm.ground_height,vm.origin,.1,'map')
    assert bool(g.blocking([[5.35,1.55,height]],.3,[.65,1.55])[0]) is (not allowed)


def test_ramp_not_flattened_and_no_cumulative_obstacle():
    vm,_=terrain(lambda x:.2*np.clip(x-1.5,0,3))
    g=GroundReference(vm.ground_height,vm.origin,.1,'map')
    assert not g.blocking([[4.75,1.55,.6]],.3,[.75,1.55])[0]
    x,y=np.meshgrid(np.arange(.075,6.,.15),np.arange(.075,3.,.15),indexing='ij')
    matrix,info=preserve_up_transform(np.c_[x.ravel(),y.ravel(),(.2*x-1).ravel()])
    assert np.array_equal(matrix[:3,:3],np.eye(3))
    assert info['method']=='preserve_world_up'


def test_large_unobserved_gap_stays_blocked():
    vm,_=terrain(lambda x:np.where((x>=2.5)&(x<=3.5),np.nan,0.))
    cfg=load_config()
    path,_=plan_path(vm,[.65,1.55,0],[5.35,1.55,0],cfg['robot_model'],cfg['cost_model'],region_margin=(1.,))
    assert path is None
    g=GroundReference(vm.ground_height,vm.origin,.1,'map')
    assert g.blocking([[5.35,1.55,0]],.3,[.65,1.55])[0]


def test_graph_cannot_hop_unknown_support_between_endpoints():
    trav=np.zeros((6,1,8),bool);trav[0,0,1]=True;trav[5,0,2]=True
    ground=np.array([[0.],[0.],[np.nan],[np.nan],[.1],[.1]])
    graph,_=_graph(trav,np.zeros_like(trav,float),.1,
                   RobotModel(step_up=.3,step_down=.3,step_height_limit=.3),CostModel(),ground)
    assert graph.nnz==0


def test_controller_slows_for_terrain_and_checks_actual_height_at_goal():
    pytest.importorskip('rclpy')
    from g1_nav3d.controller_node import Controller3D
    from g1_nav3d.path_tracking import PathFollower
    h=np.zeros((60,30));h[20:30]=.15;h[30:40]=.3;h[40:]=.45
    g=GroundReference(h,[0,0,0],.1,'map')
    path=np.array([[.65,1.55,0],[2.05,1.55,.15],[3.05,1.55,.3],[4.35,1.55,.45]])
    c=load_config()['controller']
    f=PathFollower(c);f.goal=path[-1];f.mode='stop';f.set_path(path)
    fake=SimpleNamespace(c=c,ground=g,follower=f,_foot_offset=None,_terrain_route=path)
    position=np.array([1.65,1.55,1.0])
    assert not Controller3D.height_ok(fake,position)  # Goal is on a higher tread.
    assert fake._foot_offset==pytest.approx(1.)
    terrain=Controller3D.terrain_ahead(fake,position)
    assert terrain
    assert 0<f.command(position,0.,np.zeros(3),0.,terrain=terrain).linear<=.2
    position[:]=[4.35,1.55,1.0]
    assert not Controller3D.height_ok(fake,position)
    position[2]=1.45
    assert Controller3D.height_ok(fake,position)

    # A level surface in a tilted original map is not a ramp.
    from scipy.spatial.transform import Rotation
    level=np.eye(4);level[:3,:3]=Rotation.from_euler('y',.12).as_matrix()
    fake.ground=GroundReference(np.zeros((60,30)),[0,0,0],.1,'map_level',level)
    flat=np.array([[.65,1.55,0],[4.35,1.55,0]])
    f.set_path(flat@level[:3,:3]);fake._terrain_route=fake.ground.to_level(f.route.points)
    assert not Controller3D.terrain_ahead(fake,np.array([.65,1.55,0])@level[:3,:3])


def test_global_dynamic_layer_uses_local_floor_not_cumulative_rise():
    pytest.importorskip('rclpy')
    from g1_nav3d.planner_node import Planner3D
    h=np.zeros((60,30));h[30:]=.75
    g=GroundReference(h,[0,0,0],.1,'map')
    cfg=load_config()
    fake=SimpleNamespace(dyn_idx=np.array([[45,15,8]]),dyn_t=np.empty(0),dyn_ttl=3.,
        vmap=SimpleNamespace(shape=(60,30,30),res=.1,
            idx_to_world=lambda idx:(np.asarray(idx)+.5)*.1),
        cfg=cfg,ground_rule=g,robot=cfg['robot_model'])
    assert Planner3D._dynamic_mask(fake,np.array([.65,1.55,0])) is None
    fake.dyn_idx=np.array([[45,15,8],[45,15,12]])
    mask=Planner3D._dynamic_mask(fake,np.array([.65,1.55,0]))
    assert mask[45,15,8]  # Object above the tread blocks the FOOT voxel below.
