"""RViz seed transform and UI contracts for the actual navigation entry."""
from pathlib import Path
import sys

import numpy as np
import pytest
import yaml
from scipy.spatial.transform import Rotation

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from g1_nav3d.rviz_io import ground_seed
from g1_nav3d.voxelmap import VoxelMap


def test_ground_click_becomes_sensor_pose_in_original_map():
    angle=.06
    level=np.eye(4)
    level[:3,:3]=Rotation.from_euler('y',angle).as_matrix()
    level[2,3]=1.4
    vm=VoxelMap(np.zeros((30,30,40),np.uint8),.1,[0,0,-1.],
                meta={'level_transform':level.tolist()},
                ground_height=np.full((30,30),-.3))
    body=ground_seed(vm,[1.05,1.05],.5,1.4)
    lifted=level@body
    assert np.allclose(lifted[:3,3],[1.05,1.05,1.1])
    assert np.allclose(lifted[:3,:3],Rotation.from_euler('xyz',[np.pi,0,.5]).as_matrix())
    vm.ground_height[10,10]=np.nan
    with pytest.raises(ValueError):ground_seed(vm,[1.05,1.05],0,1.4)


def test_navigation_rviz_has_topic_goal_and_bridged_estimate():
    path=Path(__file__).resolve().parents[1]/'rviz'/'nav3d.rviz'
    cfg=yaml.safe_load(path.read_text())['Visualization Manager']
    tools={t['Class']:t for t in cfg['Tools']}
    assert 'nav2_rviz_plugins/GoalTool' not in tools
    assert tools['rviz_default_plugins/SetGoal']['Topic']['Value']=='/goal_pose'
    assert tools['rviz_default_plugins/SetInitialPose']['Topic']['Value']=='/nav3d/initialpose'
    assert tools['g1_nav3d_rviz/WaypointPose']['Topic']['Value']=='/nav3d/waypoint_pose'
    displays={d['Topic']['Value'] for d in cfg['Displays'] if 'Topic' in d}
    assert {'/nav3d/map_voxels','/nav3d/ground','/terrain/map','/nav3d/plan'} <= displays
    assert cfg['Global Options']['Fixed Frame']=='map_level'
