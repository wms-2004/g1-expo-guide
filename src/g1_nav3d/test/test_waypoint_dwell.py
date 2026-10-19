"""Fixed dwell receipts, overlapping stations, drift, and task retirement."""
from pathlib import Path
import json
import sys
from types import SimpleNamespace

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from geometry_msgs.msg import PoseStamped
from g1_nav3d.controller_node import Controller3D
from g1_nav3d.params import load_config
from g1_nav3d.path_tracking import PathFollower
from g1_nav3d.heading_alignment import HeadingAlignment


def fixture(points):
    c=load_config()['controller'];events=[]
    request=PoseStamped();request.header.frame_id='map';request.header.stamp.sec=10
    fake=SimpleNamespace(c=c,follower=PathFollower(c),waypoint_dwell_seconds=5.,
        _mission_points=np.array(points,float),_mission_index=0,
        _mission_dwell_index=None,_mission_dwell_until=None,
        _goal_request=request,height_ok=lambda p:True,
        passage_pub=SimpleNamespace(publish=lambda m:events.append(json.loads(m.data))))
    return fake,events,lambda p,t:Controller3D._advance_mission(fake,np.array(p,float),t)


def test_each_overlapping_station_gets_its_own_full_five_seconds():
    fake,events,step=fixture([[1,0,0],[1.1,0,0],[1.2,0,0]])
    assert step([1,0,1.3],100.) and fake._mission_index==0
    assert step([1,0,1.3],104.999) and events==[]
    assert step([1,0,1.3],105.) and fake._mission_index==1
    assert events==[{'stamp':10000000000,'index':0}]
    assert step([1,0,1.3],109.999) and fake._mission_index==1
    assert step([1,0,1.3],110.) and fake._mission_index==2
    assert [e['index'] for e in events]==[0,1]
    assert step([1,0,1.3],114.999)
    assert not step([1,0,1.3],115.)
    assert fake.follower.mode=='stop' and fake.follower.phase=='done'


def test_body_sway_does_not_restart_hold_or_require_stationary_confirmation():
    fake,events,step=fixture([[1,0,0],[4,0,0]])
    assert step([.5,0,1.3],100.)
    assert step([.35,0,1.3],102.)  # momentarily outside arrival radius
    assert fake._mission_dwell_until==105.
    assert not step([.35,0,1.3],105.)
    assert fake._mission_index==1 and len(events)==1


def test_outside_range_and_wrong_height_do_not_start_countdown():
    fake,events,step=fixture([[1,0,0],[4,0,0]])
    assert not step([.39,0,1.3],100.) and fake._mission_dwell_until is None
    fake.height_ok=lambda p:False
    assert not step([.5,0,1.3],101.) and fake._mission_dwell_until is None
    assert events==[]


def test_zero_dwell_explicitly_preserves_continuous_passage():
    fake,events,step=fixture([[1,0,0],[4,0,0]])
    fake.waypoint_dwell_seconds=0.
    assert not step([.5,0,1.3],100.)
    assert fake._mission_index==1 and fake.follower.mode=='stop'
    assert len(events)==1


def test_new_goal_and_cancel_clear_old_station_timer():
    fake,events,step=fixture([[1,0,0],[4,0,0]])
    assert step([.5,0,1.3],100.)
    fake.stationary=SimpleNamespace(reset=lambda:None)
    fake.stop=lambda reason:None
    fake._waypoint_policies={}
    request=PoseStamped();request.header.frame_id='map';request.header.stamp.sec=20
    assert Controller3D.on_goal_request(fake,request)
    assert fake._mission_dwell_index is fake._mission_dwell_until is None
    fake._mission_dwell_index,fake._mission_dwell_until=0,200.
    Controller3D.on_cancel(fake,None)
    assert fake._mission_dwell_index is fake._mission_dwell_until is None
    assert fake._mission_points is None and events==[]


def heading_fixture():
    fake,events,_=fixture([[1,0,0],[4,0,0]])
    fake.waypoint_align_heading=True
    fake._mission_yaws=[1.,-1.]
    fake._mission_heading_index=None
    fake._heading_controller=HeadingAlignment({})
    fake._mission_reacquiring=False
    fake._velocity=np.zeros(3)
    return fake,events,lambda p,y,t:Controller3D._advance_mission(fake,np.array(p,float),t,y)


def test_heading_must_finish_before_five_second_dwell_and_passage():
    fake,events,step=heading_fixture()
    assert step([.5,0,1.3],0.,100.) and fake._mission_dwell_until is None
    assert fake._mission_station_command.linear==0. and fake._mission_station_command.angular>0.
    assert step([.5,0,1.3],.98,101.)
    assert step([.5,0,1.3],.98,101.4) and fake._mission_dwell_until==106.
    assert step([.5,0,1.3],.98,105.99) and events==[]
    assert not step([.5,0,1.3],.98,106.) and fake._mission_index==1
    assert len(events)==1


def test_accepted_position_and_heading_drift_never_reopen_arrival_or_restart_hold():
    fake,events,step=heading_fixture()
    step([.5,0,1.3],1.,100.);step([.5,0,1.3],1.,100.4)
    assert fake._mission_dwell_until==105.
    assert step([.3,0,1.3],.8,104.)
    assert fake._mission_station_command is None and not fake._mission_reacquiring
    assert fake._mission_dwell_until==105. and fake._mission_index==0 and events==[]
    assert not step([.3,0,1.3],.8,105.)
    assert fake._mission_index==1 and len(events)==1


def test_final_acceptance_is_not_reopened_by_position_or_heading_drift():
    fake,events,step=heading_fixture()
    fake._mission_index=1
    assert step([3.5,0,1.3],-1.,100.)
    assert step([3.3,0,1.3],-.8,104.99)
    assert fake._mission_station_command is None and fake._mission_dwell_until==105.
    assert not step([3.3,0,1.3],-.8,105.)
    assert fake.follower.phase=='done' and events==[]


def test_both_tolerances_must_be_met_on_the_same_sample():
    fake,events,step=heading_fixture()
    assert not step([.39,0,1.3],1.,100.)
    assert step([.5,0,1.3],.8,101.)
    assert fake._mission_dwell_until is None  # earlier heading in range was outside position band
    fake._velocity[2]=.3
    assert step([.5,0,1.3],1.-np.deg2rad(4),102.)
    assert fake._mission_dwell_until==107. and events==[]


def test_position_drift_outside_unchanged_band_reacquires_before_rotating():
    fake,events,step=heading_fixture()
    step([.5,0,1.3],0.,100.)
    assert not step([.39,0,1.3],0.,101.)
    assert fake._mission_station_command is None and fake._mission_reacquiring
    assert fake._mission_dwell_until is None and events==[]
    assert step([.5,0,1.3],.9,102.) and not fake._mission_reacquiring
