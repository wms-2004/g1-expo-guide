"""Audio persistence, stationary arrival and request-correlated completion."""
from copy import deepcopy
import json
import math
from pathlib import Path
import sys
from types import MethodType, SimpleNamespace
import wave

import numpy as np
import pytest
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from g1_nav3d.audio import audio_duration, import_audio
from g1_nav3d.waypoints import WaypointQueue, read_mission, save_mission, validate_waypoints
from g1_nav3d.waypoint_node import WaypointManager
from g1_nav3d.stationary import StationaryObserver
from g1_nav3d.tour_contract import TourGate


def wav(path, rate=16000, channels=1, seconds=.2):
    with wave.open(str(path), 'wb') as f:
        f.setnchannels(channels); f.setsampwidth(2); f.setframerate(rate)
        f.writeframes(b'\x00\x00'*int(rate*seconds)*channels)
    return path


def test_audio_import_is_persistent_and_normalizes_stereo(tmp_path):
    source = wav(tmp_path/'介绍音频.wav', rate=44100, channels=2)
    imported = import_audio(source, tmp_path/'assets')
    assert audio_duration(imported) == pytest.approx(.2, abs=.001)
    assert import_audio(source, tmp_path/'assets') == imported
    source.unlink()
    assert audio_duration(imported) > 0
    assert len(list((tmp_path/'assets').iterdir())) == 1


def test_audio_and_heading_survive_yaml_and_reordering(tmp_path):
    first = str(wav(tmp_path/'first.wav')); second = str(wav(tmp_path/'second.wav'))
    values = [dict(position=[0,0,0],orientation=[0,0,math.sin(.5),math.cos(.5)],audio=first),
              dict(position=[1,0,0],orientation=None,audio=second)]
    queue = WaypointQueue(); queue.replace(values[::-1])
    mission = tmp_path/'mission.yaml'; save_mission(mission,queue.draft)
    loaded = read_mission(mission)
    assert loaded == queue.draft and loaded[1]['audio'] == first
    assert loaded[1]['orientation'] == pytest.approx(values[0]['orientation'])
    assert validate_waypoints([[1,2,0]])[0]['audio'] == ''
    with pytest.raises(ValueError): validate_waypoints([dict(position=[0,0,0],audio={})])


def test_missing_truncated_and_wrong_rate_files_are_rejected(tmp_path):
    with pytest.raises(ValueError,match='不存在'): audio_duration(tmp_path/'missing.wav')
    stereo = wav(tmp_path/'stereo.wav',channels=2)
    with pytest.raises(ValueError,match='转换'): audio_duration(stereo)
    truncated = wav(tmp_path/'broken.wav'); truncated.write_bytes(truncated.read_bytes()[:-20])
    with pytest.raises(ValueError,match='不完整'): audio_duration(truncated)
    bad = tmp_path/'not_audio.mp3'; bad.write_text('not media')
    with pytest.raises(ValueError,match='解码'): import_audio(bad,tmp_path/'assets')
    assert not list((tmp_path/'assets').iterdir())


def manager(tmp_path, monkeypatch):
    import g1_nav3d.waypoint_node as module
    clock = [10.]; monkeypatch.setattr(module.time,'monotonic',lambda:clock[0])
    queue = WaypointQueue(); queue.replace([
        dict(position=[1,0,0],orientation=None,audio=str(wav(tmp_path/'a.wav'))),
        dict(position=[2,0,0],orientation=[0,0,1,0],audio=str(wav(tmp_path/'b.wav')))])
    queue.start(); queue.token = 1000000000
    goal = PoseStamped(); goal.header.frame_id='map'; goal.header.stamp.sec=1
    audio=[]; dispatched=[]; cancels=[]
    node = SimpleNamespace(queue=queue,frame='map',active_goal=goal,audio_request=None,
        duplex_control=False,duplex_owner=None,terminal_stamp=None,
        continuous=False,_mission_token=None,cfg={'mission':{'waypoint_dwell_seconds':0.}},
        velocity=np.zeros(3),hardware_velocity=np.zeros(3),velocity_time=10.,hardware_time=10.,
        stationary=StationaryObserver(),
        stable_since=None,hold_deadline=None,audio_ready_time=10.,message='',
        audio_pub=SimpleNamespace(publish=lambda m:audio.append(json.loads(m.data))),
        cancel_pub=SimpleNamespace(publish=cancels.append),publish=lambda:None,
        dispatch=lambda:dispatched.append(queue.index))
    for name in ('on_reached','standing','tick','audio_finished','on_audio','cancel','stop_audio','on_velocity','on_hardware'):
        setattr(node,name,MethodType(getattr(WaypointManager,name),node))
    def tick(delta=0.):
        end = clock[0]+delta
        while clock[0]+1e-9 < end:
            clock[0] = min(end, clock[0]+.1)
            odom = Odometry(); odom.pose.pose.orientation.w = 1.
            odom.twist.twist.linear.x, odom.twist.twist.linear.y, odom.twist.twist.angular.z = map(float, node.velocity) if node.velocity is not None else (float('nan'), 0., 0.)
            node.on_velocity(odom)
            hardware = Twist()
            hardware.linear.x, hardware.linear.y, hardware.angular.z = map(float, node.hardware_velocity)
            node.on_hardware(hardware)
            node.audio_ready_time = clock[0]
            node.tick()
        if delta == 0.:
            node.tick()
    return node,goal,audio,dispatched,cancels,tick


def test_each_stop_waits_for_stationarity_and_its_own_audio_completion(tmp_path,monkeypatch):
    node,goal,audio,dispatch,_,tick=manager(tmp_path,monkeypatch)
    node.on_reached(goal); node.on_reached(goal)
    assert node.queue.state=='settling' and node.queue.index==0 and not dispatch
    node.hardware_velocity[0]=.2;tick(1.5);assert not audio
    node.hardware_velocity[:]=0;node.velocity[0]=.2;tick(1.5);assert not audio
    node.velocity[:]=0;tick();tick(1.5)
    assert audio[0]['action']=='play' and node.queue.state=='playing' and not dispatch
    request=audio[0]
    node.on_audio(String(data=json.dumps(dict(event='finished',request_id='old',token=request['token']))))
    assert node.queue.state=='playing'
    receipt=dict(event='finished',request_id=request['request_id'],token=request['token'])
    node.on_audio(String(data=json.dumps(receipt)));node.on_audio(String(data=json.dumps(receipt)))
    assert node.queue.state=='audio_settling' and not dispatch
    tick();tick(1.5)
    assert dispatch==[1] and node.queue.index==1


def test_station_voice_holds_until_current_unpaused_release(tmp_path, monkeypatch):
    node, goal, audio, dispatch, _, tick = manager(tmp_path, monkeypatch)
    node.station_tour = TourGate(True)
    node.station_tour.reset(node.queue.token)
    node.on_reached(goal)
    tick(1.6)
    assert node.queue.state == 'playing' and not audio and not dispatch
    def receive(seq, stamp, released, paused):
        WaypointManager.on_station_tour_control(node, String(data=json.dumps(dict(
            stamp=stamp, index=0, session='voice', seq=seq, paused=paused, release=released))))
        tick(.1)
    receive(1, node.queue.token-1, True, False)
    receive(2, node.queue.token, True, True)
    receive(3, node.queue.token, False, False)
    assert not dispatch and node.station_tour.released == -1
    receive(4, node.queue.token, True, False)
    assert dispatch == [1]


def test_position_correction_keeps_current_waypoint_and_arrival_token(tmp_path,monkeypatch):
    node,goal,audio,dispatch,cancels,tick=manager(tmp_path,monkeypatch)
    for reason in ('braking_goal','correcting_goal_position','aligning_goal_yaw'):
        WaypointManager.on_controller(node,String(data=reason))
        assert node.queue.active and node.queue.index==0
        assert node.queue.token==1000000000 and node.active_goal is goal
    assert not cancels and not dispatch and not audio
    node.on_reached(goal);tick();tick(1.5)
    assert node.queue.state=='playing' and len(audio)==1


def test_cancel_during_playback_stops_audio_and_rejects_late_feedback(tmp_path,monkeypatch):
    node,goal,audio,dispatch,cancels,tick=manager(tmp_path,monkeypatch)
    node.on_reached(goal);tick();tick(1.5);request=audio[0]
    node.cancel('cancelled','cancel')
    assert cancels and audio[-1]['action']=='stop'
    assert audio[-1]['request_id']==request['request_id'] and not node.queue.active
    node.on_audio(String(data=json.dumps(dict(event='finished',request_id=request['request_id'],token=request['token']))))
    tick(1.5);assert not dispatch and node.queue.index==0


@pytest.mark.parametrize('event',['error','stopped'])
def test_playback_failure_keeps_next_waypoint_unissued(tmp_path,monkeypatch,event):
    node,goal,audio,dispatch,cancels,tick=manager(tmp_path,monkeypatch)
    node.on_reached(goal);tick();tick(1.5);request=audio[0]
    node.on_audio(String(data=json.dumps(dict(event=event,request_id=request['request_id'],token=request['token']))))
    assert node.queue.state=='audio_error' and not node.queue.active and cancels and not dispatch


def test_audio_watchdog_and_missing_velocity_cannot_advance(tmp_path,monkeypatch):
    node,goal,audio,dispatch,cancels,tick=manager(tmp_path,monkeypatch)
    node.on_reached(goal);node.velocity=None;tick(1.5)
    assert not audio and not dispatch
    tick(11.);assert cancels and not node.queue.active


def test_editing_coordinates_keeps_existing_audio_and_heading(tmp_path):
    from g1_nav3d.waypoint_panel import WaypointPanel
    values=[dict(position=[1,2,0],orientation=None,audio='first.wav'),
            dict(position=[3,4,0],orientation=None,audio='second.wav')]
    published=[]
    panel=SimpleNamespace(values=values,selected=lambda:0,
        input=lambda:dict(position=[5,6,0],orientation=[0,0,1,0]),publish=published.append,
        edit=lambda callback:callback())
    WaypointPanel.update(panel)
    assert published[-1][0]['audio']=='first.wav' and published[-1][0]['orientation']==[0,0,1,0]
    WaypointPanel.move(panel,1)
    assert [w['audio'] for w in published[-1]]==['second.wav','first.wav']
    WaypointPanel.clear_audio(panel)
    assert published[-1][0]['audio']=='' and published[-1][1]['audio']=='second.wav'
