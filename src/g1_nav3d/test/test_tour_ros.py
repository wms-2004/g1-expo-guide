"""Actual ROS tour/manager/planner/controller, fake cloud/speaker, no SDK or robot DDS."""
from copy import deepcopy
import json
import os
from pathlib import Path
import sys
import threading
import time
import wave

import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from test_continuous_route_ros import MissionHarness

pytestmark=pytest.mark.skipif(not (os.environ.get('ROS_DOMAIN_ID','0').isdigit()
    and 1<=int(os.environ.get('ROS_DOMAIN_ID','0'))<=232 and os.environ.get('ROS_LOCALHOST_ONLY')=='1'),
    reason='Requires isolated localhost ROS domain; never runs against live robot')


@pytest.fixture
def tour(tmp_path,monkeypatch):
    import g1_nav3d.tour_node as module
    file=tmp_path/'speech.wav'
    with wave.open(str(file),'wb') as w:
        w.setnchannels(1);w.setsampwidth(2);w.setframerate(16000);w.writeframes(b'\0\0'*16000*2)
    class Cloud:
        model='MiniMax-M3.1-Flash-Preview'
        def __init__(self,*a):pass
        def synthesize(self,text,cancelled):return None if cancelled() else str(file)
        def chat(self,messages,cancelled,on_text):
            for _ in range(30):
                if cancelled():return '',[]
                time.sleep(.02)
            on_text('这是测试回答。')
            return '这是测试回答。',[]
    monkeypatch.setattr(module,'MiniMaxClient',Cloud)
    h=MissionHarness(tmp_path,monkeypatch,dwell_seconds=.3,tour_enabled=True)
    t=module.TourNode();h.executor.add_node(t);h.nodes=h.nodes+(t,);h.tour=t
    h.tts=[];h.outputs=[]
    h.io.create_subscription(h.String,'/nav3d/audio/request',lambda m:h.tts.append(json.loads(m.data)),10)
    h.io.create_subscription(h.String,'/nav3d/tour/output',lambda m:h.outputs.append(json.loads(m.data)),10)
    from rclpy.qos import QoSProfile,DurabilityPolicy
    h.audio_status=h.io.create_publisher(h.String,'/nav3d/audio/status',QoSProfile(depth=10,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    h.text=h.io.create_publisher(h.String,'/nav3d/tour/input',10)
    h.voice=h.io.create_publisher(h.String,'/audio_msg',10)
    feed=h.feed
    last_heartbeat=[0.]
    def with_audio():
        feed()
        if time.monotonic()-last_heartbeat[0] >= .25:
            h.audio_status.publish(h.String(data='{"event":"ready"}'))
            last_heartbeat[0]=time.monotonic()
    h.feed=with_audio
    h.spin(.3)
    values=[dict(position=[x,3.05,0.],orientation=None,audio='',name=f'展厅{i+1}',narration=f'这里是第{i+1}个展厅，欢迎参观。')
            for i,x in enumerate((3.05,6.05,10.05))]
    h.draft_pub.publish(h.String(data=json.dumps(dict(frame_id='map',waypoints=values))))
    h.wait(lambda:h.manager.queue.draft==values)
    assert h.action('start').success
    h.wait(lambda:h.commands and h.commands[-1].linear.x>.05)
    def utter(text):
        h.text.publish(h.String(data=text));h.spin(.15)
    h.utter=utter
    try:yield h
    finally:h.close()


def finish(h,request):
    h.audio_status.publish(h.String(data=json.dumps(dict(event='finished',request_id=request['request_id'],token=request['token']))))
    h.spin(.15)


def test_narration_holds_then_voice_interrupt_and_next_discard_stale_result(tour):
    h=tour
    first_stamp=h.manager._mission_token
    h.move([2.5,3.05]);h.wait(lambda:any(x['action']=='play' for x in h.tts))
    request=deepcopy([x for x in h.tts if x['action']=='play'][-1])
    h.spin(.5)
    assert h.manager.queue.index==0 and not h.passed
    assert h.commands[-1].linear.x==h.commands[-1].angular.z==0
    h.voice.publish(h.String(data='{"type":"asr","text":"这个展厅介绍什么？"}'))
    h.wait(lambda:h.states[-1]=='tour_conversation')
    assert h.tts[-1]['action']=='stop'
    h.utter('下一站')
    h.wait(lambda:h.manager._mission_token!=first_stamp)
    h.wait(lambda:h.manager.route_ids==[1,2] and h.commands[-1].linear.x>.05)
    finish(h,request)
    h.spin(.9)
    assert not any(x.get('role')=='assistant' for x in h.outputs), 'Cancelled cloud reply must never speak'
    assert h.manager.queue.route[0]['name']=='展厅2'
    assert not any(x['action']=='play' and x['request_id']!=request['request_id'] for x in h.tts)


def test_future_skip_replans_remaining_route_and_final_speech_gates_completion(tour):
    h=tour
    h.utter('跳过第二站')
    assert h.manager.skipped_ids=={1} and h.tour.paused
    h.utter('继续')
    h.wait(lambda:h.commands[-1].linear.x>.05)
    h.move([2.5,3.05]);h.wait(lambda:any(x['action']=='play' for x in h.tts))
    first=[x for x in h.tts if x['action']=='play'][-1]
    finish(h,first)
    h.wait(lambda:h.manager.route_ids==[2])
    h.wait(lambda:h.commands[-1].linear.x>.05)
    h.move([9.5,3.05]);h.wait(lambda:len([x for x in h.tts if x['action']=='play'])==2)
    final=[x for x in h.tts if x['action']=='play'][-1]
    h.spin(.5)
    assert h.manager.queue.active and not h.reached
    finish(h,final)
    h.wait(lambda:not h.manager.queue.active)
    assert h.manager.queue.state=='completed' and len(h.reached)==1


def test_dialogue_stays_paused_until_resume_and_cancel_cannot_be_revived(tour):
    h=tour
    h.utter('你好')
    h.wait(lambda:h.states[-1]=='tour_conversation')
    h.wait(lambda:any(x.get('role')=='assistant' for x in h.outputs))
    h.wait(lambda:any(x['action']=='play' for x in h.tts))
    request=[x for x in h.tts if x['action']=='play'][-1]
    finish(h,request);h.spin(.3)
    assert h.commands[-1].linear.x==h.commands[-1].angular.z==0 and h.tour.paused
    h.utter('继续');h.wait(lambda:h.commands[-1].linear.x>.05)
    assert h.action('cancel').success
    h.utter('下一站');h.spin(.5)
    assert not h.manager.queue.active and h.controller._goal_request is None
    assert h.commands[-1].linear.x==h.commands[-1].angular.z==0


def test_tour_process_loss_holds_zero_and_old_lease_cannot_release(tour):
    h=tour
    for timer in h.tour.timers: timer.cancel()
    h.spin(2.3)
    assert h.states[-1]=='tour_connection_lost' and h.manager.queue.active
    assert h.commands[-1].linear.x==h.commands[-1].angular.z==0


def test_short_next_command_can_interrupt_narration_containing_next_word(tour):
    h=tour
    h.tour.echoes.append((time.monotonic(), '欢迎来到展厅，下一站还有更多内容。'))
    old=h.manager._mission_token
    h.voice.publish(h.String(data='下一站'))
    h.wait(lambda:h.manager._mission_token!=old)
    assert h.manager.route_ids==[1,2]


def test_interrupted_narration_restarts_unfinished_sentence_then_releases(tour):
    h=tour
    h.move([2.5,3.05]);h.wait(lambda:any(x['action']=='play' for x in h.tts))
    first=deepcopy([x for x in h.tts if x['action']=='play'][-1])
    h.utter('暂停')
    h.wait(lambda:h.tts[-1]['action']=='stop')
    h.audio_status.publish(h.String(data=json.dumps(dict(event='stopped',request_id=first['request_id'],token=first['token']))))
    h.spin(.15);h.utter('继续')
    h.wait(lambda:len([x for x in h.tts if x['action']=='play'])==2)
    replay=[x for x in h.tts if x['action']=='play'][-1]
    assert replay['request_id']!=first['request_id'] and replay['file']==first['file']
    finish(h,first) # Old completion must not complete the replay.
    assert h.manager.queue.index==0
    finish(h,replay)
    try:
        h.wait(lambda:h.manager.queue.index==1)
    except AssertionError:
        pytest.fail('Interrupted replay did not release: '+repr(dict(
            player=h.tour.player, pending=list(h.tour.pending), synth=h.tour.synth_pending,
            paused=h.tour.paused, release=h.tour.release, state=h.tour.last_state,
            offset=h.tour.station_offset, gate=vars(h.controller.tour_gate))))
    assert len(h.missions)==1
