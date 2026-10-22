"""G1 mic->VAD->ASR->tour->navigation using synthetic PCM/cloud in isolated DDS."""
import os
from pathlib import Path
import sys
import threading
import time
import wave

import numpy as np
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from test_continuous_route_ros import MissionHarness

pytestmark=pytest.mark.skipif(not(os.environ.get('ROS_DOMAIN_ID','0').isdigit()
    and 1<=int(os.environ.get('ROS_DOMAIN_ID','0'))<=232 and os.environ.get('ROS_LOCALHOST_ONLY')=='1'),
    reason='Synthetic audio requires isolated localhost ROS domain')


@pytest.fixture
def speech(tmp_path,monkeypatch,request):
    import g1_nav3d.asr_node as speech_module
    import g1_nav3d.tour_node as tour_module
    from g1_nav3d.minimax_client import ProviderError
    state=dict(result='下一站',calls=0,gate=threading.Event(),allow_chat=False,chats=[]);state['gate'].set()
    wav=tmp_path/'silent_test_speech.wav'
    with wave.open(str(wav),'wb') as w:
        w.setnchannels(1);w.setsampwidth(2);w.setframerate(16000);w.writeframes(b'\0\0'*16000*3)
    class Frontend:
        def process(self,pcm,reference):return pcm,pcm[0]!=0,1000.
        def close(self):pass
    class Cloud:
        model='MiniMax-M3.1-Flash-Preview'
        def __init__(self,*a):pass
        def transcribe(self,pcm,cancelled):
            state['calls']+=1
            state['gate'].wait(3.)
            if state['result']=='ERROR':raise ProviderError('测试识别失败')
            return state['result']
        def chat(self,messages,*args):
            if not state['allow_chat']:raise AssertionError('Explicit next/empty must not invoke LLM')
            state['chats'].append(messages)
            return '这是模拟回答。',[]
        def synthesize(self,*a):return str(wav)
    monkeypatch.setattr(speech_module,'SpeexFrontend',Frontend)
    monkeypatch.setattr(speech_module,'MiniMaxClient',Cloud)
    monkeypatch.setattr(tour_module,'MiniMaxClient',Cloud)
    h=MissionHarness(tmp_path,monkeypatch,tour_enabled=True,asr_backend='minimax',wake_enabled=bool(getattr(request,'param',False)))
    h.asr=speech_module.SpeechRecognition();h.tour=tour_module.TourNode()
    assert not h.asr.capture and h.asr.reader is None,'Never open physical microphone in tests'
    for n in (h.asr,h.tour):h.executor.add_node(n)
    h.nodes=h.nodes+(h.asr,h.tour)
    from rclpy.qos import QoSProfile,DurabilityPolicy
    import json
    h.tts=[]
    h.io.create_subscription(h.String,'/nav3d/audio/request',lambda m:h.tts.append(json.loads(m.data)),10)
    h.audio_status=h.io.create_publisher(h.String,'/nav3d/audio/status',QoSProfile(depth=10,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    original=h.feed;heartbeat=[0.]
    def feed_audio():
        original()
        if time.monotonic()-heartbeat[0]>.25:
            h.audio_status.publish(h.String(data='{"event":"ready"}'));heartbeat[0]=time.monotonic()
    h.feed=feed_audio
    h.start([[3.05,3.05,0.],[8.05,3.05,0.]])
    voiced=(np.ones(320,dtype='<i2')*1001).tobytes();quiet=b'\0\0'*320
    def feed(voice,frames):
        for _ in range(frames):
            h.asr.last_packet=time.monotonic()
            h.asr.frames.put_nowait((time.monotonic(),voiced if voice else quiet))
            h.spin(.025)
    h.voice_frames=feed;h.cloud=state
    try:yield h
    finally:
        state['gate'].set();h.close()


def test_voice_onset_stops_before_cloud_and_next_bypasses_llm(speech):
    h=speech;old=h.manager._mission_token
    h.cloud['gate'].clear()
    h.voice_frames(True,10)
    h.wait(lambda:h.states[-1]=='tour_conversation')
    assert h.cloud['calls']==0 and h.commands[-1].linear.x==h.commands[-1].angular.z==0
    h.voice_frames(False,30);h.wait(lambda:h.cloud['calls']==1)
    assert h.manager._mission_token==old
    h.cloud['gate'].set()
    h.wait(lambda:h.manager._mission_token!=old)
    assert h.manager.route_ids==[1]
    h.wait(lambda:h.commands[-1].linear.x>.05)


def test_cancel_and_restart_ignore_old_asr_result(speech):
    h=speech;h.cloud['gate'].clear()
    h.voice_frames(True,10);h.voice_frames(False,30)
    h.wait(lambda:h.cloud['calls']==1)
    assert h.action('cancel').success
    assert h.action('start').success
    new=h.manager._mission_token
    h.wait(lambda:h.commands[-1].linear.x>.05)
    h.cloud['gate'].set();h.spin(.5)
    assert h.manager._mission_token==new and h.manager.route_ids==[0,1]
    assert h.manager.queue.index==0


def test_empty_asr_restores_temporary_hold_but_error_requires_continue(speech):
    h=speech;h.cloud['result']=''
    h.voice_frames(True,10);h.voice_frames(False,30)
    h.wait(lambda:h.cloud['calls']==1 and h.tour.voice_id is None)
    h.wait(lambda:h.commands[-1].linear.x>.05)
    h.cloud['result']='ERROR'
    h.voice_frames(True,10);h.voice_frames(False,30)
    h.wait(lambda:h.cloud['calls']==2 and h.tour.voice_id is None)
    h.spin(.2)
    assert h.tour.paused and h.commands[-1].linear.x==h.commands[-1].angular.z==0
    h.asr.abort('网络中断')
    h.spin(.1)
    assert h.tour.paused
