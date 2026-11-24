"""Actual C++ speaker worker cancellation with dry_run=true; no SDK initialized."""
import json
import os
from pathlib import Path
import subprocess
import sys
import time
import wave

import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
binary=os.environ.get('G1_AUDIO_BRIDGE_BINARY','')
pytestmark=pytest.mark.skipif(not (binary and Path(binary).is_file()
    and os.environ.get('ROS_DOMAIN_ID','0').isdigit()
    and 1<=int(os.environ.get('ROS_DOMAIN_ID','0'))<=232 and os.environ.get('ROS_LOCALHOST_ONLY')=='1'),
    reason='Requires isolated localhost ROS domain and explicit audio bridge binary')


def test_real_dry_speaker_stop_ack_precedes_new_reply_and_next_stops_reply(tmp_path,monkeypatch):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile,DurabilityPolicy
    from std_msgs.msg import String
    import g1_nav3d.tour_node as module
    file=tmp_path/'speech.wav'
    with wave.open(str(file),'wb') as w:
        w.setnchannels(1);w.setsampwidth(2);w.setframerate(16000);w.writeframes(b'\0\0'*16000*4)
    class Cloud:
        model='test'
        def __init__(self,*a):pass
        def synthesize(self,text,cancelled):return str(file)
        def chat(self,messages,cancelled,on_text):return '测试回答。',[]
    monkeypatch.setattr(module,'MiniMaxClient',Cloud)
    log=tmp_path/'speaker.log'
    with log.open('w') as stream:
        process=subprocess.Popen([binary,'--ros-args','-p','dry_run:=true'],stdout=stream,stderr=subprocess.STDOUT)
    rclpy.init();node=module.TourNode();io=rclpy.create_node('tour_audio_worker_test')
    ex=SingleThreadedExecutor();ex.add_node(node);ex.add_node(io)
    audio,commands,output=[],[],[]
    io.create_subscription(String,'/nav3d/audio/status',lambda m:audio.append(json.loads(m.data)),QoSProfile(depth=10,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    io.create_subscription(String,'/nav3d/tour/command',lambda m:commands.append(json.loads(m.data)),10)
    io.create_subscription(String,'/nav3d/tour/output',lambda m:output.append(json.loads(m.data)),10)
    meta=io.create_publisher(String,'/nav3d/waypoint_state',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    nav=io.create_publisher(String,'/nav3d/tour/navigation',10)
    text=io.create_publisher(String,'/nav3d/tour/input',10)
    active=dict(active=True,token=123,index=0,route_ids=[0,1],tour_enabled=True,
                route=[dict(name='展厅',narration='欢迎来到展厅。',audio=''),dict(name='下一厅',narration='',audio='')])
    navigation=dict(stamp=123,index=0,active=True,arrived=True,enabled=True)
    heartbeat_at=0.
    def spin(seconds):
        nonlocal heartbeat_at
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            now=time.monotonic()
            if now>=heartbeat_at:
                meta.publish(String(data=json.dumps(active)))
                nav.publish(String(data=json.dumps(navigation)))
                heartbeat_at=now+.05
            ex.spin_once(timeout_sec=.015)
    def wait(predicate):
        end=time.monotonic()+5.
        while time.monotonic()<end and not predicate() and process.poll() is None:spin(.03)
        assert predicate(),(audio[-10:],output,node.player,log.read_text())
    try:
        # Discover the real worker before allowing the synthetic arrival.
        navigation['arrived']=False
        wait(lambda:node.audio.get_subscription_count()>0 and any(e.get('event')=='ready' for e in audio))
        navigation['arrived']=True
        wait(lambda:any(e.get('event')=='playing' for e in audio))
        first=next(e['request_id'] for e in audio if e.get('event')=='playing')
        text.publish(String(data='你好'));wait(lambda:any(e.get('event')=='stopped' and e['request_id']==first for e in audio))
        wait(lambda:len([e for e in audio if e.get('event')=='playing'])==2)
        second=[e for e in audio if e.get('event')=='playing'][-1]['request_id']
        text.publish(String(data='下一站'))
        wait(lambda:commands and any(e.get('event')=='stopped' and e['request_id']==second for e in audio))
        assert commands[-1]['action']=='next' and commands[-1]['stamp']==123
        assert not any(e.get('event')=='error' for e in audio)
        assert not any(e.get('role')=='error' for e in output)
    finally:
        node.destroy_node();io.destroy_node();ex.shutdown();rclpy.shutdown()
        process.terminate()
        try:process.wait(timeout=3.)
        except subprocess.TimeoutExpired:process.kill();process.wait()
