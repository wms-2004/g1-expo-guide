"""Silent, synthetic wake->ASR->tour->navigation tests, no real mic or SDK."""
import os
import time
import pytest
from test_asr_ros import speech

pytestmark=[pytest.mark.skipif(not(os.environ.get('ROS_DOMAIN_ID','0').isdigit()
    and 1<=int(os.environ.get('ROS_DOMAIN_ID','0'))<=232 and os.environ.get('ROS_LOCALHOST_ONLY')=='1'),
    reason='Requires isolated localhost DDS'),pytest.mark.parametrize('speech',[True],indirect=True)]


def say(h,text):
    h.cloud['result']=text
    before=h.cloud['calls']
    h.voice_frames(True,10);h.voice_frames(False,30)
    h.wait(lambda:h.cloud['calls']>before and h.tour.voice_id is None)
    h.spin(.1)


def test_unaddressed_speech_does_not_pause_or_send_commands(speech):
    h=speech;old=h.manager._mission_token
    h.voice_frames(True,10)
    assert not h.tour.paused and h.commands[-1].linear.x>.05
    h.voice_frames(False,30);h.wait(lambda:h.cloud['calls']==1 and h.tour.voice_id is None)
    assert h.manager._mission_token==old and not h.tour.paused and not h.tts


@pytest.mark.parametrize('alias',['小天','你好小天','你好，小天'])
def test_each_alias_can_issue_next_in_same_sentence(speech,alias):
    h=speech;old=h.manager._mission_token
    say(h,alias+'，下一站')
    h.wait(lambda:h.manager._mission_token!=old)
    assert h.manager.route_ids==[1]


def test_name_alone_opens_silent_followup_then_expiry_blocks_plain_command(speech):
    h=speech;old=h.manager._mission_token
    say(h,'小天')
    assert h.tour.paused and h.tour.wake_gate.awake(time.monotonic()) and not h.tts
    h.tour.wake_gate.deadline=time.monotonic()-1.
    say(h,'下一站')
    assert h.manager._mission_token==old and h.tour.paused
    say(h,'你好小天')
    say(h,'下一站')
    h.wait(lambda:h.manager._mission_token!=old)


def test_playback_ignores_background_but_wake_interrupts_and_advances(speech):
    h=speech
    h.manager.queue.route[0]['audio']=''
    h.manager.queue.route[0]['narration']='这里是第一个展厅，欢迎参观。'
    h.manager.publish();h.move([2.5,3.05])
    h.wait(lambda:any(e['action']=='play' for e in h.tts))
    first=[e for e in h.tts if e['action']=='play'][-1]['request_id']
    say(h,'今天天气真不错')
    assert h.tour.player['id']==first and not h.tour.paused
    assert not any(e['action']=='stop' for e in h.tts)
    old=h.manager._mission_token
    say(h,'你好小天，下一站')
    h.wait(lambda:h.manager._mission_token!=old)
    assert any(e['action']=='stop' and e['request_id']==first for e in h.tts)


def test_early_asr_prefix_wakes_but_only_final_result_can_move(speech):
    h=speech;old=h.manager._mission_token
    h.cloud['result']='你好小天，下一'
    h.voice_frames(True,65)
    h.wait(lambda:h.tour.paused and h.tour.voice_preview_woken)
    assert h.manager._mission_token==old and h.manager.route_ids==[0,1]
    h.cloud['result']='你好小天，下一站'
    h.voice_frames(False,30)
    h.wait(lambda:h.manager._mission_token!=old)
    assert h.cloud['calls']==2 and h.manager.route_ids==[1]


def test_background_onset_does_not_replace_a_confirmed_wake_utterance(speech):
    h = speech
    old = h.manager._mission_token
    h.cloud['result'] = '你好小天，下一'
    h.voice_frames(True, 65)
    h.wait(lambda: h.tour.voice_preview_woken)
    addressed = h.tour.voice_id
    h.cloud['result'] = '你好小天，下一站'
    h.cloud['gate'].clear()
    h.voice_frames(False, 30)
    h.wait(lambda: h.cloud['calls'] == 2)
    h.voice_frames(True, 10)
    assert h.asr.current != addressed and h.tour.voice_id == addressed
    h.cloud['gate'].set()
    h.wait(lambda: h.manager._mission_token != old)
    assert h.manager.route_ids == [1]


def test_wake_question_reaches_llm_without_prefix_and_reply_requires_new_wake(speech):
    h=speech;h.cloud['allow_chat']=True;old=h.manager._mission_token
    say(h,'你好小天，现在可以介绍一下吗？')
    h.wait(lambda:len(h.cloud['chats'])==1 and any(e['action']=='play' for e in h.tts))
    assert h.cloud['chats'][0][-1]['content']=='现在可以介绍一下吗?'
    assert h.tour.paused and not h.tour.wake_gate.awake(time.monotonic())
    say(h,'下一站')
    assert h.manager._mission_token==old and len(h.cloud['chats'])==1
    assert not any(e['action']=='stop' for e in h.tts)
    say(h,'小天，下一站')
    h.wait(lambda:h.manager._mission_token!=old)


def test_old_wake_asr_cannot_command_restarted_mission(speech):
    h=speech;h.cloud['result']='小天，下一站';h.cloud['gate'].clear()
    h.voice_frames(True,10);h.voice_frames(False,30)
    h.wait(lambda:h.cloud['calls']==1)
    assert h.action('cancel').success and h.action('start').success
    new=h.manager._mission_token
    h.cloud['gate'].set();h.spin(.5)
    assert h.manager._mission_token==new and h.manager.route_ids==[0,1]
