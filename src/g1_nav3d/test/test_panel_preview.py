"""Panel preview lifecycle, with fake widgets/cloud/publisher; never initializes ROS."""
from concurrent.futures import Future
import json
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace
import wave

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from g1_nav3d.waypoint_panel import WaypointPanel
from g1_nav3d.minimax_client import ProviderError


class Value:
    def __init__(self, text=''): self.text = text
    def get(self, *args): return self.text
    def set(self, text): self.text = text


@pytest.fixture
def panel(tmp_path, monkeypatch):
    monkeypatch.setattr('g1_nav3d.waypoint_panel.rclpy.ok', lambda: True)
    p = WaypointPanel.__new__(WaypointPanel)
    p.active, p.import_future = False, None
    p.preview_id = p.preview_future = p.preview_deadline = None
    p.preview_cancel = threading.Event()
    p.audio_ready_time = time.monotonic()
    p.message, p.preview_message = Value(), Value()
    p.narration = Value('尚未保存的讲解文字')
    p.values = [dict(audio='')]
    p.selected = lambda: 0
    p.sent = []
    p.audio_pub = SimpleNamespace(publish=lambda m: p.sent.append(json.loads(m.data)), get_subscription_count=lambda: 1)
    p.calls = []
    def submit(fn, *args):
        p.calls.append((fn, args))
        return Future()
    p.pool = SimpleNamespace(submit=submit)
    p.preview_client = SimpleNamespace(synthesize=lambda *a: None)
    p.file = tmp_path / 'speech.wav'
    with wave.open(str(p.file), 'wb') as w:
        w.setnchannels(1); w.setsampwidth(2); w.setframerate(16000); w.writeframes(b'\0\0' * 3200)
    return p


def test_unsaved_text_is_synthesized_then_played_only_after_completion(panel):
    p = panel
    p.values[0]['audio'] = 'old-audio.wav'
    p.preview()
    assert p.calls[0][1][0] == '尚未保存的讲解文字'
    assert p.sent == [] and '合成' in p.preview_message.text
    p.preview_future.set_result(str(p.file)); p.poll_preview()
    assert len(p.sent) == 1 and p.sent[0]['action'] == 'play'
    p.audio_state(SimpleNamespace(data=json.dumps(dict(event='finished', request_id=p.preview_id))))
    assert p.preview_id is None and p.preview_message.text == '试听完成'


def test_cancelled_cloud_result_can_never_play(panel):
    p = panel
    p.preview(); future = p.preview_future
    p.stop_preview(); future.set_result(str(p.file)); p.poll_preview()
    assert not any(m['action'] == 'play' for m in p.sent)
    assert p.preview_id is None


def test_provider_failure_stays_visible_in_preview_status(panel):
    p = panel
    p.preview(); p.preview_future.set_exception(ProviderError('MiniMax 网络连接失败或超时'))
    p.poll_preview()
    assert '网络连接失败' in p.preview_message.text and p.preview_id is None
    assert not any(m['action'] == 'play' for m in p.sent)


@pytest.mark.parametrize('condition', ['mission_started', 'speaker_offline'])
def test_delayed_result_cannot_play_after_mission_start_or_speaker_loss(panel, condition):
    p = panel
    p.preview()
    if condition == 'mission_started': p.active = True
    else: p.audio_ready_time = 0.
    p.preview_future.set_result(str(p.file)); p.poll_preview()
    assert not any(m['action'] == 'play' for m in p.sent)
    assert p.preview_id is None and '失败' in p.preview_message.text


def test_file_fallback_and_missing_content_and_offline_errors(panel):
    p = panel
    p.narration.text = ''
    p.preview(); assert '请先填写' in p.preview_message.text and not p.sent
    p.values[0]['audio'] = str(p.file)
    p.audio_ready_time = 0.; p.preview()
    assert '未就绪' in p.preview_message.text and not p.sent
    p.audio_ready_time = time.monotonic(); p.preview()
    assert p.sent[-1]['action'] == 'play' and not p.calls


def test_no_unbounded_synthesis_queue_and_cancelled_results_do_not_replace_new_preview(panel):
    p = panel
    p.preview(); first = p.preview_future
    p.preview(); assert len(p.calls) == 1
    p.stop_preview(); p.preview(); assert len(p.calls) == 1
    first.set_result(str(p.file)); p.poll_preview(); p.preview()
    assert len(p.calls) == 2
    p.preview_future.set_result(str(p.file)); p.poll_preview()
    assert len([m for m in p.sent if m['action'] == 'play']) == 1


def test_playback_failure_and_timeout_are_visible(panel):
    p = panel
    p.preview(); p.preview_future.set_result(str(p.file)); p.poll_preview()
    request = p.preview_id
    p.audio_state(SimpleNamespace(data=json.dumps(dict(event='error', request_id='old', message='ignore'))))
    assert p.preview_id == request
    p.audio_state(SimpleNamespace(data=json.dumps(dict(event='error', request_id=request, message='busy'))))
    assert 'busy' in p.preview_message.text and p.preview_id is None
    p.preview(); p.preview_future.set_result(str(p.file)); p.poll_preview()
    p.preview_deadline = time.monotonic()-1.; p.poll_preview()
    assert p.sent[-1]['action'] == 'stop' and '超时' in p.preview_message.text
