"""Tour isolation, command grounding, persisted content and provider protocols."""
import json
from pathlib import Path
import sys

import pytest
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from g1_nav3d.tour_contract import TourGate, asr_text
from g1_nav3d.tour_intents import explicit_command, validate_model_command
from g1_nav3d.minimax_client import MiniMaxClient, ProviderError, load_key, speech_segments, amplify_pcm
from g1_nav3d.waypoints import validate_waypoints, read_mission, save_mission


def test_gate_requires_current_token_session_order_index_and_fresh_lease():
    gate = TourGate(True); gate.reset(100)
    assert gate.hold(1) == 'tour_connection_lost'
    msg = dict(stamp=100, session='session', seq=1, index=0, paused=False, release=False)
    assert gate.receive(msg, 0, 1) and not gate.hold(2.99)
    assert gate.hold(3.01) == 'tour_connection_lost'
    for patch in (dict(stamp=99), dict(seq=1), dict(index=1), dict(session='old'), dict(paused='false')):
        assert not gate.receive(dict(msg, seq=2, **patch) if 'seq' not in patch else dict(msg, **patch), 0, 3)
    assert gate.receive(dict(msg, seq=2, paused=True, release=True), 0, 3)
    assert gate.hold(3.1) == 'tour_conversation' and gate.released == 0
    gate.reset(200)
    assert gate.released == -1 and gate.session is None
    assert not gate.receive(dict(msg, seq=3), 0, 4)


@pytest.mark.parametrize('raw, expected', [
    ('下一站', '下一站'), ('{"type":"asr","text":"继续"}', '继续'),
    ('{"data":{"text":"你好"}}', '你好'), ('{"type":"tts","text":"下一站"}', ''),
    ('{"final":false,"text":"下一站"}', ''), ('{"event":"wake","text":"你好"}', ''),
    ('{"type":"asr_partial","text":"下一站"}', ''), ('[]', ''),
    ('{"role":"assistant","text":"下一站"}', '')])
def test_asr_rejects_tts_and_partial_events(raw, expected):
    assert asr_text(raw) == expected


def test_skip_resolves_original_ids_and_duplicate_names_do_not_guess():
    route = [dict(name='大厅'), dict(name='展厅'), dict(name='大厅')]; ids = [1, 3, 5]
    assert explicit_command('请跳过第四站', route, ids) == dict(action='skip', target=3)
    assert explicit_command('跳过展厅', route, ids) == dict(action='skip', target=3)
    assert explicit_command('跳过下一站', route, ids) == dict(action='skip', target=3)
    assert explicit_command('跳过当前站', route, ids) == dict(action='skip', target=1)
    assert explicit_command('跳过大厅', route, ids) == dict(action='invalid')
    for text in ('不要去下一站', '下一站是什么？', '可以跳过第四站吗？', '如果去下一站', '请解释下一站'):
        assert explicit_command(text, route, ids) is None
        call = dict(name='tour_command', arguments='{"action":"next"}')
        assert validate_model_command(call, text, route, ids) is None


def test_metadata_roundtrip_and_invalid_text_is_atomic(tmp_path):
    path = tmp_path/'mission.yaml'
    values = validate_waypoints([dict(position=[1,2,0], name='展厅', narration='这里是展厅。')])
    save_mission(path, values)
    assert read_mission(path) == values
    for field in ('name', 'narration'):
        with pytest.raises(ValueError):
            validate_waypoints([dict(position=[1,2,0], **{field: []})])


class Response:
    def __init__(self, lines=None, body=None): self.lines, self.body = lines, body
    def __enter__(self): return self
    def __exit__(self, *args): pass
    def __iter__(self): return iter(self.lines)
    def read(self, n): return json.dumps(self.body).encode()


def test_streamed_llm_ignores_thinking_and_rejects_truncation():
    client = MiniMaxClient(key_loader=lambda: 'test')
    lines = [b'data: '+json.dumps(dict(choices=[dict(delta=d, finish_reason=reason)])).encode()+b'\n'
             for d, reason in [(dict(reasoning_content='private reasoning'),None), (dict(content='你好'),'stop')]]
    payloads=[]
    client._open=lambda path,payload: payloads.append((path,payload)) or Response(lines)
    pieces=[]
    assert client.chat([],lambda:False,pieces.append)==('你好',[])
    assert pieces==['你好'] and payloads[0][1]['model']=='MiniMax-M3.1-Flash-Preview'
    assert payloads[0][1]['reasoning_effort']=='low'
    client._open=lambda *a: Response(lines[:1])
    with pytest.raises(ProviderError): client.chat([],lambda:False)


def test_tts_pcm_cache_and_stale_generation_cannot_produce_audio(tmp_path, monkeypatch):
    monkeypatch.setenv('XDG_CACHE_HOME',str(tmp_path))
    client=MiniMaxClient(key_loader=lambda:'test')
    client._open=lambda *a:Response(body=dict(base_resp=dict(status_code=0),data=dict(audio='0000'*1600)))
    assert client.synthesize('测试',lambda:True) is None
    file=client.synthesize('测试')
    from g1_nav3d.audio import audio_duration
    assert audio_duration(file)==.1
    client._open=lambda *a: (_ for _ in ()).throw(AssertionError('cache not used'))
    assert client.synthesize('测试')==file
    assert max(map(len,speech_segments('测试。'*500))) <= 160


def test_private_key_permissions(monkeypatch,tmp_path):
    monkeypatch.delenv('MINIMAX_API_KEY',raising=False)
    file=tmp_path/'key'; file.write_text('test-key'); file.chmod(0o644)
    monkeypatch.setenv('MINIMAX_KEY_FILE',str(file))
    with pytest.raises(ProviderError,match='600'):load_key()
    file.chmod(0o600)
    assert load_key()=='test-key'


def test_speech_gain_preserves_waveform_and_limits_full_scale_peaks():
    import struct
    pcm = struct.pack('<5h', 0, 1000, -1000, 16000, -16000)
    assert struct.unpack('<5h', amplify_pcm(pcm, 1.5)) == (0, 1500, -1500, 24000, -24000)
    loud = struct.pack('<3h', 32767, -32768, 1000)
    result = struct.unpack('<3h', amplify_pcm(loud, 1.5))
    assert max(map(abs, result)) <= round(.95*32767)
    assert result[0] > 0 > result[1] and result[2] > 0
    assert amplify_pcm(pcm, 1.) == pcm
    assert amplify_pcm(b'\0\0'*50, 1.5) == b'\0\0'*50


@pytest.mark.parametrize('gain', [0, -1, 4, float('inf'), float('nan'), 'bad'])
def test_invalid_speech_gain_rejected_before_cloud_request(tmp_path, monkeypatch, gain):
    monkeypatch.setenv('XDG_CACHE_HOME', str(tmp_path))
    client = MiniMaxClient(dict(tts_gain=gain), key_loader=lambda: 'test')
    client._open = lambda *a: (_ for _ in ()).throw(AssertionError('must not call cloud'))
    with pytest.raises(ProviderError, match='tts_gain'): client.synthesize('测试')


def test_gain_has_separate_cache_and_is_applied_to_generated_pcm(tmp_path, monkeypatch):
    import struct
    import wave
    monkeypatch.setenv('XDG_CACHE_HOME', str(tmp_path))
    client = MiniMaxClient(key_loader=lambda: 'test')
    pcm = struct.pack('<2h', 1000, -1000)*800
    calls = []
    def reply(*args):
        calls.append(args)
        return Response(body=dict(base_resp=dict(status_code=0), data=dict(audio=pcm.hex())))
    client._open = reply
    normal = client.synthesize('测试')
    client.config['tts_gain'] = 1.5
    loud = client.synthesize('测试')
    assert normal != loud and len(calls) == 2
    with wave.open(loud, 'rb') as wav:
        assert wav.readframes(2) == struct.pack('<2h', 1500, -1500)
    assert client.synthesize('测试') == loud and len(calls) == 2
