"""MiniMax China transport. Credentials and generated speech stay outside nav_ws."""
import hashlib
import io
import json
import math
import os
from pathlib import Path
import re
import urllib.error
import urllib.request
import wave
import uuid


class ProviderError(RuntimeError):
    pass


def amplify_pcm(pcm, gain):
    """Raise 16-bit little-endian speech level without clipping its peaks."""
    import array
    import sys
    if not math.isfinite(gain) or not .1 <= gain <= 3.:
        raise ProviderError('tts_gain 必须在 0.1～3.0 之间')
    if gain == 1.:
        return pcm
    samples = array.array('h')
    samples.frombytes(pcm)
    if sys.byteorder != 'little':
        samples.byteswap()
    peak = max((abs(x) for x in samples), default=0)
    effective = min(gain, .95*32767/peak) if gain > 1. and peak else gain
    samples = array.array('h', (round(x*effective) for x in samples))
    if sys.byteorder != 'little':
        samples.byteswap()
    return samples.tobytes()


class _NoRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, *args, **kwargs):
        return None  # Never forward Authorization to a different origin.


def load_key():
    key = os.environ.get('MINIMAX_API_KEY', '').strip()
    if key:
        return key
    path = Path(os.environ.get('MINIMAX_KEY_FILE', '~/.config/g1_tour/minimax.key')).expanduser()
    if not path.is_file():
        raise ProviderError('未配置 MiniMax Key：~/.config/g1_tour/minimax.key')
    if path.stat().st_mode & 0o077:
        raise ProviderError('MiniMax Key 文件权限必须为 600')
    key = path.read_text().strip()
    if not key:
        raise ProviderError('MiniMax Key 为空')
    return key


TOOLS = [dict(type='function', function=dict(name='tour_command',
    description='仅在用户明确要求移动或跳过站点时调用；询问和否定句不得调用。站点编号使用原始编号。',
    parameters=dict(type='object', properties=dict(
        action=dict(type='string', enum=['next', 'skip', 'resume', 'pause']),
        target=dict(type='integer', description='skip 时必填，原始站点编号，从 1 开始')),
        required=['action'], additionalProperties=False)))]


class MiniMaxClient:
    def __init__(self, config=None, key_loader=load_key):
        self.config = config or {}
        self.key_loader = key_loader
        self.model = self.config.get('model', 'MiniMax-M3.1-Flash-Preview')
        self.opener = urllib.request.build_opener(_NoRedirect())

    def _open(self, path, payload):
        return self._request(path, json.dumps(payload, ensure_ascii=False).encode(), 'application/json')

    def _request(self, path, body, content_type):
        request = urllib.request.Request('https://api.minimax.cn/v1/'+path,
            data=body,
            headers={'Authorization': 'Bearer '+self.key_loader(), 'Content-Type': content_type})
        try:
            return self.opener.open(request, timeout=35)
        except urllib.error.HTTPError as exc:
            # Provider messages may echo request input; expose only HTTP code.
            raise ProviderError(f'MiniMax HTTP {exc.code}；请检查权限、配额和网络') from None
        except (urllib.error.URLError, TimeoutError, OSError):
            raise ProviderError('MiniMax 网络连接失败或超时') from None

    def transcribe(self, pcm, cancelled=lambda: False):
        """Bounded in-memory 16 kHz mono utterance; no raw microphone files saved."""
        if not isinstance(pcm, bytes) or not 3200 <= len(pcm) <= 32000*16 or len(pcm) % 2:
            raise ProviderError('ASR 音频必须为 0.1～16 秒的 16kHz 单声道 PCM')
        if cancelled():
            return ''
        buffer = io.BytesIO()
        with wave.open(buffer, 'wb') as wav:
            wav.setnchannels(1); wav.setsampwidth(2); wav.setframerate(16000); wav.writeframes(pcm)
        boundary = 'g1tour'+uuid.uuid4().hex
        parts = []
        for key, value in [('model', 'asr-1.0'), ('response_format', 'json'), ('stream', 'false')]:
            parts.append(f'--{boundary}\r\nContent-Disposition: form-data; name="{key}"\r\n\r\n{value}\r\n'.encode())
        parts += [f'--{boundary}\r\nContent-Disposition: form-data; name="file"; filename="utterance.wav"\r\nContent-Type: audio/wav\r\n\r\n'.encode(),
                  buffer.getvalue(), f'\r\n--{boundary}--\r\n'.encode()]
        with self._request('speech_to_text', b''.join(parts), 'multipart/form-data; boundary='+boundary) as stream:
            raw = stream.read(128*1024+1)
        if cancelled():
            return ''
        if len(raw) > 128*1024:
            raise ProviderError('ASR 响应过大')
        data = json.loads(raw)
        self._check(data)
        text = data.get('text')
        if not isinstance(text, str) or len(text) > 2000:
            raise ProviderError('MiniMax ASR 未返回有效文本')
        return text.strip()

    @staticmethod
    def _check(data):
        status = data.get('base_resp') or {}
        if status.get('status_code', 0) != 0 or data.get('error'):
            raise ProviderError('MiniMax 请求失败，状态码 '+str(status.get('status_code', 'API_ERROR')))

    def chat(self, messages, cancelled, on_text=lambda text: None):
        payload = dict(model=self.model, messages=messages, tools=TOOLS,
                       reasoning_effort='low', max_tokens=2048, stream=True)
        text, calls = '', {}
        finished = False
        with self._open('chat/completions', payload) as stream:
            for line in stream:
                if cancelled():
                    return '', []
                if len(line) > 2*1024*1024:
                    raise ProviderError('MiniMax 流式响应过大')
                if not line.startswith(b'data:'):
                    continue
                raw = line[5:].strip()
                if raw == b'[DONE]':
                    finished = True
                    break
                data = json.loads(raw)
                self._check(data)
                for choice in data.get('choices', []):
                    delta = choice.get('delta', {})
                    piece = delta.get('content') or ''
                    if piece:
                        text += piece
                        if len(text) > 8000:
                            raise ProviderError('回答过长，请缩短问题')
                        on_text(piece)
                    for call in delta.get('tool_calls', []):
                        index = call.get('index', 0)
                        item = calls.setdefault(index, dict(name='', arguments=''))
                        fn = call.get('function', {})
                        item['name'] += fn.get('name', '')
                        item['arguments'] += fn.get('arguments', '')
                        if len(item['arguments']) > 4096 or len(calls) > 4:
                            raise ProviderError('无效的导航指令响应')
                    if choice.get('finish_reason'):
                        if choice['finish_reason'] not in ('stop', 'tool_calls'):
                            raise ProviderError('MiniMax 回答未完成，请重试')
                        finished = True
        if not finished or (not text and not calls):
            raise ProviderError('MiniMax 未返回完整回答')
        return text, list(calls.values())

    def synthesize(self, text, cancelled=lambda: False):
        model = self.config.get('tts_model', 'speech-2.8-turbo')
        voice = self.config.get('voice_id', 'male-qn-qingse')
        try:
            gain = float(self.config.get('tts_gain', 1.))
        except (TypeError, ValueError):
            raise ProviderError('tts_gain 必须是数字') from None
        if not math.isfinite(gain) or not .1 <= gain <= 3.:
            raise ProviderError('tts_gain 必须在 0.1～3.0 之间')
        cache = Path(os.environ.get('XDG_CACHE_HOME', str(Path.home()/'.cache')))/'g1_tour/tts'
        cache.mkdir(parents=True, exist_ok=True, mode=0o700)
        identity = [text, model, voice, 16000]
        # Preserve the old cache at unity gain; louder speech uses its own file.
        if gain != 1.:
            identity += ['peak_safe_gain_v1', gain]
        digest = hashlib.sha256(json.dumps(identity, ensure_ascii=False).encode()).hexdigest()
        target = cache/(digest+'.wav')
        if target.is_file():
            return str(target)
        payload = dict(model=model, text=text, stream=False, output_format='hex',
            language_boost='Chinese', voice_setting=dict(voice_id=voice, speed=1., vol=1., pitch=0),
            audio_setting=dict(sample_rate=16000, format='pcm', channel=1))
        with self._open('t2a_v2', payload) as stream:
            raw = stream.read(12*1024*1024+1)
        if len(raw) > 12*1024*1024:
            raise ProviderError('语音响应过大')
        data = json.loads(raw)
        self._check(data)
        try:
            pcm = bytes.fromhex(data['data']['audio'])
        except (KeyError, TypeError, ValueError):
            raise ProviderError('MiniMax 未返回 PCM 音频') from None
        if not pcm or len(pcm) % 2 or len(pcm) > 32000*180:
            raise ProviderError('MiniMax PCM 音频无效')
        if cancelled():
            return None
        pcm = amplify_pcm(pcm, gain)
        import tempfile
        fd, name = tempfile.mkstemp(prefix='speech_', suffix='.wav', dir=cache)
        try:
            with os.fdopen(fd, 'wb') as file:
                with wave.open(file, 'wb') as wav:
                    wav.setnchannels(1); wav.setsampwidth(2); wav.setframerate(16000); wav.writeframes(pcm)
            os.replace(name, target)
        finally:
            if os.path.exists(name):
                os.unlink(name)
        return str(target)


def speech_segments(text, limit=160):
    parts, current = [], ''
    for piece in re.split(r'(?<=[。！？!?；;\n])', text):
        while piece:
            take = min(len(piece), limit-len(current))
            current += piece[:take]; piece = piece[take:]
            if len(current) >= limit:
                parts.append(current); current = ''
        if len(current) >= 35:
            parts.append(current); current = ''
    if current.strip():
        parts.append(current)
    return [p for p in parts if p.strip()]
