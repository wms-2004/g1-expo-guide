"""Token-qualified tour hold. Loss of the tour process never releases motion."""
import math


class TourGate:
    def __init__(self, enabled=False):
        self.enabled = enabled
        self.reset(0)

    def reset(self, stamp):
        self.stamp, self.session, self.seq = stamp, None, -1
        self.last = -math.inf
        self.paused = True
        self.released = -1

    def receive(self, data, index, now):
        if (not self.enabled or type(data.get('stamp')) is not int
                or data['stamp'] != self.stamp or not self.stamp
                or not isinstance(data.get('session'), str) or not data['session']
                or len(data['session']) > 80
                or (self.session is not None and self.session != data['session'])
                or type(data.get('seq')) is not int or data['seq'] <= self.seq
                or type(data.get('index')) is not int or data['index'] != index
                or type(data.get('paused')) is not bool
                or type(data.get('release')) is not bool):
            return False
        self.session, self.seq, self.last = data['session'], data['seq'], now
        self.paused = data['paused']
        if data['release']:
            self.released = index
        return True

    def hold(self, now):
        if not self.enabled:
            return ''
        if now-self.last > 2.:
            return 'tour_connection_lost'
        return 'tour_conversation' if self.paused else ''


def asr_text(raw):
    """Official rt/audio_msg String: accept text/final ASR, reject TTS/status."""
    import json
    try:
        data = json.loads(raw)
    except (ValueError, TypeError):
        return raw.strip()[:2000] if isinstance(raw, str) else ''
    if isinstance(data, str):
        return data.strip()[:2000]
    if not isinstance(data, dict):
        return ''
    kind = str(data.get('type', data.get('event', ''))).lower()
    if str(data.get('role', data.get('source', ''))).lower() in ('assistant', 'robot', 'tts'):
        return ''
    if any(tag in kind for tag in ('tts', 'play', 'status', 'wake', 'partial')):
        return ''
    if data.get('is_final') is False or data.get('final') is False:
        return ''
    for key in ('text', 'asr', 'result', 'data'):
        value = data.get(key)
        if isinstance(value, str) and value.strip():
            if key == 'data' and value.lstrip().startswith('{'):
                return asr_text(value)
            return value.strip()[:2000]
        if isinstance(value, dict):
            return asr_text(json.dumps(value))
    return ''
