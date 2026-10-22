"""Explicit wake prefixes and a bounded follow-up window; no motion or audio APIs."""
from dataclasses import dataclass
import math
import re
import unicodedata


DEFAULT_WORDS = ('你好eric', '你好埃里克', '埃里克', 'eric')
SEPARATORS = r'[\s，,。.!！?？、:：;；\-]*'


@dataclass(frozen=True)
class WakeDecision:
    accepted: bool
    text: str = ''
    fresh: bool = False


class WakeWordGate:
    def __init__(self, config=None):
        config = config or {}
        self.enabled = bool(config.get('wake_word_enabled', True))
        self.seconds = float(config.get('wake_session_seconds', 15.))
        if not math.isfinite(self.seconds) or not 1. <= self.seconds <= 120.:
            raise ValueError('wake_session_seconds 必须在 1～120 秒内')
        self.words = config.get('wake_words', list(DEFAULT_WORDS))
        if (not isinstance(self.words, (tuple, list)) or not 1 <= len(self.words) <= 20
                or any(not isinstance(w, str) or not 1 <= len(w) <= 40 for w in self.words)):
            raise ValueError('wake_words 必须是非空的简短唤醒语列表')
        patterns = []
        for word in sorted(self.words, key=len, reverse=True):
            word = unicodedata.normalize('NFKC', word).lower().strip()
            word = ''.join(c for c in word if c.isalnum())
            if not word:
                raise ValueError('唤醒语不能只有标点')
            pattern = SEPARATORS.join(re.escape(c) for c in word)
            if word[-1].isascii() and word[-1].isalnum():
                pattern += r'(?![a-z0-9_])'  # Eric is not Ericsson/America/Frederic.
            patterns.append(pattern)
        self.pattern = re.compile(r'^'+SEPARATORS+'(?:'+'|'.join(patterns)+')'+SEPARATORS, re.I)
        self.sleep()

    def sleep(self):
        self.deadline = -math.inf

    def awake(self, now):
        return not self.enabled or now < self.deadline

    def match(self, text):
        """A wake word must address the robot at the beginning of the utterance."""
        if not isinstance(text, str):
            return None
        return self.pattern.match(unicodedata.normalize('NFKC', text))

    def accept(self, text, now, followup=True):
        if not isinstance(text, str) or not text.strip():
            return WakeDecision(False)
        text = unicodedata.normalize('NFKC', text).strip()
        match = self.match(text)
        if match:
            self.deadline = now+self.seconds
            return WakeDecision(True, text[match.end():].strip(), True)
        if not self.enabled or (followup and self.awake(now)):
            self.deadline = now+self.seconds
            return WakeDecision(True, text)
        return WakeDecision(False)
