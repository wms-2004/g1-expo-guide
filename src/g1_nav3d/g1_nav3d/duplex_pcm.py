"""Continuous PCM conversion and a sample-clock test device for Duplex media."""

from array import array
from collections import deque
import math
import sys
import threading
import time

INPUT_RATE = 24000
OUTPUT_RATE = 16000
FRAME_SAMPLES = 320
FRAME_SECONDS = FRAME_SAMPLES / OUTPUT_RATE
FRAME_BYTES = 640
SILENCE = bytes(FRAME_BYTES)
FILTER_RADIUS = 16


def _samples(pcm):
    samples = array('h')
    samples.frombytes(pcm)
    if sys.byteorder != 'little':
        samples.byteswap()
    return samples


def _pcm(samples):
    values = array('h', samples)
    if sys.byteorder != 'little':
        values.byteswap()
    return values.tobytes()


def _filter(shift):
    """Hann-windowed sinc below the 16 kHz Nyquist frequency."""
    coefficients = []
    for sample in range(-FILTER_RADIUS, FILTER_RADIUS + 1):
        distance = sample - shift
        angle = 2 * math.pi * 0.30 * distance
        sinc = 0.60 if distance == 0 else math.sin(angle) / (math.pi * distance)
        window = (1 + math.cos(math.pi * distance / (FILTER_RADIUS + 1))) / 2
        coefficients.append(sinc * window)
    scale = sum(coefficients)
    return [coefficient / scale for coefficient in coefficients]


FILTERS = (_filter(0), _filter(0.5))


class Pcm24To16:
    def __init__(self):
        self.buffer = []
        self.offset = 0
        self.total = 0
        self.next_sample = 0
        self.partial = b''
        self.ended = False

    def push(self, block):
        if self.ended:
            raise ValueError('PCM stream already ended')
        data = self.partial + block
        self.partial = data[-1:] if len(data) % 2 else b''
        new = _samples(data[:len(data) - len(self.partial)])
        self.buffer.extend(new)
        self.total += len(new)
        return self._produce(final=False)

    def finish(self):
        if self.partial:
            raise ValueError('PCM16 response ended in the middle of a sample')
        if self.ended:
            return b''
        self.ended = True
        return self._produce(final=True)

    def _produce(self, *, final):
        result = []
        end = (self.total * 2 + 2) // 3
        while self.next_sample < end:
            center, phase = divmod(3 * self.next_sample, 2)
            if not final and center + FILTER_RADIUS >= self.total:
                break
            first = center - FILTER_RADIUS
            low, high = max(self.offset, first), min(self.total, center + FILTER_RADIUS + 1)
            coefficients = FILTERS[phase]
            value = sum(self.buffer[i - self.offset] * coefficients[i - first] for i in range(low, high))
            result.append(max(-32768, min(32767, round(value))))
            self.next_sample += 1
        keep = min(self.total, max(0, (self.next_sample * 3) // 2 - FILTER_RADIUS))
        if keep > self.offset:
            del self.buffer[:keep - self.offset]
            self.offset = keep
        return _pcm(result)


class CaptureFrames:
    """Emit complete 20 ms frames. The endpoint discards old generations on close."""

    def __init__(self, limit=25):
        self.buffer = bytearray()
        self.frames = deque(maxlen=limit)
        self.next_sequence = 0
        self.dropped = 0

    def push(self, pcm, captured_at_ns):
        self.buffer.extend(pcm)
        count = len(self.buffer) // FRAME_BYTES
        for i in range(count):
            start = i * FRAME_BYTES
            if len(self.frames) == self.frames.maxlen:
                self.dropped += 1
            when = captured_at_ns - (count - 1 - i) * 20_000_000
            self.frames.append((self.next_sequence, when, bytes(self.buffer[start:start + FRAME_BYTES])))
            self.next_sequence += 1
        del self.buffer[:count * FRAME_BYTES]

    def take(self):
        return self.frames.popleft() if self.frames else None


class SoftwarePcmDevice:
    """A clocked test sink. One tick submits one frame, then waits for its duration."""

    clock_source = 'test_sample_clock'

    def __init__(self, *, sink=lambda pcm: None, stop_sink=lambda: None, buffer_seconds=24):
        self.sink = sink
        self.stop_sink = stop_sink
        self.max_bytes = buffer_seconds * OUTPUT_RATE * 2
        self.condition = threading.Condition()
        self.current = None
        self.sealed = set()
        self.events = []
        self.last_reference = SILENCE

    def _event(self, name, item):
        self.events.append(dict(event=name, response_id=item['id'], played_samples=item['played'],
                                queued_samples=item['samples'], sample_rate=OUTPUT_RATE,
                                clock_source=self.clock_source))

    def report(self):
        events, self.events = self.events, []
        return events

    def reset(self):
        self.stop_sink()
        self.current = None
        self.sealed.clear()
        self.events.clear()
        self.last_reference = SILENCE

    def handle(self, command):
        kind, response = command['kind'], command['response_id']
        with self.condition:
            item = self.current
            if kind == 'start':
                if response in self.sealed or (item and response == item['id']):
                    return
                if item:
                    self.interrupt(item)
                self.current = dict(id=response, bytes=bytearray(), converter=Pcm24To16(), seq=0,
                                    samples=0, played=0, busy_until=0., finished=False, inflight=0)
                return
            if not item or item['id'] != response:
                return
            if kind == 'stop':
                self.interrupt(item)
                return
        try:
            # Only the media thread changes the converter and sequence. PCM
            # conversion can take longer than a frame, so let playback run.
            if kind == 'chunk':
                seq = command['seq']
                if seq < item['seq']:
                    return
                if seq != item['seq'] or item['finished']:
                    raise ValueError('Playback chunk is missing or arrived after finish')
                item['seq'] += 1
                pcm = item['converter'].push(command['pcm'])
            elif kind == 'finish' and not item['finished']:
                pcm = item['converter'].finish()
            else:
                return
            with self.condition:
                if self.current is not item:
                    return
                if len(item['bytes']) + len(pcm) > self.max_bytes:
                    raise ValueError('Playback buffer overflow')
                item['bytes'].extend(pcm)
                item['samples'] += len(pcm) // 2
                if kind == 'finish':
                    item['finished'] = True
                self.condition.notify()
        except (ValueError, TypeError):
            with self.condition:
                if self.current is item:
                    self.stop_sink()
                    self._event('failed', item)
                    self.seal(item)

    def seal(self, item):
        self.sealed.add(item['id'])
        self.current = None
        self.last_reference = SILENCE

    def interrupt(self, item):
        self.stop_sink()
        self._event('interrupted', item)
        self.seal(item)

    def _drain_ready(self, now):
        return True

    def play_until(self, stopped):
        with self.condition:
            while not stopped():
                deadline = self.tick(time.monotonic())
                delay = None if deadline is None else max(0., deadline - time.monotonic())
                self.condition.wait(delay)

    def tick(self, now):
        item = self.current
        if item and now < item['busy_until']:
            return item['busy_until']
        self.last_reference = SILENCE
        if not item:
            return
        item['played'] += item['inflight']
        item['inflight'] = 0
        if item['finished'] and not item['bytes']:
            if item['played'] and not self._drain_ready(now):
                return now + FRAME_SECONDS
            self._event('drained' if item['played'] else 'failed', item)
            self.seal(item)
            return
        size = min(FRAME_BYTES, len(item['bytes']))
        if not size or (size < FRAME_BYTES and not item['finished']):
            return
        frame = bytes(item['bytes'][:size])
        del item['bytes'][:size]
        try:
            self.sink(frame)
        except (OSError, ValueError):
            self._event('failed', item)
            self.seal(item)
            return
        self.last_reference = frame.ljust(FRAME_BYTES, b'\0')
        if not item['played']:
            self._event('started', item)
        item['inflight'] = size // 2
        item['busy_until'] = now + item['inflight'] / OUTPUT_RATE
        return item['busy_until']

    def playback_snapshot(self):
        item = self.current
        if not item:
            return None
        return dict(event='playing', response_id=item['id'], played_samples=item['played'],
                    queued_samples=item['samples'], sample_rate=OUTPUT_RATE, clock_source=self.clock_source)
