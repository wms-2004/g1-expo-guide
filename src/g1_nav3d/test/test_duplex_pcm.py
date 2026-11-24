import math
from pathlib import Path
import struct
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from g1_nav3d.duplex_pcm import CaptureFrames, Pcm24To16, SoftwarePcmDevice


def tone(frequency, length=2400):
    return b''.join(struct.pack('<h', round(18000 * math.sin(2 * math.pi * frequency * i / 24000)))
                    for i in range(length))


def convert(chunks):
    stream = Pcm24To16()
    return b''.join(stream.push(part) for part in chunks) + stream.finish()


def rms(pcm):
    values = [value for (value,) in struct.iter_unpack('<h', pcm)][40:-40]
    return math.sqrt(sum(value * value for value in values) / len(values))


def test_sample_count_and_antialias_are_independent_of_fragmentation():
    pcm = tone(1000, 2401)
    whole = convert([pcm])
    fragmented = convert([pcm[i:i+37] for i in range(0, len(pcm), 37)])
    assert whole == fragmented
    assert len(whole) // 2 == (2401 * 2 + 2) // 3
    assert rms(whole) > 12000
    assert rms(convert([tone(10500)])) < rms(whole) / 15


def test_truncated_sample_fails():
    stream = Pcm24To16()
    stream.push(b'\xff')
    with pytest.raises(ValueError):
        stream.finish()


def send(device, kind, response='a', **fields):
    return device.handle(dict(kind=kind, response_id=response, **fields))


def test_speaker_waits_for_playback_clock_and_reports_samples():
    played = []
    device = SoftwarePcmDevice(sink=played.append)
    send(device, 'start')
    send(device, 'chunk', seq=0, pcm=tone(300, 960))
    send(device, 'finish')
    assert device.report() == []
    device.tick(1)
    assert device.report()[0]['event'] == 'started'
    assert device.last_reference == played[0]
    device.tick(1.019)
    assert len(played) == 1 and not device.report()
    device.tick(1.02)
    assert len(played) == 2 and not device.report()
    device.tick(1.04)
    report, = device.report()
    assert report['event'] == 'drained' and report['played_samples'] == report['queued_samples'] == 640


def test_stop_discards_late_chunks_and_never_reports_drain():
    played, stops = [], []
    device = SoftwarePcmDevice(sink=played.append, stop_sink=lambda: stops.append(True))
    send(device, 'start')
    send(device, 'chunk', seq=0, pcm=tone(300))
    device.tick(1)
    send(device, 'stop')
    send(device, 'chunk', seq=1, pcm=tone(300))
    send(device, 'finish')
    send(device, 'start')
    device.tick(2)
    assert len(played) == len(stops) == 1
    assert [r['event'] for r in device.report()] == ['started', 'interrupted']
    send(device, 'start', response='b')
    send(device, 'chunk', response='b', seq=1, pcm=tone(300))
    assert device.report()[0]['event'] == 'failed'


def test_capture_reassembles_20ms_frames_and_drops_backlog():
    capture = CaptureFrames(limit=2)
    capture.push(bytes(639), 80_000_000)
    assert capture.take() is None
    capture.push(bytes(1281), 100_000_000)
    assert capture.dropped == 1
    assert capture.take() == (1, 80_000_000, bytes(640))
    assert capture.take() == (2, 100_000_000, bytes(640))


def test_native_frontend_preserves_near_signal_during_synthetic_echo():
    import numpy as np
    from g1_nav3d.speech_frontend import SpeexFrontend

    frontend = SpeexFrontend()
    rng = np.random.default_rng(11)
    echo_only = []
    near_frames, cleaned_frames = [], []
    try:
        for i in range(240):
            reference = rng.integers(-5000, 5000, 320, dtype=np.int16)
            near = (np.sin((np.arange(320) + 320 * i) * (2 * np.pi * 700 / 16000)) * 3600
                    if i >= 190 else np.zeros(320))
            mixed = (.4 * reference + near).astype('<i2')
            processed, _, rms = frontend.process(mixed.tobytes(), reference)
            if 150 < i < 190:
                echo_only.append(rms)
            elif i >= 200:
                near_frames.extend(near)
                cleaned_frames.extend(np.frombuffer(processed, '<i2'))
        assert np.mean(echo_only) < 80
        assert np.corrcoef(near_frames, cleaned_frames)[0, 1] > .45
    finally:
        frontend.close()
