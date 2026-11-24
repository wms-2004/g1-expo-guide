import json
import os
import subprocess
from unittest.mock import Mock
import wave

import pytest

from g1_nav3d.duplex_native_audio import NativePcmDevice, NativeSpeaker, WavCapture


def queue(device, response):
    device.handle(dict(kind='start', response_id=response))
    device.handle(dict(kind='chunk', response_id=response, seq=0, pcm=b'\x12\x0a' * 480))
    device.handle(dict(kind='finish', response_id=response))


def test_native_dry_worker_preserves_response_scope_and_exact_samples():
    binary = os.environ.get('DUPLEX_NATIVE_SPEAKER')
    if not binary:
        pytest.skip('需要构建 nav_duplex_pcm_audio 并设置 DUPLEX_NATIVE_SPEAKER')
    with NativeSpeaker(binary) as speaker:
        device = NativePcmDevice(speaker)
        queue(device, 'interrupted')
        device.tick(0)
        assert speaker.submitted == 320
        device.handle(dict(kind='stop', response_id='interrupted'))
        assert speaker.response_id is None
        queue(device, 'interrupted')
        device.tick(.01)
        assert speaker.response_id is None
        assert [e['event'] for e in device.report()] == ['started', 'interrupted']

        queue(device, 'current')
        device.tick(1.)
        device.tick(1.019)
        assert [e['event'] for e in device.report()] == ['started']
        device.tick(1.021)
        report, = device.report()
        assert report == dict(event='drained', response_id='current', played_samples=320,
                              queued_samples=320, sample_rate=16000, clock_source='test_sample_clock')
        assert speaker.response_id is None

    pcm = dict(op='pcm', response_id='old', seq=0, pcm=[0, 1])
    commands = [pcm, dict(op='stop', response_id='other'), dict(op='stop', response_id='old'), pcm,
                {**pcm, 'response_id': 'new', 'seq': 1}, {**pcm, 'response_id': 'new'}]
    output = subprocess.run([binary, '--dry-run'], input=''.join(json.dumps(c) + '\n' for c in commands),
                            capture_output=True, text=True, check=True, timeout=6)
    receipts = [json.loads(line) for line in output.stdout.splitlines()]
    assert [r['ok'] for r in receipts] == [True, False, True, False, False, True]
    with subprocess.Popen([binary, '--dry-run'], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True) as peer:
        peer.stdout.close()
        peer.stdin.write(json.dumps(pcm) + '\n')
        peer.stdin.close()
        assert peer.wait(timeout=3) == 1  # Exit through Stream's stop cleanup, even on a broken pipe.


def test_sdk_estimate_does_not_report_confirmed_drain():
    speaker = Mock(dry_run=False)
    device = NativePcmDevice(speaker)
    queue(device, 'current')
    device.tick(0.)
    device.tick(.021)
    assert [(e['event'], e['clock_source']) for e in device.report()] == [
        ('started', 'sdk_estimate'), ('estimated_end', 'sdk_estimate')]
    speaker.finish.assert_called_once()


def test_live_guard_starts_after_the_last_sdk_ack_and_interrupt_revokes_it():
    now = 1.

    def accept(_response, _pcm):
        nonlocal now
        now += .04

    speaker = Mock(dry_run=False)
    speaker.write.side_effect = accept
    device = NativePcmDevice(speaker, tail_ms=150, clock=lambda: now)
    queue(device, 'first')
    device.tick(now)
    assert [event['event'] for event in device.report()] == ['started']
    device.tick(1.209)
    assert not device.report()
    speaker.finish.assert_not_called()
    device.tick(1.211)
    report, = device.report()
    assert report.pop('sdk_last_ack_ms') > 0
    assert report == dict(event='tail_elapsed', response_id='first', played_samples=320,
                          queued_samples=320, sample_rate=16000, clock_source='g1_sdk_guard', tail_ms=150)
    speaker.finish.assert_called_once()

    now = 2.
    queue(device, 'interrupted')
    device.tick(now)
    device.tick(2.10)
    device.handle(dict(kind='stop', response_id='interrupted'))
    device.tick(3.)
    assert [report['event'] for report in device.report()] == ['started', 'interrupted']
    speaker.stop.assert_called_once()
    speaker.finish.assert_called_once()


def test_recorded_microphone_frames_are_padded_and_keep_input_format(tmp_path):
    path = tmp_path / 'input.wav'
    with wave.open(str(path), 'wb') as stream:
        stream.setparams((1, 2, 16000, 0, 'NONE', 'not compressed'))
        stream.writeframes(b'\x01\x02' * 370)
    with WavCapture(path) as capture:
        assert capture(0., b'') == b'\x01\x02' * 320
        assert capture(.02, b'') == b'\x01\x02' * 50 + bytes(540)
        assert capture(.04, b'') == bytes(640)
