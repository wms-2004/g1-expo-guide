import base64
from collections import deque
import json
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from g1_nav3d.duplex_media import SoftwareMediaClient
from g1_nav3d.duplex_pcm import FRAME_BYTES, SoftwarePcmDevice


def test_speaker_keeps_playing_while_waiting_for_media_replies():
    frame_count = 50
    pcm = base64.b64encode(bytes(frame_count * 960)).decode('ascii')
    commands = [
        dict(kind='start', response_id='speech'),
        dict(kind='chunk', response_id='speech', seq=0, audio=pcm),
        dict(kind='finish', response_id='speech'),
    ]
    writes = []
    receipts = []
    client = SoftwareMediaClient('', '', device=SoftwarePcmDevice(
        sink=lambda frame: writes.append((time.monotonic(), len(frame)))))

    class SlowPeer:
        received = 0
        deadline = time.monotonic() + 5

        def send(self, data):
            for report in json.loads(data).get('playback', []):
                if report['event'] == 'drained':
                    receipts.append(report)
                    client.stop.set()
            if time.monotonic() > self.deadline:
                raise TimeoutError('The test clip did not finish')

        def recv(self, *, timeout):
            assert timeout >= .05
            time.sleep(.05)
            self.received += 1
            return json.dumps(dict(owner='session', commands=commands if self.received == 2 else []))

    client.exchange(SlowPeer())

    assert [size for _, size in writes] == [FRAME_BYTES] * frame_count
    elapsed = writes[-1][0] - writes[0][0]
    assert elapsed < 1.8, f'One second of PCM took {elapsed:.3f} seconds to submit'
    report, = receipts
    assert report['played_samples'] == report['queued_samples'] == 16000


def test_microphone_batches_queued_frames_after_capability_negotiation():
    def exchange(batch_limit):
        available = deque()
        messages = []

        def capture(limit):
            return [available.popleft() for _ in range(min(limit, len(available)))]

        client = SoftwareMediaClient('', '', read_capture_frames=capture, clear_capture=available.clear)

        class Peer:
            timestamp = 0

            def send(self, message):
                messages.append(json.loads(message))
                if len(messages) == 6:
                    client.stop.set()

            def recv(self, *, timeout):
                for _ in range(3):
                    self.timestamp += 20_000_000
                    available.append((self.timestamp, bytes(FRAME_BYTES)))
                reply = dict(owner='session', commands=[])
                if batch_limit is not None:
                    reply['capture_batch_limit'] = batch_limit
                return json.dumps(reply)

        client.exchange(Peer())
        return messages[2:]

    batched = exchange(8)
    assert all(len(message['captures']) == 3 and 'capture' not in message for message in batched)
    flattened = [frame for message in batched for frame in message['captures']]
    assert [frame['sequence'] for frame in flattened] == list(range(12))
    assert [frame['captured_at_ns'] for frame in flattened] == [i * 20_000_000 for i in range(4, 16)]

    legacy = exchange(None)
    assert all('captures' not in message and 'capture' in message for message in legacy)
    assert [message['capture']['sequence'] for message in legacy] == list(range(4))
