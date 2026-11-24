"""A hardware-free G1 media peer for the Duplex headless acceptance scenes."""

import base64
import json
import threading
import time

from .duplex_pcm import CaptureFrames, SILENCE, SoftwarePcmDevice, _samples


class SoftwareMediaClient:
    def __init__(self, endpoint, token, *, capture=lambda when, reference: SILENCE, frontend=None, device=None):
        self.endpoint = endpoint
        self.token = token
        self.capture = capture
        self.frontend = frontend
        self.device = device or SoftwarePcmDevice()
        self.stop = threading.Event()
        self.thread = None

    def __enter__(self):
        self.thread = threading.Thread(target=self.run, name='unitree-dry-media', daemon=True)
        self.thread.start()
        return self

    def __exit__(self, *_args):
        self.stop.set()
        self.thread.join(timeout=3.0)

    def run(self):
        from websockets.exceptions import WebSocketException
        from websockets.sync.client import connect

        while not self.stop.is_set():
            try:
                with connect(self.endpoint, additional_headers={'Authorization': f'Bearer {self.token}'},
                             open_timeout=2, close_timeout=0.3, ping_interval=None,
                             compression=None, proxy=None) as socket:
                    self.exchange(socket)
            except (OSError, TimeoutError, ValueError, WebSocketException):
                self.stop.wait(.4)
            finally:
                self.device.reset()

    def exchange(self, socket):
        owner, frames, next_at = None, CaptureFrames(), time.monotonic()
        progress_sent = None
        while not self.stop.is_set():
            now = time.monotonic()
            message = dict(owner=owner, clock_source=self.device.clock_source)
            if owner:
                self.device.tick(now)
                reference = self.device.last_reference
                frames.push(self.capture(now, reference), time.monotonic_ns())
                frame = frames.take()
                if frame:
                    sequence, captured_at_ns, audio = frame
                    if self.frontend:
                        audio, _, _ = self.frontend.process(audio, _samples(reference))
                    message['capture'] = dict(sequence=sequence, captured_at_ns=captured_at_ns,
                                              audio=base64.b64encode(audio).decode('ascii'))
                reports = self.device.report()
                progress = self.device.playback_snapshot()
                if progress and progress != progress_sent:
                    reports.append(progress)
                progress_sent = progress
                message['playback'] = reports
            socket.send(json.dumps(message))
            reply = json.loads(socket.recv(timeout=1.5))
            if reply['owner'] != owner:
                self.device.reset()
                frames, progress_sent = CaptureFrames(), None
                owner = reply['owner']
            if owner:
                for command in reply['commands']:
                    if command['kind'] == 'chunk':
                        command['pcm'] = base64.b64decode(command['audio'], validate=True)
                    self.device.handle(command)
            next_at = max(next_at + .02, time.monotonic())
            self.stop.wait(max(0., next_at - time.monotonic()))
