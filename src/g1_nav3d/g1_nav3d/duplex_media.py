"""The G1 media peer shared by the software lab and the PC2 audio entry point."""

import base64
import json
import threading
import time

from .duplex_pcm import CaptureFrames, SILENCE, SoftwarePcmDevice, _samples


class SoftwareMediaClient:
    def __init__(self, endpoint, token, *, capture=lambda when, reference: SILENCE, frontend=None, device=None,
                 capture_ready=None, clear_capture=lambda: None, status=lambda message: None):
        self.endpoint = endpoint
        self.token = token
        self.capture = capture
        self.frontend = frontend
        self.device = device or SoftwarePcmDevice()
        self.capture_ready = capture_ready
        self.clear_capture = clear_capture
        self.status = status
        self.stop = threading.Event()
        self.thread = None

    def __enter__(self):
        self.thread = threading.Thread(target=self.run, name='unitree-media', daemon=True)
        self.thread.start()
        return self

    def __exit__(self, *_args):
        self.stop.set()
        self.thread.join(timeout=6.)

    def run(self):
        from websockets.exceptions import WebSocketException
        from websockets.sync.client import connect

        last_error = None
        while not self.stop.is_set():
            try:
                with connect(self.endpoint, additional_headers={'Authorization': f'Bearer {self.token}'},
                             open_timeout=2, close_timeout=0.3, ping_interval=None,
                             compression=None, proxy=None) as socket:
                    self.exchange(socket)
            except (OSError, TimeoutError, ValueError, WebSocketException) as exc:
                error = str(exc)
                if not self.stop.is_set() and error != last_error:
                    self.status(f'机身音频连接中断（{error}）')
                    last_error = error
            finally:
                try:
                    self.device.reset()
                except OSError as exc:
                    self.status(f'机身音频已断开，播放器停播确认失败（{exc}）')
            self.stop.wait(.4)

    def exchange(self, socket):
        owner, frames, next_at = None, CaptureFrames(), time.monotonic()
        progress_sent = None
        while not self.stop.is_set():
            now = time.monotonic()
            message = dict(owner=owner, clock_source=self.device.clock_source)
            if self.capture_ready is not None:
                message['capture_ready'] = self.capture_ready()
                if owner and not message['capture_ready']:
                    raise OSError('G1 麦克风或扬声器不可用，结束当前音频会话')
            if owner:
                self.device.tick(now)
                reference = self.device.last_reference
                pcm = self.capture(now, reference)
                if pcm is not None:
                    frames.push(pcm, time.monotonic_ns())
                frame = frames.take()
                if frame:
                    sequence, captured_at_ns, audio = frame
                    if self.frontend:
                        audio, _, _ = self.frontend.process(audio, _samples(reference))
                    message['capture'] = dict(sequence=sequence, captured_at_ns=captured_at_ns,
                                              audio=base64.b64encode(audio).decode('ascii'))
                reports = self.device.report()
                for report in reports:
                    if report['event'] in ('estimated_end', 'tail_elapsed', 'interrupted', 'failed'):
                        self.status(json.dumps(report, ensure_ascii=False))
                progress = self.device.playback_snapshot()
                if progress and progress != progress_sent:
                    reports.append(progress)
                progress_sent = progress
                message['playback'] = reports
            socket.send(json.dumps(message))
            reply = json.loads(socket.recv(timeout=1.5))
            if reply['owner'] != owner:
                self.device.reset()
                self.clear_capture()
                frames, progress_sent = CaptureFrames(), None
                owner = reply['owner']
                if owner:
                    self.status(f'机身音频会话已连接（{self.device.clock_source}）')
            if owner:
                for command in reply['commands']:
                    if command['kind'] == 'chunk':
                        command['pcm'] = base64.b64decode(command['audio'], validate=True)
                    self.device.handle(command)
            next_at = max(next_at + .02, time.monotonic())
            self.stop.wait(max(0., next_at - time.monotonic()))
