"""The G1 media peer shared by the software lab and the PC2 audio entry point."""

import base64
import json
import threading
import time

from .duplex_pcm import CaptureFrames, FRAME_SECONDS, SILENCE, SoftwarePcmDevice, _samples


CAPTURE_BATCH_LIMIT = 8


class SoftwareMediaClient:
    def __init__(self, endpoint, token, *, capture=lambda when, reference: SILENCE, frontend=None, device=None,
                 capture_ready=None, clear_capture=lambda: None, status=lambda message: None,
                 read_capture_frames=None, read_ptt_events=None):
        self.endpoint = endpoint
        self.token = token
        self.capture = capture
        self.read_capture_frames = read_capture_frames
        self.read_ptt_events = read_ptt_events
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
        playback_stop = threading.Event()

        def stopped():
            return self.stop.is_set() or playback_stop.is_set()

        player = threading.Thread(target=self.device.play_until, args=(stopped,), name='unitree-playback')
        player.start()
        try:
            self._exchange(socket)
        finally:
            with self.device.condition:
                playback_stop.set()
                self.device.condition.notify()
            player.join()

    def _capture(self, frames, now, reference, limit):
        if self.read_capture_frames is None:
            pcm = self.capture(now, reference)
            if pcm is not None:
                frames.push(pcm, time.monotonic_ns())
        else:
            for captured_at_ns, pcm in self.read_capture_frames(limit):
                frames.push(pcm, captured_at_ns)

        captured = []
        for _ in range(limit):
            frame = frames.take()
            if frame is None:
                break
            sequence, captured_at_ns, audio = frame
            if self.frontend:
                audio, _, _ = self.frontend.process(audio, _samples(reference))
            captured.append(dict(sequence=sequence, captured_at_ns=captured_at_ns,
                                 audio=base64.b64encode(audio).decode('ascii')))
        return captured

    def _exchange(self, socket):
        owner, frames, next_at = None, CaptureFrames(), time.monotonic()
        progress_sent = None
        capture_limit = 1
        while not self.stop.is_set():
            now = time.monotonic()
            message = dict(owner=owner, clock_source=self.device.clock_source)
            if self.read_ptt_events is not None:
                message['capture_mode'] = 'ptt'
            if self.capture_ready is not None:
                message['capture_ready'] = self.capture_ready()
                if owner and not message['capture_ready']:
                    raise OSError('G1 麦克风或扬声器不可用，结束当前音频会话')
            if owner:
                with self.device.condition:
                    reference = self.device.last_reference
                    reports = self.device.report()
                    progress = self.device.playback_snapshot()
                if self.read_ptt_events is not None:
                    events = self.read_ptt_events(capture_limit)
                    if events:
                        message['ptt'] = [
                            dict(kind=kind, audio=base64.b64encode(pcm).decode('ascii'))
                            if kind == 'audio' else dict(kind=kind)
                            for kind, pcm in events
                        ]
                else:
                    captured = self._capture(frames, now, reference, capture_limit)
                    if len(captured) == 1:
                        message['capture'] = captured[0]
                    elif captured:
                        message['captures'] = captured
                for report in reports:
                    if report['event'] in ('estimated_end', 'tail_elapsed', 'interrupted', 'failed'):
                        self.status(json.dumps(report, ensure_ascii=False))
                if progress and progress != progress_sent:
                    reports.append(progress)
                progress_sent = progress
                message['playback'] = reports
            elif self.read_ptt_events is not None:
                self.read_ptt_events(capture_limit)
            socket.send(json.dumps(message))
            reply = json.loads(socket.recv(timeout=1.5))
            advertised = reply.get('capture_batch_limit')
            capture_limit = min(advertised, CAPTURE_BATCH_LIMIT) if type(advertised) is int and advertised > 0 else 1
            if reply['owner'] != owner:
                with self.device.condition:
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
            next_at = max(next_at + FRAME_SECONDS, time.monotonic())
            self.stop.wait(max(0., next_at - time.monotonic()))
