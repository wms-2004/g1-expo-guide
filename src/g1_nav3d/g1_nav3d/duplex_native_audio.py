"""IPC with the native G1 speaker worker and its playback receipts."""

import json
import select
import subprocess
import time
import wave

from .duplex_pcm import FRAME_BYTES, FRAME_SAMPLES, OUTPUT_RATE, SILENCE, SoftwarePcmDevice


G1_GUARDED_CLOCK = 'g1_sdk_guard'


class NativeSpeaker:
    def __init__(self, executable, *, interface=None):
        self.command = [str(executable), '--live', interface] if interface else [str(executable), '--dry-run']
        self.dry_run = not interface
        self.process = None
        self.response_id = None
        self.seq = self.submitted = 0

    def __enter__(self):
        self.process = subprocess.Popen(self.command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                        text=True, encoding='utf-8', bufsize=1)
        return self

    def __exit__(self, *_args):
        self.close()

    def available(self):
        return self.process is not None and self.process.poll() is None

    def close(self):
        process, self.process = self.process, None
        self.response_id = None
        self.seq = self.submitted = 0
        if process:
            try:
                process.stdin.close()
            except OSError:
                pass
            try:
                process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                process.terminate()
                try:
                    process.wait(timeout=1)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
            finally:
                process.stdout.close()

    def _request(self, op, response_id, submitted, **fields):
        process = self.process
        if not process or process.poll() is not None:
            raise OSError('原生扬声器进程不可用')
        try:
            process.stdin.write(json.dumps(dict(op=op, response_id=response_id, **fields)) + '\n')
            process.stdin.flush()
            if not select.select([process.stdout], [], [], 1.5)[0]:
                raise TimeoutError('原生扬声器确认超时')
            result = json.loads(process.stdout.readline())
            if (result.get('ok') is not True or result.get('response_id') != response_id or
                    result.get('op') != op or result.get('dry_run') is not self.dry_run or
                    result.get('submitted_samples') != submitted):
                raise ValueError(result.get('message', '扬声器回执与当前 PCM 不匹配'))
        except (AttributeError, ValueError, OSError) as exc:
            self.close()
            raise OSError(f'原生扬声器会话已停止：{exc}') from exc

    def write(self, response_id, pcm):
        if self.response_id not in (None, response_id) or not 0 < len(pcm) <= FRAME_BYTES or len(pcm) % 2:
            raise ValueError('PCM 帧与当前播放不匹配')
        submitted = self.submitted + len(pcm) // 2
        self._request('pcm', response_id, submitted, seq=self.seq, pcm=list(pcm))
        self.response_id = response_id
        self.seq += 1
        self.submitted = submitted

    def _end(self, operation):
        if self.response_id is None:
            return
        self._request(operation, self.response_id, self.submitted)
        self.response_id = None
        self.seq = self.submitted = 0

    def stop(self):
        self._end('stop')

    def finish(self):
        self._end('finish')


class NativePcmDevice(SoftwarePcmDevice):
    def __init__(self, speaker, *, tail_ms=0, reference=None, reference_delay_ms=0, clock=time.monotonic):
        self.speaker = speaker
        self.tail_ms = tail_ms
        self.reference = reference
        self.reference_delay = reference_delay_ms / 1000
        self.clock = clock
        self.drain_at = float('inf')
        self.last_ack_ms = None
        super().__init__(sink=self._write, stop_sink=speaker.stop)
        if not speaker.dry_run:
            self.clock_source = G1_GUARDED_CLOCK if tail_ms > 0 else 'sdk_estimate'

    def _write(self, pcm):
        response_id = self.current['id']
        submitted_at = self.clock()
        self.speaker.write(response_id, pcm)
        acknowledged_at = self.clock()
        self.last_ack_ms = time.time_ns() // 1_000_000
        if self.reference is not None:
            self.reference.add_pcm(response_id, submitted_at + self.reference_delay, pcm)
        self.drain_at = acknowledged_at + len(pcm) / (2 * OUTPUT_RATE) + self.tail_ms / 1000

    def _drain_ready(self, now):
        return self.clock_source != G1_GUARDED_CLOCK or now >= self.drain_at

    def _event(self, name, item):
        if name == 'drained':
            try:
                self.speaker.finish()
                if self.clock_source == G1_GUARDED_CLOCK:
                    name = 'tail_elapsed'
                elif not self.speaker.dry_run:
                    name = 'estimated_end'
            except OSError:
                name = 'failed'
        if name in ('interrupted', 'failed') and self.reference is not None:
            self.reference.stop(item['id'], self.clock())
        super()._event(name, item)
        if name in ('estimated_end', 'tail_elapsed'):
            self.events[-1]['sdk_last_ack_ms'] = self.last_ack_ms
        if name == 'tail_elapsed':
            self.events[-1]['tail_ms'] = self.tail_ms

    def reset(self):
        super().reset()
        self.drain_at = float('inf')
        self.last_ack_ms = None
        if self.reference is not None:
            self.reference.chunks.clear()


class WavCapture:
    def __init__(self, filename):
        self.filename = str(filename)
        self.stream = None

    def __enter__(self):
        self.stream = wave.open(self.filename, 'rb')
        if (self.stream.getnchannels(), self.stream.getsampwidth(), self.stream.getframerate()) != (1, 2, OUTPUT_RATE):
            self.stream.close()
            raise ValueError('需要 16 kHz 单声道 PCM16 WAV')
        return self

    def __exit__(self, *_args):
        self.stream.close()

    def __call__(self, _now, _reference):
        return self.stream.readframes(FRAME_SAMPLES).ljust(len(SILENCE), b'\0')
