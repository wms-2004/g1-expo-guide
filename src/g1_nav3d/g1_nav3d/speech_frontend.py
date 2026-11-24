"""16 kHz G1 microphone frontend: playback reference, SpeexDSP AEC and bounded turns."""
from collections import deque
import ctypes as C
import ctypes.util
import math
import threading
import wave

import numpy as np
from .audio import audio_duration

RATE, SAMPLES, FRAME = 16000, 320, .02


class EchoReference:
    def __init__(self):
        self.chunks = deque(maxlen=16)
        self.files = {}
        self.lock = threading.Lock()

    def add(self, data):
        file, key = data['file'], data['request_id']
        start = data['start_ns']*1e-9
        offset, count = data['sample_offset'], data['sample_count']
        if (type(offset) is not int or type(count) is not int or offset < 0 or not 0 < count <= RATE*600
                or not math.isfinite(start)):
            raise ValueError('Invalid speaker reference')
        if key not in self.files:
            audio_duration(file)
            with wave.open(file, 'rb') as stream:
                self.files[key] = np.frombuffer(stream.readframes(RATE*600), '<i2').copy()
            if len(self.files) > 4:
                self.files.pop(next(iter(self.files)))
        pcm = self.files[key][offset:offset+count]
        if len(pcm) != count:
            raise ValueError('Truncated speaker reference')
        with self.lock:
            self.chunks.append((key, start, pcm))

    def at(self, start):
        out = np.zeros(SAMPLES, dtype=np.int16)
        with self.lock:
            chunks = tuple(self.chunks)
        for _, t, pcm in chunks:
            offset = int(round((start-t)*RATE))
            a, b = max(0, -offset), min(SAMPLES, len(pcm)-offset)
            if b > a:
                out[a:b] = pcm[offset+a:offset+b]
        return out

    def add_pcm(self, key, start, pcm):
        with self.lock:
            self.chunks.append((key, start, np.frombuffer(pcm, '<i2')))

    def clear(self):
        with self.lock:
            self.chunks.clear()

    def stop(self, key, now):
        # Keep already played samples for the acoustic tail, discard future audio.
        with self.lock:
            self.chunks = deque(((k, t, p[:max(0, min(len(p), int((now-t)*RATE)))])
                                 if k == key else (k, t, p) for k, t, p in self.chunks), maxlen=16)


class SpeexFrontend:
    def __init__(self):
        lib = ctypes.util.find_library('speexdsp')
        if not lib:
            raise RuntimeError('缺少 libspeexdsp1，不能启用麦克风回声消除')
        self.lib = C.CDLL(lib)
        vad_library = ctypes.util.find_library('webrtc_audio_processing')
        if not vad_library:
            raise RuntimeError('缺少 libwebrtc-audio-processing1，不能启用语音活动检测')
        self.vad_lib = C.CDLL(vad_library)
        short = C.POINTER(C.c_int16)
        signatures = {
            'speex_echo_state_init': ([C.c_int, C.c_int], C.c_void_p),
            'speex_preprocess_state_init': ([C.c_int, C.c_int], C.c_void_p),
            'speex_echo_ctl': ([C.c_void_p, C.c_int, C.c_void_p], C.c_int),
            'speex_preprocess_ctl': ([C.c_void_p, C.c_int, C.c_void_p], C.c_int),
            'speex_echo_cancellation': ([C.c_void_p, short, short, short], None),
            'speex_preprocess_run': ([C.c_void_p, short], C.c_int),
            'speex_echo_state_destroy': ([C.c_void_p], None),
            'speex_preprocess_state_destroy': ([C.c_void_p], None)}
        for name, (args, ret) in signatures.items():
            fn = getattr(self.lib, name); fn.argtypes, fn.restype = args, ret
        for name, (args, ret) in {
            'WebRtcVad_Create': ([], C.c_void_p),
            'WebRtcVad_Init': ([C.c_void_p], C.c_int),
            'WebRtcVad_set_mode': ([C.c_void_p, C.c_int], C.c_int),
            'WebRtcVad_Process': ([C.c_void_p, C.c_int, short, C.c_size_t], C.c_int),
            'WebRtcVad_Free': ([C.c_void_p], None)}.items():
            fn = getattr(self.vad_lib, name); fn.argtypes, fn.restype = args, ret
        self.vad = self.vad_lib.WebRtcVad_Create()
        if not self.vad or self.vad_lib.WebRtcVad_Init(self.vad) != 0:
            self.close(); raise RuntimeError('无法初始化 WebRTC VAD')
        self.vad_lib.WebRtcVad_set_mode(self.vad, 2)
        self.echo = self.lib.speex_echo_state_init(SAMPLES, RATE//2)
        self.pre = self.lib.speex_preprocess_state_init(SAMPLES, RATE)
        if not self.echo or not self.pre:
            self.close(); raise RuntimeError('无法初始化麦克风处理器')
        rate = C.c_int(RATE)
        self.lib.speex_echo_ctl(self.echo, 24, C.byref(rate))
        # Official SpeexDSP request constants: noise/echo suppression, no AGC.
        for request, value in ((0, 1), (2, 0), (18, -20), (20, -45), (22, -12)):
            scalar = C.c_int(value)
            self.lib.speex_preprocess_ctl(self.pre, request, C.byref(scalar))
        self.lib.speex_preprocess_ctl(self.pre, 24, C.c_void_p(self.echo))
        self.noise = 80.

    def process(self, pcm, reference):
        near = np.frombuffer(pcm, '<i2').copy()
        if len(near) != SAMPLES or len(reference) != SAMPLES:
            raise ValueError('Expected 20 ms PCM frame')
        far = np.ascontiguousarray(reference, dtype=np.int16)
        out = np.empty(SAMPLES, dtype=np.int16)
        ptr = lambda a: a.ctypes.data_as(C.POINTER(C.c_int16))
        self.lib.speex_echo_cancellation(self.echo, ptr(near), ptr(far), ptr(out))
        self.lib.speex_preprocess_run(self.pre, ptr(out))
        voice = self.vad_lib.WebRtcVad_Process(self.vad, RATE, ptr(out), SAMPLES) == 1
        rms = float(np.sqrt(np.mean(out.astype(float)**2)))
        if not voice:
            self.noise = .98*self.noise+.02*min(rms, 400.)
        voiced = voice and rms >= max(300., self.noise*3.)
        return out.astype('<i2').tobytes(), voiced, rms

    def close(self):
        if getattr(self, 'vad', None):
            self.vad_lib.WebRtcVad_Free(self.vad); self.vad = None
        if getattr(self, 'pre', None):
            self.lib.speex_preprocess_state_destroy(self.pre); self.pre = None
        if getattr(self, 'echo', None):
            self.lib.speex_echo_state_destroy(self.echo); self.echo = None


class UtteranceSegmenter:
    def __init__(self):
        self.pre = deque(maxlen=30)  # Preserve initial words while AEC warms up.
        self.reset()

    def reset(self):
        self.frames, self.started, self.voiced, self.quiet = [], False, 0, 0
        self.blocked = False
        self.pre.clear()

    def push(self, frame, voice):
        if len(frame) != SAMPLES*2:
            raise ValueError('Expected 20 ms PCM')
        if self.blocked:
            self.quiet = 0 if voice else self.quiet+1
            if self.quiet >= 30:
                self.reset()
            return None
        if not self.started:
            self.pre.append(frame)
            self.voiced = self.voiced+1 if voice else max(0, self.voiced-2)
            if self.voiced < 8:
                return None
            self.frames = list(self.pre); self.pre.clear(); self.started = True; self.quiet = 0
            return ('start', None)
        self.frames.append(frame)
        self.quiet = 0 if voice else self.quiet+1
        if self.quiet >= 30 or len(self.frames) >= 750:
            pcm = b''.join(self.frames)
            long = len(self.frames) >= 750
            self.reset()
            self.blocked = long
            return ('end', pcm)
        return None
