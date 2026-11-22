"""Independent MiniMax ASR over G1's official microphone multicast; no motion SDK."""
from concurrent.futures import ThreadPoolExecutor
import fcntl
import json
import os
import queue
import socket
import struct
import threading
import time
import uuid

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import SetBool

from .params import load_config
from .minimax_client import MiniMaxClient, ProviderError
from .speech_frontend import EchoReference, SpeexFrontend, UtteranceSegmenter, FRAME, SAMPLES
from .wake_word import WakeWordGate


class SpeechRecognition(Node):
    def __init__(self):
        super().__init__('nav3d_asr')
        self.declare_parameter('config_file', '')
        self.declare_parameter('capture_enabled', True)
        filename = self.get_parameter('config_file').value or None
        if filename and filename.startswith('package://g1_nav3d'):
            from ament_index_python.packages import get_package_share_directory
            filename = filename.replace('package://g1_nav3d', get_package_share_directory('g1_nav3d'))
        self.cfg = load_config(filename).get('tour', {})
        self.backend = self.cfg.get('asr_backend', 'minimax')
        self.enabled = self.backend == 'minimax'
        self.capture = bool(self.get_parameter('capture_enabled').value)
        # Keep synthetic ROS tests silent unless a real deployment opts in.
        if (os.environ.get('ROS_DOMAIN_ID', '0') != '0'
                and os.environ.get('ROS_LOCALHOST_ONLY') == '1'
                and self.cfg.get('microphone_allow_in_localhost') is not True):
            self.capture = False
        self.alive, self.generation = True, 0
        self.frames, self.results = queue.Queue(maxsize=100), queue.Queue()
        self.pool = ThreadPoolExecutor(max_workers=2)
        self.jobs = []
        self.client = MiniMaxClient(self.cfg)
        self.wake_filter = WakeWordGate(self.cfg)
        self.preview_sent = False
        self.voice_started = 0.
        self.reference, self.segmenter = EchoReference(), UtteranceSegmenter()
        self.frontend = None
        self.current = None
        self.pending_ids = set()
        self.wake_claim = None
        self.last_packet = 0.
        self.warmup_until = 0.
        self.reference_id = None
        self.audio_active = None
        self.rms = 0.
        self.message = '等待 G1 麦克风音频流'
        self._stream_fault = False
        self._overrun = False
        self.event_pub = self.create_publisher(String, '/nav3d/asr/event', 20)
        self.status_pub = self.create_publisher(String, '/nav3d/asr/status',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String, '/nav3d/audio/reference', self.on_reference, 30)
        self.create_subscription(String, '/nav3d/audio/status', self.on_audio,
            QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_service(SetBool, '/nav3d/asr/enable', self.on_enable)
        self.create_timer(.02, self.tick)
        self.create_timer(.5, self.status)
        self.reader = None
        if self.enabled:
            try:
                self.frontend = SpeexFrontend()
            except RuntimeError as exc:
                self.enabled = False; self.message = str(exc)
        if self.enabled and self.capture:
            self.reader = threading.Thread(target=self.read_microphone, daemon=True)
            self.reader.start()

    def emit(self, event, **payload):
        self.event_pub.publish(String(data=json.dumps(dict(event=event, **payload), ensure_ascii=False)))

    def on_enable(self, req, res):
        if req.data and (self.backend != 'minimax' or self.frontend is None):
            res.success, res.message = False, 'MiniMax ASR 未配置或缺少回声消除库'
            return res
        self.abort('麦克风已停用' if not req.data else '麦克风重新启用')
        self.enabled = bool(req.data)
        res.success, res.message = True, '语音已启用' if self.enabled else '语音已停用'
        self.message = res.message
        return res

    def on_reference(self, msg):
        if self.frontend is None:
            return
        try:
            data = json.loads(msg.data)
            self.reference.add(data)
            if self.reference_id != data['request_id']:
                self.reference_id = data['request_id']
                self.warmup_until = data['start_ns']*1e-9+.45
        except (ValueError, KeyError, TypeError, OSError):
            self.abort('播报参考音频无效，语音保持暂停')
            self.enabled = False

    def on_audio(self, msg):
        try:
            data = json.loads(msg.data)
            if data.get('event') == 'playing':
                self.audio_active = data.get('request_id')
            if data.get('event') in ('finished', 'stopped', 'error'):
                self.reference.stop(data.get('request_id'), time.monotonic())
                if self.audio_active == data.get('request_id'):
                    self.audio_active = None
        except (ValueError, TypeError):
            return

    def read_microphone(self):
        while self.alive:
            stream = None
            try:
                interface = self.cfg.get('microphone_interface', 'eth0')
                stream = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
                address = socket.inet_ntoa(fcntl.ioctl(stream.fileno(), 0x8915,
                    struct.pack('256s', interface.encode()[:15]))[20:24])
                stream.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                stream.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 256*1024)
                stream.bind(('', 5555))
                stream.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP,
                    socket.inet_aton('239.168.123.161')+socket.inet_aton(address))
                stream.settimeout(.3)
                next_frame = None
                while self.alive:
                    try:
                        pcm, source = stream.recvfrom(16384)
                    except socket.timeout:
                        continue
                    if source[0] != self.cfg.get('microphone_source', '192.168.123.161'):
                        continue
                    if not pcm or len(pcm) % (SAMPLES*2):
                        continue  # Official G1 stream is 16 kHz mono PCM, no packet header.
                    now = time.monotonic()
                    self.last_packet = now
                    count = len(pcm)//(SAMPLES*2)
                    observed = now-count*FRAME
                    if next_frame is None or abs(next_frame-observed) > .25:
                        next_frame = observed
                    else:
                        next_frame += (observed-next_frame)*.03
                    for offset in range(0, len(pcm), SAMPLES*2):
                        try:
                            self.frames.put_nowait((next_frame, pcm[offset:offset+SAMPLES*2]))
                        except queue.Full:
                            self._overrun = True
                        next_frame += FRAME
            except OSError:
                self.message = 'G1 麦克风网络未就绪，自动重连中'
                for _ in range(10):
                    if not self.alive: break
                    time.sleep(.1)
            finally:
                if stream is not None: stream.close()

    def abort(self, message):
        self.generation += 1
        for id in self.pending_ids:
            self.emit('error', id=id, message=message)
        self.pending_ids.clear()
        self.wake_claim = None
        self.current = None
        self.segmenter.reset()
        self.message = message

    def submit(self, pcm):
        id, self.current = self.current, None
        gen = self.generation
        self.message = 'MiniMax 识别中'
        self.jobs = [f for f in self.jobs if not f.done()]
        if len(self.jobs) >= 2:
            self.emit('error', id=id, message='语音识别繁忙，请稍后重试')
            self.pending_ids.discard(id)
            return
        def work():
            try:
                text = self.client.transcribe(pcm, lambda: not self.alive or gen != self.generation)
                self.results.put((gen, id, 'result' if text else 'empty', text))
            except Exception as exc:
                error = str(exc) if isinstance(exc, ProviderError) else 'ASR 处理失败（'+type(exc).__name__+'）'
                self.results.put((gen, id, 'error', error))
        self.jobs.append(self.pool.submit(work))

    def preview_wake(self):
        """Inspect one early prefix, allowing a wake during a longer sentence.

        At most one request per utterance, and only when a final request still
        has a free worker. A preview can wake, never execute a partial command.
        """
        self.jobs = [f for f in self.jobs if not f.done()]
        if self.preview_sent or self.jobs or not self.current:
            return
        self.preview_sent = True
        pcm = b''.join(self.segmenter.frames)
        gen, id = self.generation, self.current
        def work():
            try:
                text = self.client.transcribe(pcm, lambda: not self.alive or gen != self.generation)
                self.results.put((gen, id, 'preview', text))
            except Exception:
                pass  # A failed prefix never replaces the final recognition.
        self.jobs.append(self.pool.submit(work))

    def tick(self):
        if self._overrun:
            self._overrun = False
            self.abort('麦克风处理积压，请重新说话')
            while not self.frames.empty():
                try: self.frames.get_nowait()
                except queue.Empty: break
        if self.capture and self.enabled and time.monotonic()-self.last_packet > 1.:
            if not self._stream_fault:
                self.abort('麦克风音频流中断，自动等待重连')
                self._stream_fault = True
        elif self._stream_fault:
            self._stream_fault = False
            self.message = '麦克风已连接，等待说话'
        for _ in range(16):
            try:
                stamp, pcm = self.frames.get_nowait()
            except queue.Empty:
                break
            if not self.enabled or self.frontend is None:
                continue
            if time.monotonic()-stamp > .6:
                self.abort('丢弃延迟麦克风数据，请重新说话')
                continue
            cleaned, voice, self.rms = self.frontend.process(pcm, self.reference.at(stamp))
            reference_ready = self.audio_active is None or self.audio_active == self.reference_id
            event = self.segmenter.push(cleaned, voice and reference_ready and stamp >= self.warmup_until)
            if not event:
                if (self.wake_filter.enabled and self.segmenter.started
                        and time.monotonic()-self.voice_started >= 1.2):
                    self.preview_wake()
                continue
            if event[0] == 'start':
                now = time.monotonic()
                # A later VAD onset, including echo, must not invalidate the
                # full transcript of an utterance whose wake prefix was heard.
                if not (self.wake_claim and self.wake_claim[0] in self.pending_ids
                        and now < self.wake_claim[1]):
                    self.generation += 1
                    self.pending_ids.clear()
                self.current = uuid.uuid4().hex
                self.voice_started, self.preview_sent = now, False
                self.pending_ids.add(self.current)
                self.message = '正在听，请说话'
                self.emit('start', id=self.current)
            else:
                self.submit(event[1])
        for _ in range(4):
            try:
                gen, id, event, value = self.results.get_nowait()
            except queue.Empty:
                break
            if gen != self.generation or not self.enabled:
                continue
            if event == 'preview':
                if id in self.pending_ids and self.wake_filter.match(value):
                    self.wake_claim = id, time.monotonic()+4.
                    self.emit('preview', id=id, text=value)
                continue
            self.pending_ids.discard(id)
            self.emit(event, id=id, **({'text': value} if event == 'result' else {'message': value}))
            self.message = '识别完成，等待说话' if event != 'error' else value

    def status(self):
        self.status_pub.publish(String(data=json.dumps(dict(backend=self.backend, model='asr-1.0',
            enabled=self.enabled, capture=self.capture, connected=time.monotonic()-self.last_packet < 1.,
            message=self.message, rms=round(self.rms, 1), aec=self.frontend is not None), ensure_ascii=False)))

    def destroy_node(self):
        self.alive = False; self.generation += 1
        if self.reader: self.reader.join(timeout=.6)
        self.pool.shutdown(wait=False, cancel_futures=True)
        if self.frontend: self.frontend.close()
        return super().destroy_node()


def main():
    rclpy.init(); node = SpeechRecognition()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
