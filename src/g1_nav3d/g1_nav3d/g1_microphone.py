"""G1 microphone multicast and a bounded live PCM source."""

from collections import deque
import fcntl
import socket
import struct
import threading
import time

from .duplex_pcm import FRAME_BYTES


MICROPHONE_GROUP = '239.168.123.161'
MICROPHONE_PORT = 5555
MICROPHONE_SOURCE = '192.168.123.161'
FRAME_SECONDS = .02


def open_microphone(interface):
    stream = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
    try:
        address = fcntl.ioctl(stream.fileno(), 0x8915, struct.pack('256s', interface.encode()[:15]))[20:24]
        stream.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        stream.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 256 * 1024)
        stream.bind(('', MICROPHONE_PORT))
        stream.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP,
                          socket.inet_aton(MICROPHONE_GROUP) + address)
        stream.settimeout(.3)
        return stream
    except OSError:
        stream.close()
        raise


def receive_pcm(stream, source):
    pcm, (address, _) = stream.recvfrom(16384)
    return pcm if address == source and len(pcm) % 2 == 0 else b''


class G1Microphone:
    def __init__(self, interface, source, *, log=lambda message: None):
        self.interface = interface
        self.source = source
        self.log = log
        self.lock = threading.Lock()
        self.frames = deque(maxlen=16)
        self.partial = b''
        self.next_at = None
        self.last_packet = float('-inf')
        self.stop = threading.Event()
        self.worker = None

    def __enter__(self):
        self.worker = threading.Thread(target=self._receive, name='g1-microphone', daemon=True)
        self.worker.start()
        return self

    def __exit__(self, *_args):
        self.stop.set()
        self.worker.join(timeout=1.)

    def ready(self):
        with self.lock:
            return time.monotonic() - self.last_packet < .6

    def clear(self):
        with self.lock:
            self.frames.clear()
            self.partial = b''
            self.next_at = None

    def take(self):
        return next(iter(self.take_frames(1)), None)

    def take_frames(self, limit):
        now = time.monotonic()
        frames = []
        with self.lock:
            while self.frames and len(frames) < limit:
                captured_at, pcm = self.frames.popleft()
                if now - captured_at <= .32:
                    frames.append((captured_at, pcm))
        return frames

    def _accept(self, pcm, now):
        with self.lock:
            if now - self.last_packet >= .6:
                self.frames.clear()
                self.partial = b''
                self.next_at = None
            self.last_packet = now
            pcm = self.partial + pcm
            length = len(pcm) // FRAME_BYTES * FRAME_BYTES
            self.partial = pcm[length:]
            if not length:
                return
            observed = now - len(pcm) / 32000
            if self.next_at is None or abs(self.next_at - observed) > .25:
                self.next_at = observed
            else:
                self.next_at += (observed - self.next_at) * .03
            for offset in range(0, length, FRAME_BYTES):
                self.frames.append((self.next_at, pcm[offset:offset + FRAME_BYTES]))
                self.next_at += FRAME_SECONDS

    def _receive(self):
        last_error = None
        while not self.stop.is_set():
            try:
                with open_microphone(self.interface) as stream:
                    last_error = None
                    while not self.stop.is_set():
                        try:
                            pcm = receive_pcm(stream, self.source)
                        except socket.timeout:
                            continue
                        if pcm:
                            self._accept(pcm, time.monotonic())
            except OSError as exc:
                with self.lock:
                    self.last_packet = float('-inf')
                self.clear()
                if str(exc) != last_error:
                    last_error = str(exc)
                    self.log(f'G1 麦克风网口 {self.interface} 异常，等待重连（{exc}）')
                self.stop.wait(.5)
