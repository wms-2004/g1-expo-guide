import socket
import time

from g1_nav3d import g1_microphone
from g1_nav3d.duplex_pcm import FRAME_BYTES


def test_multicast_microphone_reassembles_frames_and_reports_loss(monkeypatch):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as reserved:
        reserved.bind(('127.0.0.1', 0))
        port = reserved.getsockname()[1]
    monkeypatch.setattr(g1_microphone, 'MICROPHONE_PORT', port)
    frame = b'\x12\x0a' * (FRAME_BYTES // 2)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
        sender.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton('127.0.0.1'))
        sender.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_LOOP, 1)
        with g1_microphone.G1Microphone('lo', '127.0.0.1') as microphone:
            assert not microphone.ready()
            end = time.monotonic() + 2.
            packet = None
            while packet is None and time.monotonic() < end:
                target = (g1_microphone.MICROPHONE_GROUP, port)
                sender.sendto(frame[:240], target)
                sender.sendto(frame[240:], target)
                time.sleep(.02)
                packet = microphone.take()
            assert packet is not None and packet[1] == frame
            assert microphone.ready()
            deadline = time.monotonic() + 1.
            while microphone.ready() and time.monotonic() < deadline:
                time.sleep(.02)
            assert not microphone.ready()
            assert microphone.take() is None
