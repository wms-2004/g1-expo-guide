"""Start the live microphone and speaker peer on PC2."""

import argparse
from contextlib import ExitStack
import ipaddress
import os
from pathlib import Path
import signal
import threading
from urllib.parse import urlsplit

from .duplex_media import SoftwareMediaClient
from .duplex_native_audio import NativePcmDevice, NativeSpeaker
from .g1_microphone import G1Microphone, MICROPHONE_SOURCE
from .speech_frontend import EchoReference, SpeexFrontend


def audio_endpoint(navigation_url):
    address = urlsplit(navigation_url)
    local = address.hostname in ('127.0.0.1', '::1', 'localhost')
    if (not address.hostname or address.username or address.password or
            (address.scheme != 'wss' and not (address.scheme == 'ws' and local))):
        raise ValueError('请指定 Duplex 导航 WSS 地址，本机联调可用 ws。')
    return address._replace(path='/api/robot/audio', query='', fragment='').geturl()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--interface', default='eth0', help='Unitree SDK 网口')
    parser.add_argument('--microphone-interface', help='麦克风组播接收网口，默认使用 SDK 网口')
    parser.add_argument('--microphone-source', default=MICROPHONE_SOURCE)
    parser.add_argument('--rc003-socket', type=Path, default=os.environ.get('DUPLEX_RC003_SOCKET'),
                        help='PC2 遥控器收音桥的套接字，设置时仅使用遥控器收音')
    parser.add_argument('--playback-tail-ms', type=int, default=0,
                        help='实机标定的播完等待时间，0 只报告估算结果')
    parser.add_argument('--echo-delay-ms', type=int, default=0,
                        help='按现场回声测试调整的播放参考延迟')
    args = parser.parse_args()
    token = os.environ.get('DUPLEX_ROBOT_TOKEN')
    if not token:
        parser.error('请设置 DUPLEX_ROBOT_TOKEN。')
    if min(args.playback_tail_ms, args.echo_delay_ms) < 0:
        parser.error('音频延迟不能为负值。')
    try:
        source = str(ipaddress.IPv4Address(args.microphone_source))
        endpoint = audio_endpoint(os.environ.get('DUPLEX_ROBOT_URL', ''))
    except ValueError as exc:
        parser.error(str(exc))
    from ament_index_python.packages import get_package_prefix
    binary = Path(get_package_prefix('g1_velocity_bridge')) / 'lib/g1_velocity_bridge/nav_duplex_pcm_audio'
    stopped = threading.Event()
    signal.signal(signal.SIGINT, lambda *_args: stopped.set())
    signal.signal(signal.SIGTERM, lambda *_args: stopped.set())

    def status(message):
        print(message, flush=True)

    try:
        with ExitStack() as stack:
            speaker = stack.enter_context(NativeSpeaker(binary, interface=args.interface))
            if args.rc003_socket:
                from .rc003_capture import Rc003Capture

                microphone = stack.enter_context(Rc003Capture(args.rc003_socket))
                device = NativePcmDevice(speaker, tail_ms=args.playback_tail_ms)
                capture_options = dict(read_ptt_events=microphone.read, capture_ready=speaker.available)
                status(f'RC003 按键收音，等待 Duplex 会话（{device.clock_source}）')
            else:
                microphone = stack.enter_context(G1Microphone(
                    args.microphone_interface or args.interface, source, log=status))
                frontend = SpeexFrontend()
                stack.callback(frontend.close)
                reference = EchoReference()
                device = NativePcmDevice(speaker, tail_ms=args.playback_tail_ms, reference=reference,
                                         reference_delay_ms=args.echo_delay_ms)

                def capture_frames(limit):
                    return [(round(stamp * 1_000_000_000), frontend.process(pcm, reference.at(stamp))[0])
                            for stamp, pcm in microphone.take_frames(limit)]

                capture_options = dict(read_capture_frames=capture_frames,
                                       capture_ready=lambda: microphone.ready() and speaker.available())
                status(f'等待 G1 麦克风和 Duplex 会话（{device.clock_source}）')
            stack.enter_context(SoftwareMediaClient(endpoint, token, device=device,
                clear_capture=microphone.clear, status=status, **capture_options))
            stopped.wait()
    except (OSError, RuntimeError) as exc:
        parser.exit(1, f'机身音频启动失败（{exc}）\n')
