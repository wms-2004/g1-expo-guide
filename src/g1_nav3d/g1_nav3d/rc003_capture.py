"""RC003 push-to-talk capture on PC2 and its local media connection."""

import argparse
import re
import signal
import socket
import struct
from pathlib import Path

from .duplex_pcm import FRAME_BYTES


CONTROL = {b'P': 'press', b'R': 'release', b'X': 'abort'}
DEVICE = 'org.bluez.Device1'
CHARACTERISTIC = 'org.bluez.GattCharacteristic1'
UUID_SUFFIX = '-5a21-4f05-bc7d-af01f617b664'


class Rc003Capture:
    def __init__(self, path):
        self.path = str(path)
        self.peer = None

    def __enter__(self):
        return self

    def __exit__(self, *_args):
        self.close()

    def close(self):
        if self.peer is not None:
            self.peer.close()
            self.peer = None

    def read(self, limit):
        if self.peer is None:
            peer = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
            peer.setblocking(False)
            try:
                peer.connect(self.path)
            except OSError:
                peer.close()
                return []
            self.peer = peer
        events = []
        for _ in range(limit):
            try:
                packet = self.peer.recv(FRAME_BYTES + 2)
            except BlockingIOError:
                break
            except OSError:
                packet = b''
            if packet in CONTROL:
                events.append((CONTROL[packet], None))
            elif len(packet) == FRAME_BYTES + 1 and packet[:1] == b'A':
                events.append(('audio', packet[1:]))
            else:
                self.close()
                events.append(('abort', None))
                break
        return events

    def clear(self):
        self.read(256)


class AtvvDecoder:
    def __init__(self, send, write_command, log, rearm=lambda _stream: None):
        import audioop

        self.decode = audioop.adpcm2lin
        self.send = send
        self.write_command = write_command
        self.log = log
        self.rearm = rearm
        self.capabilities = False
        self.requested = False
        self.active = False
        self.state = (0, 0)
        self.stream = 0
        self.pending = bytearray()

    def abort(self):
        if self.active:
            self.send(b'X')
        self.active = self.requested = False
        self.pending.clear()

    def control(self, data):
        if not data:
            return
        opcode = data[0]
        if opcode == 0x0b and len(data) >= 7:
            self.capabilities = True
            self.log('ATVV ready')
        elif opcode in (0x08, 0x10) and self.capabilities and not self.requested:
            self.requested = True
            self.write_command(b'\x0c\x00')
        elif opcode == 0x04 and len(data) >= 4 and self.capabilities:
            self.abort()
            if data[2] != 2:
                self.log(f'ATVV unsupported codec {data[2]}')
                return
            self.active = True
            self.state = (0, 0)
            self.stream = data[3]
            self.send(b'P')
            self.log('ATVV press')
        elif opcode in (0x00, 0x13):
            self.requested = False
            if self.active:
                if self.pending:
                    self.send(b'A' + bytes(self.pending).ljust(FRAME_BYTES, b'\0'))
                self.send(b'R')
                self.active = False
                self.pending.clear()
                self.log('ATVV release')
                self.rearm(self.stream)

    def audio(self, data):
        if not self.active:
            return
        if len(data) == 120:
            pcm, self.state = self.decode(data, 2, self.state)
            self.pending.extend(pcm)
            while len(self.pending) >= FRAME_BYTES:
                self.send(b'A' + bytes(self.pending[:FRAME_BYTES]))
                del self.pending[:FRAME_BYTES]
        elif len(data) >= 7 and data[0] == 0x0a and data[6] <= 88:
            self.state = (struct.unpack_from('>h', data, 4)[0], data[6])


def run_bridge(path, address):
    import dbus
    from dbus.mainloop.glib import DBusGMainLoop
    from gi.repository import GLib

    DBusGMainLoop(set_as_default=True)
    bus = dbus.SystemBus()
    manager = dbus.Interface(bus.get_object('org.bluez', '/'), 'org.freedesktop.DBus.ObjectManager')
    loop = GLib.MainLoop()
    peer = None
    clients, receivers = {}, []
    device_path = None
    rearm_source = None

    def log(message):
        print(message, flush=True)

    def send(packet):
        nonlocal peer
        if peer is not None:
            try:
                peer.send(packet)
            except OSError:
                peer.close()
                peer = None

    def write_command(data):
        clients[2].WriteValue(dbus.ByteArray(data),
                              dbus.Dictionary({'type': 'request'}, signature='sv'), timeout=3)

    def resume_notifications():
        nonlocal rearm_source
        rearm_source = None
        try:
            clients[3].StartNotify(timeout=3)
            log('ATVV rearmed')
        except dbus.DBusException as exc:
            log(f'ATVV rearm failed: {exc.get_dbus_name()}')
            detach()
        return False

    def rearm(stream):
        nonlocal rearm_source
        # Some RC003 firmware invalidates the audio subscription on MIC_CLOSE.
        # The release is already queued for Duplex before resetting BlueZ.
        write_command(bytes((0x0d, stream)))
        clients[3].StopNotify(timeout=3)
        rearm_source = GLib.timeout_add(180, resume_notifications)

    decoder = AtvvDecoder(send, write_command, log, rearm)

    def detach():
        nonlocal device_path, rearm_source
        if rearm_source is not None:
            GLib.source_remove(rearm_source)
            rearm_source = None
        decoder.abort()
        decoder.capabilities = False
        for receiver in receivers:
            receiver.remove()
        for number in (3, 4):
            if number in clients:
                try:
                    clients[number].StopNotify(timeout=2)
                except dbus.DBusException:
                    pass
        receivers.clear()
        clients.clear()
        device_path = None

    def receive(interface, changed, _invalidated, *, number):
        if interface != CHARACTERISTIC or 'Value' not in changed:
            return
        data = bytes(changed['Value'])
        try:
            if number == 4:
                decoder.control(data)
            else:
                decoder.audio(data)
        except dbus.DBusException as exc:
            log(f'ATVV command failed: {exc.get_dbus_name()}')
            detach()

    def connect_remote():
        nonlocal device_path
        try:
            objects = manager.GetManagedObjects(timeout=2)
            for candidate, interfaces in objects.items():
                state = interfaces.get(DEVICE, {})
                if (str(state.get('Address', '')).upper() == address and
                        all(state.get(key) for key in ('Paired', 'Connected', 'ServicesResolved'))):
                    break
            else:
                if device_path is not None:
                    log('ATVV disconnected')
                    detach()
                return True
            if candidate == device_path and decoder.capabilities:
                return True
            if device_path is not None:
                detach()
            paths = {}
            for child, interfaces in objects.items():
                uuid = interfaces.get(CHARACTERISTIC, {}).get('UUID', '')
                for number in (2, 3, 4):
                    if child.startswith(candidate + '/') and uuid == f'ab5e000{number}{UUID_SUFFIX}':
                        paths[number] = child
            if paths.keys() != {2, 3, 4}:
                return True
            device_path = candidate
            for number in (2, 4, 3):
                proxy = bus.get_object('org.bluez', paths[number])
                clients[number] = dbus.Interface(proxy, CHARACTERISTIC)
                if number == 2:
                    continue
                receivers.append(bus.add_signal_receiver(
                    lambda *args, number=number: receive(*args, number=number),
                    signal_name='PropertiesChanged', dbus_interface='org.freedesktop.DBus.Properties',
                    bus_name='org.bluez', path=paths[number]))
                clients[number].StartNotify(timeout=3)
            write_command(bytes.fromhex('0a 01 00 00 03 03'))
        except dbus.DBusException as exc:
            log(f'ATVV connection failed: {exc.get_dbus_name()}')
            detach()
        return True

    with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as listener:
        listener.bind(str(path))
        try:
            path.chmod(0o600)
            listener.listen(1)

            def accept(_fd, _condition):
                nonlocal peer
                connection, _address = listener.accept()
                connection.setblocking(False)
                if peer is not None:
                    peer.close()
                peer = connection
                return True

            def stop():
                loop.quit()
                return False

            GLib.io_add_watch(listener.fileno(), GLib.PRIORITY_DEFAULT, GLib.IO_IN, accept)
            GLib.unix_signal_add(GLib.PRIORITY_DEFAULT, signal.SIGTERM, stop)
            GLib.unix_signal_add(GLib.PRIORITY_DEFAULT, signal.SIGINT, stop)
            GLib.timeout_add_seconds(1, connect_remote)
            connect_remote()
            loop.run()
        finally:
            detach()
            if peer is not None:
                peer.close()
            path.unlink()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--socket', type=Path, required=True)
    parser.add_argument('--device', required=True, type=str.upper)
    args = parser.parse_args()
    if not re.fullmatch(r'[0-9A-F]{2}(:[0-9A-F]{2}){5}', args.device):
        parser.error('Expected the Bluetooth address of an already paired RC003.')
    run_bridge(args.socket, args.device)
