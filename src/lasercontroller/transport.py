"""LaserCube WiFi/LAN protocol. Opening a link requires an explicit call."""

from dataclasses import dataclass
from ipaddress import IPv4Address
import socket
import struct

CMD = 45457
DATA = 45458
INFO = 0x77
FEEDBACK = 0x78
OUTPUT = 0x80
RATE = 0x82
FREE = 0x8A
CLEAR = 0x8D
SAMPLES = 0xA9
PACKET_SIZE = 80
SOCKET_BUFFER = 5 * 1024 * 1024
COMMANDS = {FEEDBACK: 'feedback', CLEAR: 'buffer clear', RATE: 'sample rate', OUTPUT: 'output'}


@dataclass(frozen=True)
class DeviceInfo:
    firmware: tuple
    flags: int
    rate: int
    maximum: int
    free: int
    capacity: int
    battery: int
    temperature: int
    network: int
    serial: str
    address: str
    model: int
    name: str

    @property
    def identity(self):
        return self.model, self.serial, self.firmware, self.capacity, self.maximum

    @property
    def output(self):
        # Earlier firmware reports zero regardless of actual output state.
        return bool(self.flags & 1) if self.firmware >= (2, 2) else None

    def blocked(self, rate):
        if self.model != 10:
            return 'Unsupported model / expected Ultra MK2 model 10'
        if self.flags & 12:
            return 'Device temperature warning or fault'
        if not self.flags & 2:
            return 'Interlock flag is off'
        if not 6000 <= rate <= min(35000, self.maximum):
            return 'Rate outside device range'
        return ''


def parse_info(data):
    """Decode the complete protocol-v0 GET_FULL_INFO message, never a prefix."""
    if len(data) != 64 or data[:3] != bytes((INFO, 0, 0)):
        return None
    low, high, rate, maximum, channels, free, size = struct.unpack_from('<HHIIBHH', data, 6)
    if ((low, high, channels) != (0, 4095, 3) or not 0 < rate <= maximum
            or not size or free > size or not data[3] or data[26:32] in (bytes(6), b'\xff'*6)):
        return None
    name = data[38:64].split(b'\0', 1)[0]
    if not name or any(c < 32 or c > 126 for c in name):
        return None
    return DeviceInfo((data[3], data[4]), data[5], rate, maximum, free, size, data[23],
                      struct.unpack_from('b', data, 24)[0], data[25], data[26:32].hex(':'),
                      str(IPv4Address(data[32:36])), data[37], name.decode('ascii'))


def packet(samples, message, frame=0):
    if not 1 <= len(samples) <= PACKET_SIZE or any(len(s) != 10 for s in samples):
        raise ValueError('Invalid packet size')
    # The specification reserves byte 3, but LaserOS and the hardware-proven
    # single-file sender both roll a drawing counter there. Match them.
    return bytes((SAMPLES, 0, message % 256, frame % 256)) + b''.join(samples)


def parse_feedback(data):
    """DATA replies echo a running number in byte 1, unlike CMD status codes."""
    if len(data) == 4 and data[0] == FREE:
        return data[1], struct.unpack_from('<H', data, 2)[0]
    return None


class UDPLink:
    ports = (CMD, DATA)

    def __init__(self, address):
        ip = IPv4Address(address)
        if ip.is_unspecified or ip.is_multicast or ip.is_reserved or ip.is_loopback:
            raise ValueError('Enter a unicast device IPv4 address')
        self.address = str(ip)
        self.sockets = {}
        try:
            for port in self.ports:
                sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                self.sockets[port] = sock
                sock.setblocking(False)
                for option in (socket.SO_RCVBUF, socket.SO_SNDBUF):
                    sock.setsockopt(socket.SOL_SOCKET, option, SOCKET_BUFFER)
                sock.bind(('', port))
        except OSError:
            self.close()
            raise

    def send(self, port, data):
        self.sockets[port].sendto(data, (self.address, port))

    def replies(self):
        for port, sock in self.sockets.items():
            for _ in range(128):
                try:
                    data, peer = sock.recvfrom(4096)
                except BlockingIOError:
                    break
                if peer == (self.address, port) and data and (port == DATA) == (data[0] == FREE):
                    yield data

    def close(self):
        for sock in self.sockets.values():
            sock.close()
        self.sockets.clear()


class MonitorLink(UDPLink):
    """Status only, even if a caller accidentally requests configuration or DATA."""
    ports = (CMD,)

    def send(self, port, data):
        if port != CMD or data != bytes([INFO]):
            raise ValueError('Monitor only permits device information requests')
        super().send(port, data)


class Simulator:
    """In-memory consumer of the same command and data bytes as UDPLink."""

    capacity = 6000

    def __init__(self, clock):
        self.clock = clock
        self.last = clock()
        self.rate = 35000
        self.used = 0
        self.enabled = False
        self.info_pending = False
        self.feedback = False

    def send(self, port, data):
        cmd = data[0]
        if port == DATA:
            if cmd != SAMPLES or not self.enabled:
                raise ValueError('Unexpected data')
            self.used += (len(data) - 4) // 10
            if self.used > self.capacity:
                raise ValueError('Simulated buffer overflow')
        elif cmd == INFO:
            self.info_pending = True
        elif cmd == FEEDBACK:
            self.feedback = bool(data[1])
        elif cmd == RATE:
            self.rate = struct.unpack_from('<I', data, 1)[0]
        elif cmd == CLEAR:
            self.used = 0
        elif cmd == OUTPUT:
            self.enabled = bool(data[1])

    def replies(self):
        now = self.clock()
        self.used = max(0, self.used - (now - self.last) * self.rate)
        self.last = now
        free = int(self.capacity - self.used)
        if self.info_pending:
            self.info_pending = False
            data = bytearray(64)
            data[0] = INFO
            data[3:6] = bytes((1, 17, 2))
            struct.pack_into('<HIIBHH', data, 8, 4095, self.rate, 35000, 3, free, self.capacity)
            data[26:32] = b'OFFLIN'
            data[38:47] = b'Simulator'
            yield bytes(data)
        if self.feedback:
            yield struct.pack('<BBH', FREE, 0, free)

    def close(self):
        self.enabled = False
        self.used = 0
