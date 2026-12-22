"""Test-only MK2 receiver. No sockets or imports from the sender under test."""
import struct
import time

CMD, DATA = 45457, 45458
INFO, FEEDBACK, OUTPUT, RATE, FREE, CLEAR, SAMPLES = 0x77, 0x78, 0x80, 0x82, 0x8a, 0x8d, 0xa9
PACKET_SIZE = 80


class Receiver:
    """Consume at the device clock. Queue replies at packet arrival, not on the next tick."""
    def __init__(self, capacity=6000, drop_every=0):
        self.now = self.remainder = 0.0
        self.capacity = capacity
        self.rate = 35000
        self.used = self.received = self.packets = 0
        self.underruns = self.missing = self.high = 0
        self.low = capacity
        self.output = self.closed = False
        self.pending = []
        self.commands = []
        self.drop_every = drop_every

    def advance(self, dt):
        self.now += dt
        if self.output and self.received:
            due = self.remainder + dt*self.rate
            count = int(due)
            self.remainder = due - count
            if count > self.used:
                self.underruns += 1
                self.missing += count - self.used
            self.used = max(0, self.used-count)
            self.low = min(self.low, self.used)

    def send(self, port, data):
        assert not self.closed
        code = data[0]
        if port == DATA:
            assert self.output and code == SAMPLES and data[2] == self.packets % 256
            count, extra = divmod(len(data)-4, 10)
            assert not extra and 1 <= count <= PACKET_SIZE
            self.packets += 1
            self.received += count
            self.used += count
            self.high = max(self.high, self.used)
            if self.used > self.capacity:
                raise ValueError('Receiver overflow')
            if not self.drop_every or self.packets % self.drop_every:
                self.pending.append(struct.pack('<BBH', FREE, data[2], self.capacity-self.used))
            return
        assert port == CMD
        if len(self.commands) < 32:
            self.commands.append(data)
        if code == INFO:
            info = bytearray(64)
            info[:6] = bytes((code, 0, 0, 2, 2, 2 + self.output))
            struct.pack_into('<HIIBHH', info, 8, 4095, self.rate, 35000, 3, self.capacity-self.used, self.capacity)
            info[26:32] = b'OFFLIN'
            info[23:25] = bytes([91, 24])
            info[37:47] = bytes([10]) + b'Mock Cube'
            self.pending.append(bytes(info))
            return
        if code == OUTPUT:
            self.output = bool(data[1])
        elif code == RATE:
            self.rate = struct.unpack_from('<I', data, 1)[0]
        elif code == CLEAR:
            self.used = 0
        else:
            assert code == FEEDBACK
        self.pending.append(bytes((code, 0)))

    def replies(self):
        result, self.pending = self.pending, []
        return result

    def close(self):
        self.closed = True


class RealtimeReceiver(Receiver):
    """In TouchDesigner the main thread, including its stalls, drives time."""
    def __init__(self):
        super().__init__()
        self.last = time.monotonic()

    def send(self, port, data):
        now = time.monotonic()
        self.advance(now-self.last)
        self.last = now
        super().send(port, data)
