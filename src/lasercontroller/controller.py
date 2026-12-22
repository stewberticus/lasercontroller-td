"""Per-component state. Each tick consumes fresh geometry on the TD main thread."""

from collections import OrderedDict
import math
import struct
import threading
from copy import copy
import time
from dataclasses import dataclass

from . import planner
from . import qualification
from . import scan
from . import transport


@dataclass(frozen=True)
class Settings:
    mode: str = 'preview'
    address: str = '192.168.1.1'
    tuning: planner.Tuning = planner.Tuning()


TIMEOUT = 0.5  # Setup and streaming.
IDLE_TIMEOUT = 2.0  # Connected without output. Rides out app switches.
# A long TouchDesigner cook or app switch can freeze every Python thread. Count
# at most this much of any one gap as device silence: replies wait in the socket.
MAX_SILENT_STEP = .1
# Pacing proven on hardware in the earlier single-file sender: short bursts and
# a queue held near two thirds of the 6000-sample buffer.
MAX_PACKETS = 24  # One main-thread refill per cook.
BURST_PACKETS = 12  # One sender-thread poll.
# LaserOS typically sends 3 packets back to back. The report counts later ones
# separately. Do not cap polls at 3: delayed polls then drain the queue.
STEADY_PACKETS = 3
PACKET_GAP = .0002  # Between later packets of a sender-thread burst.
TARGET_QUEUE = 3920  # 112 ms at 35 kpps, one packet under the two-thirds line.
INFO_INTERVAL = 0.2
DEVICE_FIELDS = (
    ('Phase', 'Session'), ('Device', 'Device Name'), ('Model', 'Model Number'),
    ('Serial', 'Device ID'), ('Firmware', 'Firmware'), ('Address', 'Reported IPv4'),
    ('Network', 'Connection'), ('Currentrate', 'Reported Rate (pps)'), ('Maxrate', 'Maximum Rate (pps)'),
    ('Temperature', 'Temperature (C)'), ('Battery', 'Battery'), ('Interlock', 'Interlock Flag'),
    ('Thermal', 'Thermal Status'), ('Outputflag', 'Reported Output'), ('Packeterrors', 'Packet Errors'),
    ('Replyage', 'Info Age (ms)'), ('Feedbackage', 'Data Reply Age (ms)'),
    ('Free', 'Estimated Free Samples'), ('Capacity', 'Buffer Capacity'),
    ('Queue', 'Estimated Queue (ms)'), ('Blocker', 'Output Blocker'),
)


class Controller(scan.Plan):
    def __init__(self, clock=time.monotonic, open_device=transport.UDPLink,
                 open_monitor=transport.MonitorLink, *, background=False):
        self.background = background
        self.burst = MAX_PACKETS
        self.gap = 0.
        self.guard = True
        self._worker = None
        self._cancel = None
        self.clock = clock
        self.open_device = open_device
        self.open_monitor = open_monitor
        self.link = None
        self.report = None
        self.status = 'Preview'
        self.reason = ''
        self._clear()

    def _clear(self):
        self.session = None
        self.enabled = False
        self.phase = 'Offline'
        self.info = None
        self.waiting = set()
        self.outstanding = OrderedDict()
        self.late = set()  # Outstanding packets sent after the first few of a burst.
        self.last_feedback = None
        self.last_pump = None
        self.awake = self.reply_awake = self.feedback_awake = 0.
        self._clear_plan()
        self.pending = []
        self.last_loop = None
        self.anchor = None
        self.last_xy = planner._pack_blank(0, 0)[:4]
        self.blackouts = self.applied_blackouts = 0
        self.empty_report = False
        self.offset = 0
        self.capacity = 0
        self.free = 0
        self.messages = 0
        self.frames = 0
        self.samples_sent = 0

    def stop(self, reason='Stopped', *, error=False):
        if self._worker is not None:
            worker = self._worker
            worker.cancel(reason, error)
            self._poll_worker()
            return
        link, self.link = self.link, None
        failed = False
        if link is not None:
            if self.enabled or self.phase == 'Enabling':
                for command in (bytes([transport.OUTPUT, 0]), bytes([transport.CLEAR])):
                    try:
                        link.send(transport.CMD, command)
                    except OSError:
                        failed = True
            link.close()
        self.status = reason + (' (stop command failed)' if failed else '')
        if self.report is not None and self.report.end is None:
            self._record()
            now = self.clock()
            self.report.final_queue = self.capacity - self.free if self.enabled else None
            self.report.final_feedback_ms = (round((now - self.last_feedback) * 1000, 1)
                                             if self.last_feedback is not None else None)
            self.report.finish(now, self.status, error or failed)
        self._clear()
        self.error = error or failed
        self.reason = self.status if link is not None else ''

    def _start(self, settings):
        self.report = qualification.Report(settings.mode, settings.tuning.dac_rate, self.clock(), self._refill_target(settings.tuning.dac_rate))
        if settings.mode == 'simulate':
            self.link = transport.Simulator(self.clock)
        elif settings.mode == 'monitor':
            self.link = self.open_monitor(settings.address)
        elif settings.mode == 'device':
            self.link = self.open_device(settings.address)
        else:
            raise ValueError('Select Simulate or Device first')
        self.reason = ''
        self.error = False
        self.session = settings
        self.last_reply = self.clock()
        self.phase = self.status = 'Connecting'
        self._request_info(self.last_reply)

    @property
    def connected(self):
        return self.info is not None and self.session.mode in ('device', 'monitor')

    def blocker(self):
        if not self.connected:
            return 'Connect first'
        if self.session.mode == 'monitor':
            return 'Monitor only'
        reason = self.info.blocked(self.session.tuning.dac_rate)
        if reason:
            return reason
        if self.info.output:
            return 'Device reports output already enabled'
        if self.info.free != self.capacity:
            return 'Device buffer is not empty'
        if not self.repeat:
            return 'Supply valid geometry'
        return ''

    def device_metrics(self):
        """Live controller readings only. Queue fill includes in-flight samples."""
        if not self.connected:
            return {}
        return dict(ratepct=100 * self.info.rate / self.info.maximum if self.info.maximum else 0,
                    bufferpct=100 * (self.capacity-self.free) / self.capacity if self.capacity else 0,
                    feedbackms=-1 if self.last_feedback is None else 1000 * (self.clock()-self.last_feedback))

    def device_values(self):
        """Mirrors DEVICE_FIELDS. Never publish simulated readings as a real device."""
        if not self.connected:
            phase = self.phase if self.link and self.session.mode != 'simulate' else 'Offline'
            return (phase,) + ('—',) * (len(DEVICE_FIELDS)-1)
        d = self.info
        network = {0: 'LAN server', 1: 'WiFi server', 2: 'LAN client', 3: 'WiFi client'}
        battery = 'Charging' if d.battery == 255 else (f'{d.battery}%' if d.battery <= 100 else 'Unknown')
        thermal = 'Fault' if d.flags & 8 else 'Warning' if d.flags & 4 else 'Normal'
        output = 'Unknown' if d.output is None else ('On' if d.output else 'Off')
        errors = str(d.flags >> 4) if d.firmware >= (2, 2) else 'Unknown'
        now = self.clock()
        age = '—' if self.last_feedback is None else str(round((now-self.last_feedback)*1000))
        return (self.phase, d.name, str(d.model), d.serial, '%d.%d' % d.firmware, d.address,
                network.get(d.network, 'Unknown'), str(d.rate), str(d.maximum), str(d.temperature),
                battery, 'On' if d.flags & 2 else 'Off', thermal, output, errors,
                str(round((now-self.last_reply)*1000)), age, str(self.free), str(self.capacity),
                f'{1000*(self.capacity-self.free)/d.rate:.1f}',
                (self.blocker() or '—') if self.phase == 'Monitoring' else '—')

    def tick(self, paths, settings, start=False, *, connect=False):
        """Connect only monitors. A Start pulse is never saved for a later frame."""
        try:
            if self._worker is not None and not self._poll_worker():
                return
            device = settings.mode == 'device'
            monitor = settings.mode == 'monitor'
            if monitor:
                start = False
            if self.session and self.session != settings:
                # Pending samples own their original packed bytes. _begin_frame
                # picks up the newest valid plan at the next drawing boundary.
                if self.session.mode != settings.mode:
                    self.stop('Mode changed')
                    return
                if self.session.address != settings.address:
                    self.stop('Device address changed')
                    return
                if self.session.tuning.dac_rate != settings.tuning.dac_rate:
                    self.stop('Sample rate changed')
                    return
                self.session = settings
            was_lit = self.repeat is not None
            if monitor:
                # Read-only telemetry must not depend on a drawable frame.
                if self.paths or self.repeat:
                    self._clear_plan()
                drawable = False
            else:
                drawable = self._plan(paths, settings.tuning)
            if not drawable:
                start = False
                if self.phase in ('Configuring', 'Verifying', 'Enabling'):
                    self.stop('Drawing lost during setup')
                    return
                if was_lit:
                    self.blackouts += 1
                if self._worker is None:
                    self._discard_pending()
            if self._worker is not None:
                self._worker.publish(self)
                self._poll_worker()
                return
            if self.link is None:
                if ((device or monitor) and connect) or (settings.mode == 'simulate' and start):
                    self._start(settings)
                else:
                    if not self.reason:
                        self.error = False
                    self.status = 'Preview' if settings.mode == 'preview' else 'Disarmed'
                    if self.reason:
                        self.status += ' / ' + self.reason
                    elif device and start:
                        self.status += ' / Connect first'
                    return
            # Only a pulse received *after* a completed check can advance to setup.
            self._pump(device and start and not connect and self.phase == 'Monitoring')
            if self.link is not None:
                self._record()
                if device and self.enabled and self.background:
                    worker = _Sender(self)
                    worker.start()
                    self._worker = worker
        except Exception as exc:
            self.stop('Error / ' + str(exc), error=True)
            if start or connect:
                self.reason = self.status

    def _poll_worker(self):
        worker = self._worker
        if worker.is_alive():
            self.__dict__.update(worker.readings)
            if self.repeat is None:
                self.started = None
                self.status = 'Blackout'
            return True
        worker.join()
        self._worker = None
        self.link = None  # The worker already closed the transport.
        self._clear()
        self.status = self.reason = worker.engine.status
        self.error = worker.engine.error
        return False

    def _record(self):
        self.report.update(self.phase, self.messages, self.samples_sent, self.frames,
                           self.capacity - self.free)

    def _request_info(self, now):
        self.link.send(transport.CMD, bytes([transport.INFO]))
        self.last_info = now
        self.report.info_queries += 1

    def _discard_pending(self):
        self.pending = []
        self.offset = 0
        self.last_loop = self.started = None
        x, y = struct.unpack('<HH', self.last_xy)
        self.anchor = (x / 2047.5 - 1, y / 2047.5 - 1)

    def _configure(self, now):
        self.phase = 'Configuring'
        self.deadline = now + TIMEOUT
        for cmd in (bytes([transport.FEEDBACK, 1]), bytes([transport.CLEAR]),
                    struct.pack('<BI', transport.RATE, self.tuning.dac_rate)):
            self.waiting.add(cmd[0])
            self.link.send(transport.CMD, cmd)

    def _read_device(self, data, now):
        if len(data) == 2 and data[0] in transport.COMMANDS:
            if data[1]:
                raise ValueError('Device rejected ' + transport.COMMANDS[data[0]])
            self.waiting.discard(data[0])
            return
        feedback = transport.parse_feedback(data)
        if feedback is not None:
            number, free = feedback
            if free <= self.capacity and number in self.outstanding:
                # A delayed report predates any packets still in flight after this one.
                pending = len(self.outstanding)
                while self.outstanding:
                    key, _ = self.outstanding.popitem(last=False)
                    if key in self.late:
                        self.late.discard(key)
                        self.report.late_skipped += key != number
                    if key == number:
                        break
                self.free = max(0, free - sum(self.outstanding.values()))
                # Only the final acknowledgement of the latest burst describes
                # its full depth. Anchor to send time, never to reply arrival.
                if not self.outstanding and self.messages:
                    depth = self.capacity - free
                    if depth:
                        self.queue_deadline = self.last_send + min(
                            self.report.window, depth / self.tuning.dac_rate)
                    else:
                        self.report.empty += 1
                        self.empty_report = True
                self.last_feedback = now
                self.feedback_awake = self.awake
                self.report.feedback(now, pending - len(self.outstanding) - 1)
            else:
                self.report.unmatched += 1
            return
        info = transport.parse_info(data)
        if info is None:
            if data and data[0] == transport.INFO:
                raise ValueError('Invalid device information')
            return
        if self.info and info.identity != self.info.identity:
            raise ValueError('Device identity or capabilities changed')
        self.info = info
        self.report.information(info, now, self.phase)
        self.last_reply = now
        self.reply_awake = self.awake
        self.capacity = info.capacity
        self.free = max(0, info.free - sum(self.outstanding.values()))
        if self.phase == 'Connecting':
            self.phase = 'Monitoring'
        if self.phase == 'Monitoring':
            return
        reason = info.blocked(self.tuning.dac_rate)
        if reason:
            raise ValueError(reason)
        if self.phase in ('Verifying', 'Enabling', 'Streaming') and info.rate != self.tuning.dac_rate:
            raise ValueError('Device rate does not match request')
        if self.phase == 'Verifying':
            if not self.repeat:
                self.phase = 'Monitoring'
                return
            reason = self.blocker()
            if reason:
                raise ValueError(reason)
            self.phase = 'Enabling'
            self.waiting.add(transport.OUTPUT)
            self.link.send(transport.CMD, bytes([transport.OUTPUT, 1]))
        elif self.phase == 'Streaming' and info.output is False:
            raise ValueError('Device reports output disabled')
        elif self.phase == 'Streaming' and self.messages and info.free == self.capacity:
            # The session report counts empty readings. Keep the original
            # stall deadline, but don't credit drained samples on the next fill.
            self.empty_report = True

    def _refill_target(self, rate):
        return TARGET_QUEUE if rate == 35000 else 1500

    def _check_gap(self, instant, origin, deadline, stage):
        # The sender thread keeps refilling through a stall. A stale drawing
        # still stops it through _Sender.MAX_AGE.
        if self.guard and instant >= deadline:
            gap = (instant - origin) * 1000
            limit = (deadline - origin) * 1000
            raise ValueError(f'Stream gap {gap:.2f} ms reached {limit:.2f} ms ({stage})')

    def _pump(self, arm=False):
        now = self.clock()
        self.report.tick(now)
        idle = self.phase in ('Connecting', 'Monitoring')
        step = now - (self.last_reply if self.last_pump is None else self.last_pump)
        # Setup and the synchronous sender keep strict wall-clock deadlines.
        self.awake += min(step, MAX_SILENT_STEP) if idle or not self.guard else step
        self.last_pump = now
        silence = now - self.last_reply
        if self.awake - self.reply_awake >= (IDLE_TIMEOUT if idle else TIMEOUT):
            self.stop('Reply timeout', error=True)
            return
        simulate = self.session.mode == 'simulate'
        if simulate:
            for data in self.link.replies():
                reply = transport.parse_info(data)
                if reply:
                    self.free, self.capacity = reply.free, reply.capacity
                    self.last_reply = now
                    self.reply_awake = self.awake
                else:
                    _, self.free = transport.parse_feedback(data)
            if not self.enabled:
                self._configure(now)
                self.waiting.clear()
                self.link.send(transport.CMD, bytes([transport.OUTPUT, 1]))
                self.enabled = True
                self.phase = 'Simulating'
                self.report.streaming(now)
            self.status = self.phase
        else:
            if self.phase in ('Configuring', 'Verifying', 'Enabling') and now >= self.deadline:
                raise ValueError('Device setup timeout')
            if self.enabled and self.awake - self.feedback_awake >= TIMEOUT:
                raise ValueError('Data feedback timeout')
            # Do not refill from a stale drawing after a stalled host. This check
            # runs before reading queued replies, which can predate the stall.
            if self.enabled and self.messages:
                self._check_gap(now, self.last_send, self.queue_deadline, 'update')
            for data in self.link.replies():
                self._read_device(data, now)
            if self.enabled and self.messages:
                self._check_gap(now, self.last_send, self.queue_deadline, 'feedback')
            if self.phase == 'Monitoring':
                # Queued replies can predate a stall. Never arm on that cook.
                reason = self.blocker() or ('Waiting for device reply' if silence >= TIMEOUT else '')
                self.status = 'Connected / ' + (reason or 'Disarmed')
                if arm and not reason:
                    self._configure(now)
            elif self.phase == 'Configuring' and not self.waiting:
                self.phase = 'Verifying'
                self._request_info(now)
            elif self.phase == 'Enabling' and not self.waiting:
                self.phase = 'Streaming'
                self.feedback_awake = self.awake
                self.report.streaming(now)
                self.refill_time = now
                self.fraction = 0.0
                self.enabled = True
            if self.phase != 'Monitoring':
                self.status = 'Output requested' if self.enabled else self.phase
        if now - self.last_info >= INFO_INTERVAL:
            self._request_info(now)
        if not self.enabled:
            return
        if self.repeat is None:
            self.status = 'Blackout'
        budget = self.free - self.capacity // 3
        if not simulate:
            # Feedback describes the queue just after the preceding burst. Replace
            # roughly one cook's consumption, correcting towards the buffer target.
            # Never grant credit beyond the reported free space. Age only the
            # reserve check, so a queue at the target can still be topped up.
            due = (now - self.refill_time) * self.tuning.dac_rate + self.fraction
            budget = min(self.free, budget + int(due),
                         self._refill_target(self.tuning.dac_rate) + int(due) - (self.capacity - self.free))
            if budget <= 0 and now - self.last_info >= .03:
                self._request_info(now)
        # Credit completed sends within a refill, never the packet being built.
        before = self.samples_sent
        if not simulate:
            deadline = self.queue_deadline if self.messages else now + self.report.window
            origin = self.last_send if before else now
            packet_deadline = deadline
        for place in range(self.burst):
            if budget <= 0:
                break
            # Full packets only, as LaserOS and the earlier sender transmit.
            # A real device then never receives a fragment of a few samples.
            if budget < transport.PACKET_SIZE and not simulate:
                break
            count = min(transport.PACKET_SIZE, budget)
            chunk, completed = self._take(count)
            payload = transport.packet(chunk, self.messages, self.frames)
            # A cook can stall after the entry check, even between packets.
            # Keep the original pump timestamp for the next entry check.
            if not simulate:
                self._check_gap(self.clock(), origin, packet_deadline, 'packet')
            if self._cancel is not None and self._cancel.is_set():
                return
            if self.gap and place >= STEADY_PACKETS:
                # Spin. A sleep hands the interpreter to TouchDesigner, which
                # can keep it for many milliseconds and drain the queue.
                ready = time.perf_counter() + self.gap
                while time.perf_counter() < ready:
                    pass
            self.link.send(transport.DATA, payload)
            self.last_xy = chunk[-1][:4]
            if not simulate:
                self.outstanding[self.messages % 256] = count
                if place >= STEADY_PACKETS:
                    self.late.add(self.messages % 256)
                    self.report.late_packets += 1
                if len(self.outstanding) > 128:
                    key, _ = self.outstanding.popitem(last=False)
                    self.report.skipped += 1
                    self.report.late_skipped += key in self.late
                    self.late.discard(key)
            self.free -= count
            budget -= count
            self.messages += 1
            self.frames += completed
            self.samples_sent += count
            if not simulate and before and not self.empty_report:
                added = (self.samples_sent - before) / self.tuning.dac_rate
                packet_deadline = min(origin + self.report.window, deadline + added)

        if not simulate and self.samples_sent > before:
            # Skipped polls submit nothing and produce no new DATA feedback.
            # Age the same depth across them, keeping the free-space cap above.
            self.refill_time = now
            self.fraction = due - int(due)
            self.last_send = now
            added = (self.samples_sent - before) / self.tuning.dac_rate
            base = deadline if before and not self.empty_report else now
            self.queue_deadline = min(now + self.report.window, base + added)
            self.empty_report = False

    def _take(self, count):
        """Fill a packet across cycles without dropping transitions or padding short paths."""
        # Even a one-frame blackout between worker polls invalidates the
        # remainder of the old drawing. Resume from the last submitted XY.
        if self.repeat is None or self.applied_blackouts != self.blackouts:
            self._discard_pending()
            self.applied_blackouts = self.blackouts
            return [self.last_xy + bytes(6)] * count, 0
        chunk = []
        completed = 0
        while len(chunk) < count:
            if not self.pending:
                self._begin_frame()
            end = min(self.offset + count - len(chunk), len(self.pending))
            chunk.extend(self.pending[self.offset:end])
            self.offset = end
            if self.offset == len(self.pending):
                completed += 1
                self.pending = []
                self.offset = 0
        return chunk, completed

    def _begin_pass(self):
        """Start from whichever end of the route is nearest the beam."""
        here = self.anchor

        def entry(item):
            x, y = struct.unpack_from('<HH', item[0].packed[0])
            return x / 2047.5 - 1, y / 2047.5 - 1

        def gap(item):
            return 0. if here is None else math.dist(entry(item), here)

        chosen = min(self.passes, key=gap)
        cycle, end = chosen
        # An endpoint that moved by no more than one drawn step joins directly.
        if here is None or gap(chosen) > max(planner.SAME_POINT_EPS_NORM, self.steps[0]):
            packed = planner.pack_cycle(list(cycle.packed), here, self.steps[1], self.tuning, continuous=True)
            if here is not None:
                off = self.last_loop.packed[-1][:4] if self.last_loop is not None else planner._pack_blank(*here)[:4]
                packed = (off + bytes(6),) * max(1, self.tuning.postblank_off_samples) + packed
            previous = planner._norm_to_12bit_xy(*here) if here is not None else None
            cycle = scan.Cycle(packed, cycle.rate, cycle.quality, previous, cycle.steps, cycle.load)
        self.started = self.last_loop = cycle
        self.pending = cycle.packed
        self.anchor = end

    def _begin_frame(self):
        if self.passes:
            self._begin_pass()
            return
        if self.last_loop is self.repeat:
            self.started = self.repeat
        elif self.last_loop is not None:
            # Finish the previous lit loop in darkness before any repositioning.
            entry = self._cycle(self.anchor)
            off = self.last_loop.packed[-1][:4] + bytes(6)
            self.started = scan.Cycle((off,) * max(1, self.tuning.postblank_off_samples) + entry.packed,
                                      entry.rate, entry.quality, entry.previous, entry.steps, entry.load)
        elif self.continuous or self.anchor != self.end:
            self.started = self._cycle(self.anchor)
        else:
            self.started = self.repeat
        self.last_loop = self.repeat if self.continuous else None
        self.pending = self.started.packed
        self.anchor = self.end


class _Sender(threading.Thread):
    """One transport owner. No TD operators, callbacks or geometry reads here."""
    PERIOD = .002
    # A host hitch keeps replaying the latest drawing. Only a hung host stops.
    MAX_AGE = 5.0
    PLAN = ('blackouts', 'passes', 'samples', 'steps', 'repeat', 'end', 'continuous', 'tuning', 'session')
    READINGS = ('messages', 'frames', 'samples_sent', 'started', 'info', 'free',
                'capacity', 'last_reply', 'last_feedback', 'status')

    def __init__(self, owner):
        super().__init__(name='LaserController sender', daemon=True)
        self.engine = copy(owner)
        self.engine.burst = BURST_PACKETS
        self.engine.gap = PACKET_GAP
        self.engine.guard = False
        self.quit = threading.Event()
        self.engine._cancel = self.quit
        self.request = ('Stopped', False)
        self.readings = {}
        self.publish(owner)

    def publish(self, owner):
        # Replace the whole snapshot. No backlog of obsolete animation frames.
        plan = {key: getattr(owner, key) for key in self.PLAN}
        self.latest = (owner.clock(), plan)

    def cancel(self, reason, error):
        self.request = reason, error
        self.quit.set()
        self.join()

    def run(self):
        engine = self.engine
        try:
            while not self.quit.is_set():
                stamp, plan = self.latest
                now = engine.clock()
                if now - stamp >= self.MAX_AGE:
                    raise ValueError('Drawing updates stopped')
                engine.__dict__.update(plan)
                engine._pump()
                if engine.link is None:
                    return
                engine._record()
                self.readings = {key: getattr(engine, key) for key in self.READINGS}
                self.quit.wait(max(0., now + self.PERIOD - engine.clock()))
        except Exception as exc:
            engine.stop('Error / ' + str(exc), error=True)
        finally:
            if engine.link is not None:
                reason, error = self.request
                engine.stop(reason, error=error)
