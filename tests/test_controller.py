import struct
from unittest.mock import patch
import unittest

from src.lasercontroller import controller, planner, transport


PATH = [planner.Contour([(-.4, 0, .1, 0, 0), (.4, 0, .1, 0, 0)], False)]
SIM = controller.Settings(mode='simulate')
DEVICE = controller.Settings(mode='device', address='192.0.2.1')


class FakeLink:
    def __init__(self):
        self.received = []
        self.sent = []
        self.closed = False

    def send(self, port, data):
        self.sent.append((port, data))

    def replies(self):
        result, self.received = self.received, []
        return result

    def close(self):
        self.closed = True


def info(free=6000, maximum=35000, *, current=35000, flags=2, model=10, firmware=(1, 17), serial=b'ABCDEF'):
    msg = bytearray(64)
    msg[:6] = bytes((transport.INFO, 0, 0, *firmware, flags))
    struct.pack_into('<HIIBHHBbB', msg, 8, 4095, current, maximum, 3, free, 6000, 255, -2, 1)
    msg[26:32] = serial
    msg[32:36] = bytes((192, 0, 2, 1))
    msg[37] = model
    name = b'LaserCube 7.5W Ultra Mk2'
    msg[38:38+len(name)] = name
    return bytes(msg)


SETUP_OK = [bytes((code, 0)) for code in (transport.RATE, transport.FEEDBACK, transport.CLEAR)]
OUTPUT_OK = bytes((transport.OUTPUT, 0))
QUERY = (transport.CMD, bytes([transport.INFO]))


class TransportTests(unittest.TestCase):
    def test_info_and_feedback(self):
        d = transport.parse_info(info(4458))
        self.assertEqual((d.free, d.capacity, d.maximum, d.firmware), (4458, 6000, 35000, (1, 17)))
        self.assertEqual((d.model, d.temperature, d.serial, d.address), (10, -2, '41:42:43:44:45:46', '192.0.2.1'))
        self.assertIsNone(d.output)
        self.assertTrue(transport.parse_info(info(firmware=(2, 2), flags=3)).output)
        for n in (0, 1, 127, 255):
            self.assertEqual(transport.parse_feedback(bytes((138, n, 106, 17))), (n, 4458))
        for data in (b'', info()[:38], info(6001), info(current=0), info(serial=bytes(6)), b'junk'):
            self.assertIsNone(transport.parse_info(data))
            self.assertIsNone(transport.parse_feedback(data))

    def test_sockets_only_accept_the_configured_peer_and_port(self):
        with patch.object(transport.socket, 'socket') as factory:
            cmd, data = unittest.mock.Mock(), unittest.mock.Mock()
            factory.side_effect = [cmd, data]
            link = transport.UDPLink(DEVICE.address)
            remote = (DEVICE.address, transport.CMD)
            stream = (DEVICE.address, transport.DATA)
            free = bytes.fromhex('8a 7f 6a 11')
            cmd.recvfrom.side_effect = [(info(), ('192.0.2.8', transport.CMD)), (info(), stream),
                                        (free, remote), (info(), remote), BlockingIOError()]
            data.recvfrom.side_effect = [(info(), stream), (free, stream), BlockingIOError()]
            self.assertEqual(list(link.replies()), [info(), free])
            link.close()

    def test_packet_boundaries_and_wrap(self):
        sample = bytes.fromhex('ff 0f 00 00 00 00 00 00 00 00')
        self.assertEqual(transport.packet([sample], 256), b'\xa9\x00\x00\x00' + sample)
        self.assertEqual(len(transport.packet([sample]*80, 0)), 804)
        for chunk in ([], [sample]*81, [b'bad']):
            with self.assertRaises(ValueError):
                transport.packet(chunk, 0)

    def test_partial_bind_closes_only_owned_sockets(self):
        with patch.object(transport.socket, 'socket') as factory:
            first, second = unittest.mock.Mock(), unittest.mock.Mock()
            factory.side_effect = [first, second]
            second.bind.side_effect = OSError('in use')
            with self.assertRaises(OSError):
                transport.UDPLink(DEVICE.address)
            first.close.assert_called_once()
            second.close.assert_called_once()

    def test_bad_addresses(self):
        for address in ('', 'localhost', '127.0.0.1', '255.255.255.255', '0.0.0.0'):
            with self.assertRaises(ValueError):
                transport.UDPLink(address)


class ControllerTests(unittest.TestCase):
    def setUp(self):
        self.now = 0.0
        self.link = FakeLink()
        self.open = unittest.mock.Mock(return_value=self.link)
        self.c = controller.Controller(lambda: self.now, self.open)

    def monitor(self, reply=None, paths=PATH):
        self.link.received = [info() if reply is None else reply]
        self.c.tick(paths, DEVICE, connect=True)
        self.assertEqual(self.c.phase, 'Monitoring')
        self.assertTrue(self.c.connected)
        self.assertFalse(self.c.enabled)

    def reply(self, *data):
        self.link.received = list(data)
        self.c.tick(PATH, DEVICE)

    def start(self, *, until='Streaming'):
        self.monitor()
        self.c.tick(PATH, DEVICE, start=True)
        self.assertEqual(self.c.phase, 'Configuring')
        if until == 'Configuring':
            return
        self.reply(*SETUP_OK)
        self.assertEqual(self.c.phase, 'Verifying')
        self.assertEqual(self.link.sent[-1], QUERY)
        if until == 'Verifying':
            return
        self.reply(info())
        self.assertEqual(self.c.phase, 'Enabling')
        self.assertFalse(any(port == transport.DATA for port, _ in self.link.sent))
        if until == 'Enabling':
            return
        self.reply(OUTPUT_OK)
        self.assertTrue(self.c.enabled)
        self.assertEqual(self.c.phase, 'Streaming')

    def test_live_device_metrics_distinguish_rate_queue_and_feedback(self):
        self.assertEqual(self.c.device_metrics(), {})
        self.monitor(info(free=4500, current=17500))
        self.assertEqual(self.c.device_metrics(), dict(ratepct=50, bufferpct=25, feedbackms=-1))
        self.c.last_feedback = .01
        self.now = .03
        self.assertAlmostEqual(self.c.device_metrics()['feedbackms'], 20)
        self.c.stop()
        self.assertEqual(self.c.device_metrics(), {})
        self.c.tick(PATH, SIM, start=True)
        self.assertEqual(self.c.device_metrics(), {})

    def test_device_mode_is_disarmed_until_separate_pulses(self):
        self.c.tick(PATH, DEVICE)
        self.c.tick(PATH, DEVICE, start=True)
        self.open.assert_not_called()
        self.c.tick(PATH, DEVICE, connect=True, start=True)
        self.assertEqual(self.link.sent, [QUERY])
        self.reply(b'junk', bytes.fromhex('8a 00 01 00'))
        self.link.received = [info()]
        self.c.tick(PATH, DEVICE, start=True)
        self.assertEqual(self.c.phase, 'Monitoring')
        self.now = .22
        self.reply()
        self.c.stop()
        self.assertEqual(self.link.sent, [QUERY, QUERY])

    def test_monitor_with_no_input_and_telemetry_reset(self):
        self.monitor(paths=[])
        data = dict(zip((key for key, _ in controller.DEVICE_FIELDS), self.c.device_values(), strict=True))
        self.assertEqual(data['Blocker'], 'Supply valid geometry')
        self.assertEqual(data['Battery'], 'Charging')
        self.assertEqual(data['Outputflag'], 'Unknown')
        self.assertEqual(data['Firmware'], '1.17')
        self.assertEqual(data['Temperature'], '-2')
        self.assertEqual(data['Network'], 'WiFi server')
        self.c.stop()
        self.assertEqual(self.link.sent, [QUERY])
        self.assertFalse(self.c.connected)
        self.assertEqual(set(self.c.device_values()[1:]), {'—'})

    def test_blockers_are_read_only(self):
        for reply in (info(maximum=10000, current=10000), info(flags=0), info(flags=6),
                      info(flags=10), info(model=9), info(2300), info(firmware=(2, 2), flags=3)):
            with self.subTest(reply=reply):
                self.monitor(reply)
                self.c.tick(PATH, DEVICE, start=True)
                self.assertTrue(self.c.blocker())
                self.c.stop()
                self.assertEqual(self.link.sent, [QUERY])
                self.link.sent.clear()

    def test_truncated_info_cannot_authorize_output(self):
        self.link.received = [info()[:38]]
        self.c.tick(PATH, DEVICE, connect=True)
        self.assertTrue(self.c.error)
        self.assertTrue(self.link.closed)
        self.assertEqual(self.link.sent, [QUERY])

    def test_setup_failure_and_no_automatic_retry(self):
        self.start(until='Configuring')
        self.reply(SETUP_OK[0], SETUP_OK[1], bytes((transport.CLEAR, 1)))
        self.assertTrue(self.link.closed)
        self.assertIn('rejected', self.c.status)
        self.reply(info())
        self.open.assert_called_once()
        self.assertFalse(any(msg[0] in (transport.OUTPUT, transport.SAMPLES) for _, msg in self.link.sent))

    def test_setup_requires_all_acks_even_with_live_info(self):
        self.start(until='Configuring')
        self.now = .3
        self.reply(info(), SETUP_OK[0], SETUP_OK[1])
        self.assertEqual(self.c.phase, 'Configuring')
        self.now = .51
        self.reply(SETUP_OK[2])
        self.assertTrue(self.link.closed)
        self.assertIn('setup timeout', self.c.status)

    def test_reported_rate_must_match_before_output(self):
        self.start(until='Verifying')
        self.reply(info(current=20000))
        self.assertTrue(self.c.error)
        self.assertFalse(any(msg[0] in (transport.OUTPUT, transport.SAMPLES) for _, msg in self.link.sent))

    def test_stop_while_waiting_for_output_ack(self):
        self.start(until='Enabling')
        self.c.stop()
        self.assertEqual(self.link.sent[-2:], [(transport.CMD, bytes((128, 0))), (transport.CMD, bytes([141]))])

    def test_disarm_on_identity_change_or_thermal_fault(self):
        for reply in (info(serial=b'OTHER!'), info(flags=10), info(flags=0), info(current=20000)):
            self.start()
            self.reply(reply)
            self.assertFalse(self.c.enabled)
            self.assertTrue(self.c.error)
            self.assertTrue(self.link.closed)
            self.assertFalse(self.c.outstanding)
            self.link.sent.clear()

    def test_nonzero_feedback_echo_accepts_once_and_debits_later_packets(self):
        self.start()
        count = self.c.messages
        n = count - 2
        in_flight = self.c.outstanding[n+1]
        self.reply(struct.pack('<BBH', transport.FREE, n, 2000+in_flight))
        self.assertEqual(self.c.free, 2000)
        self.reply(struct.pack('<BBH', transport.FREE, n, 6000))
        self.assertEqual(self.c.messages, count)

    def test_stream_needs_fresh_data_feedback_even_if_info_arrives(self):
        self.start()
        self.now = .03
        self.reply(info(4500))
        self.now = .51
        self.reply(struct.pack('<BBH', transport.FREE, self.c.messages-1, 6000))
        self.assertIn('Data feedback timeout', self.c.status)
        self.assertFalse(self.c.connected)
        self.assertTrue(self.link.closed)

    def test_feedback_wrap_and_current_firmware(self):
        modern = info(firmware=(2, 2))
        self.monitor(modern)
        self.c.tick(PATH, DEVICE, start=True)
        self.reply(*SETUP_OK)
        self.reply(modern)
        self.reply(OUTPUT_OK)
        for frame in range(29):
            self.now += .017
            # Acknowledge the actual post-burst depth, including startup.
            self.reply(struct.pack('<BBH', transport.FREE, (self.c.messages-1) % 256, 4080 if frame == 0 else 3300))
            self.assertEqual(self.c.last_feedback, self.now)
        self.assertGreater(self.c.messages, 256)
        self.reply(info(4500, firmware=(2, 2), flags=0x23))
        self.assertTrue(self.c.enabled)
        readings = dict(zip((key for key, _ in controller.DEVICE_FIELDS), self.c.device_values(), strict=True))
        self.assertEqual((readings['Outputflag'], readings['Packeterrors']), ('On', '2'))
        self.reply(modern)
        self.assertFalse(self.c.enabled)
        self.assertIn('output disabled', self.c.status)

    def test_blackout_discards_partial_drawing_and_resumes_with_blank_travel(self):
        self.start()
        xy = self.c.last_xy
        self.link.sent.clear()
        self.c.tick([], DEVICE)
        self.assertEqual(self.c.status, 'Blackout')
        self.assertTrue(self.c.enabled)
        self.assertFalse(self.c.pending)
        packets = [msg[4:] for port, msg in self.link.sent if port == transport.DATA]
        self.assertTrue(packets)
        for packet in packets:
            self.assertEqual(packet, (xy + bytes(6)) * (len(packet)//10))
        self.now += .01
        self.link.sent.clear()
        self.c.tick(PATH, DEVICE)
        self.assertTrue(self.c.enabled)
        data = b''.join(msg[4:] for port, msg in self.link.sent if port == transport.DATA)
        first_x, first_y, r, g, b = struct.unpack_from('<HHHHH', data)
        x, y = struct.unpack('<HH', xy)
        self.assertLessEqual(abs(x-first_x) + abs(y-first_y), 205)
        self.assertEqual((r, g, b), (0, 0, 0))
        self.assertTrue(any(data[i+4:i+10] != bytes(6) for i in range(0, len(data), 10)))
        self.open.assert_called_once()

    def test_dark_input_can_neither_arm_nor_hide_a_fault(self):
        self.monitor(paths=[])
        self.c.tick([], DEVICE, start=True)
        self.assertEqual(self.c.phase, 'Monitoring')
        self.assertFalse(self.c.enabled)
        self.c.stop()
        self.setUp()
        self.start()
        dark = [planner.Contour([(0,0,0,0,0), (1,1,0,0,0)], False)]
        self.c.tick(dark, DEVICE)
        self.assertTrue(self.c.enabled)
        self.assertFalse(self.c.pending)
        self.link.received = [info(4000, flags=6)]
        self.c.tick(dark, DEVICE)
        self.assertTrue(self.link.closed)
        self.assertIn('temperature', self.c.status)

    def test_timeout_rejects_even_backlogged_feedback_after_a_stall(self):
        self.start()
        self.now += .51
        self.link.received = [info()]
        self.c.tick(PATH, DEVICE)
        self.assertTrue(self.link.closed)
        self.assertEqual(self.c.status, 'Reply timeout')
        self.assertTrue(self.c.error)
        self.c.tick(PATH, DEVICE)
        self.open.assert_called_once()

    def test_idle_connection_rides_out_a_short_stall(self):
        self.monitor()
        self.now += 1.9
        self.link.received = [info()]
        self.link.sent.clear()
        self.c.tick(PATH, DEVICE, start=True)
        self.assertEqual(self.c.phase, 'Monitoring')
        self.assertEqual(self.c.status, 'Connected / Waiting for device reply')
        self.assertFalse(self.link.closed)
        self.assertEqual([m for _, m in self.link.sent], [bytes([transport.INFO])])
        self.now += .01
        self.link.received = [info()]
        self.c.tick(PATH, DEVICE, start=True)
        self.assertEqual(self.c.phase, 'Configuring')
        self.now += .51
        self.c.tick(PATH, DEVICE)
        self.assertTrue(self.link.closed)
        self.assertEqual(self.c.status, 'Reply timeout')

    def test_idle_connection_stops_after_two_seconds(self):
        self.monitor()
        self.now += 5  # One long freeze. The reply waited in the socket.
        self.link.received = [info()]
        self.c.tick(PATH, DEVICE)
        self.assertFalse(self.link.closed)
        started = self.now
        while not self.link.closed and self.now - started < 3:
            self.now += .05
            self.c.tick(PATH, DEVICE)
        self.assertTrue(self.link.closed)
        self.assertAlmostEqual(self.now - started, 2, delta=.06)
        self.assertEqual(self.c.status, 'Reply timeout')

    def test_defaults_and_live_overlap(self):
        self.assertEqual(controller.Settings().address, '192.168.1.1')
        self.assertEqual(controller.Settings().mode, 'preview')
        self.assertEqual(planner.Tuning().red_off_advance, 2)
        self.start()
        paths = [planner.Contour([(x, y, .1, .1, .1) for x, y in
                                  ((-.4, 0), (.4, 0), (0, .4))], True)]
        self.c.tick(paths, DEVICE)
        old = self.c.repeat
        self.c.tick(paths, controller.Settings('device', DEVICE.address,
                                               planner.Tuning(closed_loop_seam_overlap=1)))
        self.assertTrue(self.c.enabled)
        self.assertTrue(all(old.lit))
        self.assertGreater(self.c.repeat.blank_travel, 0)
        self.assertNotEqual(old.packed, self.c.repeat.packed)
        self.assertEqual(self.c.tuning.red_off_advance, 2)

    def test_red_delta_updates_live_at_next_cycle_only(self):
        self.start()
        for _ in range(2):  # Finish the packet-limited initial fill.
            self.c.tick(PATH, DEVICE)
        self.c._begin_frame()
        pending = self.c.pending
        adjusted = controller.Settings('device', DEVICE.address, planner.Tuning(red_off_advance=3))
        self.c.tick(PATH, adjusted)
        self.assertTrue(self.c.enabled)
        self.assertIs(self.c.pending, pending)
        self.assertNotEqual(self.c.repeat.packed, pending)
        self.c._take(len(pending) - self.c.offset)
        self.assertEqual(self.c._take(len(self.c.repeat.packed))[0], list(self.c.repeat.packed))
        self.c.tick(PATH, controller.Settings('device', DEVICE.address, planner.Tuning(lit_step_norm=.02)))
        self.assertTrue(self.c.enabled)

    def test_sampling_drag_keeps_link_and_pending_drawing(self):
        self.start()
        for _ in range(2):  # Finish the packet-limited initial fill.
            self.c.tick(PATH, DEVICE)
        self.c._begin_frame()
        pending = self.c.pending
        for i in range(25):
            tuning = planner.Tuning(lit_step_norm=.01+i*.001, quality=30+i,
                                    max_corner_hold=1+i%8, optimize_order=bool(i%2))
            self.c.tick(PATH, controller.Settings('device', DEVICE.address, tuning))
            self.assertIs(self.c.link, self.link)
            self.assertTrue(self.c.enabled)
            self.assertIs(self.c.pending, pending)
        self.c._take(len(pending)-self.c.offset)
        self.c._take(1)
        self.assertIs(self.c.started, self.c.repeat)
        self.assertEqual(self.c.started.quality, 54)
        self.c.tick(PATH, controller.Settings('device', DEVICE.address, planner.Tuning(dac_rate=30000)))
        self.assertTrue(self.link.closed)
        self.assertEqual(self.c.reason, 'Sample rate changed')

    def test_settings_change_stops(self):
        self.start()
        self.c.tick(PATH, SIM)
        self.assertIsNone(self.c.link)
        self.assertTrue(self.link.closed)

    def test_simulation_no_network(self):
        with patch.object(transport.socket, 'socket', side_effect=AssertionError('unexpected UDP')):
            self.c.tick(PATH, SIM, start=True)
            for _ in range(90):
                self.now += 1/60
                self.c.tick(PATH, SIM)
            self.assertEqual(self.c.status, 'Simulating')
            self.assertGreater(self.c.frames, 100)
            self.assertTrue(0 < self.c.link.used <= 4000)
            self.c.stop()
            self.c.stop()
        self.open.assert_not_called()

    def test_frame_boundaries_blank_and_packet_budget(self):
        self.start()
        packets = [msg for port,msg in self.link.sent if port == transport.DATA]
        self.assertLessEqual(len(packets), controller.MAX_PACKETS)
        self.assertEqual(packets[0][8:14], bytes(6))
        # Byte 3 rolls with completed drawings, as LaserOS and the earlier sender do.
        self.assertEqual(packets[0][3], 0)
        self.assertEqual(sorted(msg[3] for msg in packets), [msg[3] for msg in packets])
        self.assertTrue(all(len(msg) == 804 for msg in packets))
        self.assertEqual([msg[2] for msg in packets], list(range(len(packets))))
        first = self.c._cycle(None).packed
        self.assertEqual(first[-1][-6:], bytes(6))
        payload = b''.join(p[4:] for p in packets)
        expected = b''.join(first + self.c.repeat.packed * self.c.frames)
        self.assertEqual(payload, expected[:len(payload)])
        self.assertEqual(len(payload), min(controller.TARGET_QUEUE, controller.MAX_PACKETS * transport.PACKET_SIZE) * 10)
        self.assertTrue(all(len(msg) <= 804 for msg in packets))

    def test_send_error_disarms(self):
        self.start()
        self.now += 1/60
        self.link.send = unittest.mock.Mock(side_effect=OSError('send failed'))
        self.link.received = [struct.pack('<BBH', transport.FREE, self.c.messages-1, 4500)]
        self.c.tick(PATH, DEVICE)
        self.assertTrue(self.link.closed)
        self.assertIsNone(self.c.link)
        self.assertIn('stop command failed', self.c.status)

    def test_buffer_reserve(self):
        self.start()
        self.link.sent.clear()
        self.c.capacity = 1500  # With a small ring, only 20 slots are available above the reserve.
        self.c.refill_time = self.now = self.now + .02  # No drain credited since the report.
        self.reply(struct.pack('<BBH', transport.FREE, self.c.messages-1, 520))
        packets = [msg for port,msg in self.link.sent if port == transport.DATA]
        # Less than one full packet of credit: wait instead of sending a fragment.
        self.assertEqual(packets, [])
        self.assertEqual(self.c.free, 520)

    def test_buffer_reserve_credits_drain_since_last_send(self):
        self.start()
        self.link.sent.clear()
        self.c.capacity = 1500
        self.now += .02  # 700 samples played since the report; never exceed reported free.
        self.reply(struct.pack('<BBH', transport.FREE, self.c.messages-1, 520))
        packets = [msg for port,msg in self.link.sent if port == transport.DATA]
        # Six full packets fit in the reported free space. The remainder waits.
        self.assertEqual([len(msg) for msg in packets], [804] * 6)
        self.assertEqual(self.c.free, 40)

    def test_blackout_cancels_incomplete_arming(self):
        for phase in ('Configuring', 'Verifying', 'Enabling'):
            with self.subTest(phase=phase):
                self.setUp()
                self.start(until=phase)
                self.c.tick([], DEVICE)
                self.assertTrue(self.link.closed)
                self.c.tick(PATH, DEVICE)
                self.assertFalse(self.c.enabled)

    def test_empty_queue_is_counted_without_restarting(self):
        self.start()
        for mode in ('info', 'feedback'):
            self.link.sent.clear()
            self.now += .01
            number = (self.c.messages - 1) % 256
            self.reply(info() if mode == 'info' else struct.pack('<BBH', transport.FREE, number, 6000))
            self.assertTrue(self.c.enabled, self.c.status)
            self.assertFalse(self.c.error)
            self.assertTrue(self.link.sent)
            self.assertTrue(all(port == transport.DATA for port, _ in self.link.sent))
            self.assertEqual(self.link.sent[0][1][2], (number + 1) % 256)
            sent = sum((len(msg)-4)//10 for _, msg in self.link.sent)
            self.assertAlmostEqual(self.c.queue_deadline, self.now + sent/35000)
        self.assertEqual(self.c.report.empty, 2)
        self.open.assert_called_once()
        self.now += .1
        self.reply(info())
        self.assertIn('Stream gap', self.c.status)
        self.assertTrue(self.link.closed)

    def test_empty_queue_cannot_override_interlock(self):
        self.start()
        self.reply(info(flags=0))
        self.assertTrue(self.link.closed)
        self.assertIn('Interlock', self.c.status)
