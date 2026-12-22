"""Offline session, monitor-only transport and sustained sender regression tests."""
import time
import unittest
from unittest.mock import Mock, patch

from src.lasercontroller import controller, planner, qualification, transport
from tools.soak_test import Receiver, suite
from tools.timing_probe import probe


MONITOR = controller.Settings('monitor', 'offline.invalid')
DEVICE = controller.Settings('device', 'offline.invalid')
PATH = [planner.Contour([(-.4, 0, .1, 0, 0), (.4, 0, .1, 0, 0)], False)]


class QualificationTests(unittest.TestCase):
    def setUp(self):
        self.rx = Receiver()
        self.open_device = Mock(return_value=self.rx)
        self.c = controller.Controller(lambda: self.rx.now, self.open_device, lambda _: self.rx)

    def rows(self):
        return dict(self.c.report.rows(self.rx.now))

    def test_monitor_has_only_a_command_socket_and_info_is_allowlisted(self):
        with patch.object(transport.socket, 'socket') as factory:
            link = transport.MonitorLink('192.0.2.1')
            factory.assert_called_once()
            sock = factory.return_value
            sock.bind.assert_called_once_with(('', transport.CMD))
            for port, data in [(transport.DATA, b'w'), (transport.CMD, b'w_extra'),
                               (transport.CMD, bytes([transport.OUTPUT, 1])),
                               (transport.CMD, bytes([transport.CLEAR]))]:
                with self.assertRaises(ValueError):
                    link.send(port, data)
            sock.sendto.assert_not_called()
            link.send(transport.CMD, bytes([transport.INFO]))
            sock.sendto.assert_called_once_with(bytes([transport.INFO]), ('192.0.2.1', transport.CMD))
            link.close()

    def test_monitor_no_sop_and_forced_arm_pulses_never_send_output(self):
        self.c.tick([], MONITOR, start=True, connect=True)
        for i in range(300):
            self.rx.advance(.02)
            self.c.tick([] if i < 10 else PATH, MONITOR, start=True)
            self.assertEqual(self.c.phase, 'Monitoring')
        self.assertEqual(self.c.blocker(), 'Monitor only')
        self.open_device.assert_not_called()
        self.c.stop()
        result = self.rows()
        self.assertEqual(result['result'], 'Stopped')
        self.assertEqual(result['mode'], 'monitor')
        self.assertGreater(int(result['info_replies']), 20)
        self.assertEqual(result['packets_sent'], '0')
        self.assertEqual(result['samples_sent'], '0')
        self.assertEqual(result['last_phase'], 'Monitoring')
        self.assertNotIn('offline.invalid', str(result))
        self.assertEqual(self.rx.received, 0)
        self.assertTrue(self.rx.closed)

    def test_switching_modes_needs_a_new_connect(self):
        self.c.tick(PATH, MONITOR, connect=True)
        self.c.tick(PATH, DEVICE, start=True)
        self.c.tick(PATH, DEVICE, start=True)
        self.open_device.assert_not_called()
        self.assertEqual(self.rows()['reason'], 'Mode changed')
        self.assertFalse(self.c.connected)

    def test_monitor_fault_survives_status_reset_and_retains_warning_counts(self):
        self.c.tick([], MONITOR, connect=True)
        self.rx.advance(.21)
        self.c.tick([], MONITOR)
        msg = bytearray(self.rx.pending[0])
        msg[3:6] = bytes([2, 2, 0x37])
        msg[24] = 37
        self.rx.pending = [bytes(msg)]
        self.rx.advance(.02)
        self.c.tick([], MONITOR)
        self.rx.replies = lambda: []
        for _ in range(42):
            self.rx.advance(.05)
            self.c.tick([], MONITOR)
        self.assertFalse(self.c.connected)
        result = self.rows()
        self.assertEqual(result['reason'], 'Reply timeout')
        self.assertEqual(result['result'], 'Fault')
        self.assertEqual(result['device_error_sum'], '3')
        self.assertEqual(result['busy_monitor_reports'], '1')
        self.assertEqual(result['thermal_reports'], '1')
        self.assertEqual(result['peak_temperature_c'], '37')
        self.rx.advance(8)
        self.c.stop('No geometry')
        self.assertEqual(result, self.rows())
        self.rx = Receiver()
        self.c.tick([], MONITOR, connect=True)
        self.assertEqual(self.rows()['result'], 'Running')
        self.assertEqual(self.rows()['device_error_sum'], '0')

    def test_connection_error_is_recorded_without_a_link(self):
        self.c.open_monitor = Mock(side_effect=OSError('port busy'))
        self.c.tick([], MONITOR, connect=True)
        self.assertEqual(self.rows()['result'], 'Fault')
        self.assertIn('port busy', self.rows()['reason'])
        self.assertEqual(self.rows()['info_queries'], '0')

    def test_full_soak_matrix_and_repeated_packet_wrap(self):
        for row in suite(5):
            with self.subTest(row=row):
                self.assertEqual(row['result'], 'PASS', row)
                self.assertGreater(row['packets'], 256*5)
                self.assertLessEqual(row['high'], controller.TARGET_QUEUE+2)
                self.assertGreater(row['low'], 0)

    def test_replay_host_gap_at_35000(self):
        old = probe(1500)
        self.assertEqual(old['underruns'], 1)
        self.assertIn('Stream gap', old['reason'])
        for gap in (.06737, .07015):
            row = probe(gap=gap)
            self.assertEqual(row['underruns'], 0)
            self.assertGreater(row['low'], 0)
            self.assertNotIn('Error', row['reason'])
            self.assertLessEqual(row['high'], 4000)

    def test_repeated_stalls_require_recovery_between_bursts(self):
        self.c.tick(PATH, DEVICE, connect=True)
        self.c.tick(PATH, DEVICE, start=True)
        for _ in range(10):
            for dt in [1/60] * 8 + [.1]:
                self.rx.advance(dt)
                self.c.tick(PATH, DEVICE)
                self.assertFalse(self.c.error)
            self.assertTrue(self.c.enabled)
        self.assertEqual(self.rx.underruns, 0)
        # Another immediate gap exceeds the partial refill even though it
        # would fit in a full queue.
        packets = self.rx.packets
        self.rx.advance(.1)
        self.c.tick(PATH, DEVICE)
        self.assertEqual(self.rx.packets, packets)
        self.assertFalse(self.rx.output)
        self.assertIn('Stream gap', self.rows()['reason'])

    def test_over_target_feedback_does_not_suspend_refills_until_info(self):
        self.c.tick(PATH, DEVICE, connect=True)
        self.c.tick(PATH, DEVICE, start=True)
        for _ in range(8):
            self.rx.advance(.005)
            self.c.tick(PATH, DEVICE)
        # A delayed burst arrives with 10 ms less drain than predicted.
        self.rx.now += .010
        self.c.last_info = self.rx.now  # Isolate DATA feedback from periodic INFO.
        self.c.tick(PATH, DEVICE)
        # Full packets only, so the fill lands within one packet below the old mark.
        self.assertAlmostEqual(self.rx.used, controller.TARGET_QUEUE + 350, delta=transport.PACKET_SIZE)
        self.assertGreater(self.rx.used, controller.TARGET_QUEUE)
        packets = self.rx.packets
        for _ in range(3):
            self.rx.advance(.005)
            self.c.tick(PATH, DEVICE)
        self.assertGreater(self.rx.packets, packets)
        self.assertLessEqual(self.rx.used, controller.TARGET_QUEUE + 2)
        self.assertGreater(self.rx.used, controller.TARGET_QUEUE - transport.PACKET_SIZE - 2)

    def test_receiver_clock_drift_does_not_accumulate(self):
        self.c.tick(PATH, DEVICE, connect=True)
        self.c.tick(PATH, DEVICE, start=True)
        for frame in range(180 * 60):
            # A receiver consuming 500 ppm slower still has a full queue.
            self.rx.advance(.9995 / 60)
            self.rx.now = (frame + 1) / 60
            self.c.tick(PATH, DEVICE)
            self.assertFalse(self.c.error, self.c.status)
        self.assertTrue(self.c.enabled)
        self.assertEqual(self.rx.underruns, 0)
        self.assertGreater(self.rx.used, 2600)

    def test_low_feedback_depth_is_aged_from_send_time(self):
        self.c.tick(PATH, DEVICE, connect=True)
        self.c.tick(PATH, DEVICE, start=True)
        for _ in range(8):
            self.rx.advance(1/60)
            self.c.tick(PATH, DEVICE)
        packets = self.rx.packets
        # Last packet acknowledged only 350 samples (10 ms) at submission.
        self.rx.pending[-1] = self.rx.pending[-1][:2] + (6000-350).to_bytes(2, 'little')
        self.rx.advance(.016)
        self.c.tick(PATH, DEVICE)
        self.assertEqual(self.rx.packets, packets)
        self.assertIn('16.00 ms reached 10.00 ms (feedback)', self.rows()['reason'])
        self.assertFalse(self.rx.output)

    def test_partial_first_fill_has_shorter_deadline(self):
        self.c.tick(PATH, DEVICE, connect=True)
        self.c.tick(PATH, DEVICE, start=True)
        for _ in range(8):
            self.rx.advance(1/60)
            self.c.tick(PATH, DEVICE)
            if self.rx.packets:
                break
        self.assertEqual(self.rx.packets, controller.MAX_PACKETS)
        self.rx.advance(.060)
        self.c.tick(PATH, DEVICE)
        self.assertEqual(self.rx.packets, controller.MAX_PACKETS)
        self.assertIn('Stream gap', self.rows()['reason'])

    def test_worker_keeps_refilling_lit_through_a_stall(self):
        self.c.tick(PATH, DEVICE, connect=True)
        self.c.tick(PATH, DEVICE, start=True)
        for _ in range(8):
            self.rx.advance(.005)
            self.c.tick(PATH, DEVICE)
        worker = controller._Sender(self.c)
        self.rx.advance(.13)  # Longer than the whole queue.
        sent = []
        send = self.rx.send

        def capture(port, data):
            if port == transport.DATA:
                sent.append(any(data[i:i+6] != bytes(6) for i in range(8, len(data), 10)))
            send(port, data)

        polls = []
        def advance(delay):
            polls.append(sent[:])
            sent.clear()
            self.rx.advance(.005)
            worker.publish(self.c)
            if len(polls) == 6:
                worker.quit.set()

        with patch.object(self.rx, 'send', capture), patch.object(worker.quit, 'wait', advance):
            worker.run()
        self.assertEqual(len(polls), 6)
        self.assertEqual(len(polls[0]), controller.BURST_PACKETS)
        self.assertTrue(all(any(poll) for poll in polls))
        self.assertNotEqual(worker.engine.status, 'Blackout')
        self.assertFalse(worker.engine.error)
        self.assertEqual(self.rx.commands.count(bytes([transport.OUTPUT, 1])), 1)

    def test_delayed_polls_keep_the_queue_near_its_target(self):
        self.c.tick(PATH, DEVICE, connect=True)
        self.c.tick(PATH, DEVICE, start=True)
        for _ in range(8):
            self.rx.advance(.005)
            self.c.tick(PATH, DEVICE)
        worker = controller._Sender(self.c)
        depths = []

        def advance(delay):
            worker.publish(self.c)
            self.rx.advance(.010)  # TouchDesigner can hold the thread back.
            depths.append(self.rx.used)
            if len(depths) == 300:
                worker.quit.set()

        with patch.object(worker.quit, 'wait', advance):
            worker.run()
        self.assertGreater(min(depths[30:]), controller.TARGET_QUEUE * .75)
        self.assertEqual(self.rx.underruns, 0)
        self.assertFalse(worker.engine.error)

    def test_late_burst_packets_are_spaced_without_shrinking_the_burst(self):
        self.c.tick(PATH, DEVICE, connect=True)
        self.c.tick(PATH, DEVICE, start=True)
        for _ in range(8):
            self.rx.advance(.005)
            self.c.tick(PATH, DEVICE)
        worker = controller._Sender(self.c)
        self.rx.advance(.06)
        times, send = [], self.rx.send

        def capture(port, data):
            if port == transport.DATA:
                times.append(time.perf_counter())
            send(port, data)

        with patch.object(self.rx, 'send', capture), \
                patch.object(worker.quit, 'wait', lambda delay: worker.quit.set()):
            worker.run()
        self.assertEqual(len(times), controller.BURST_PACKETS)
        gaps = [b - a for a, b in zip(times, times[1:])]
        self.assertGreaterEqual(min(gaps[controller.STEADY_PACKETS - 1:]), controller.PACKET_GAP)

    def test_report_counts_losses_in_a_row(self):
        report = qualification.Report('device', 35000, 0, controller.TARGET_QUEUE)
        for skipped in (0, 1, 4, 0, 2):
            report.feedback(0, skipped)
        self.assertEqual((report.skipped, report.skip_runs, report.longest_skip), (7, 2, 4))

    def test_report_separates_losses_late_in_a_burst(self):
        self.c.tick(PATH, DEVICE, connect=True)
        self.c.tick(PATH, DEVICE, start=True)
        while not self.rx.packets:
            self.rx.advance(.005)
            self.c.tick(PATH, DEVICE)
        # Lose the replies to the second and tenth packets of the first burst.
        data = [r for r in self.rx.pending if r[0] == transport.FREE]
        self.rx.pending = [r for r in self.rx.pending if r not in (data[1], data[9])]
        self.rx.advance(.005)
        self.c.tick(PATH, DEVICE)
        self.assertEqual(self.c.report.skipped, 2)
        self.assertEqual(self.c.report.late_skipped, 1)
        self.assertEqual(self.rows()['late_burst_skipped'], '1')
        self.assertGreaterEqual(int(self.rows()['late_burst_packets']), controller.MAX_PACKETS - 3)

    def test_partial_burst_buys_only_submitted_time(self):
        self.c.tick(PATH, DEVICE, connect=True)
        self.c.tick(PATH, DEVICE, start=True)
        for _ in range(8):
            self.rx.advance(.005)
            self.c.tick(PATH, DEVICE)
        # Model the reported 2384-sample queue at the last send.
        self.rx.used = 2384
        self.rx.pending[-1] = self.rx.pending[-1][:2] + (self.rx.capacity - 2384).to_bytes(2, 'little')
        self.rx.advance(.05873)
        packets = self.rx.packets
        pack = transport.packet

        def delayed(chunk, number, frame=0):
            if number == packets + 3:
                self.rx.advance(.01120)  # 69.93 ms, covered by three packets
            if number == packets + 4:
                self.rx.advance(.009)  # beyond even four packets
            return pack(chunk, number, frame)

        with patch.object(transport, 'packet', delayed):
            self.c.tick(PATH, DEVICE)
        self.assertEqual(self.rx.packets, packets + 4)
        self.assertIn('Stream gap', self.rows()['reason'])
        self.assertFalse(self.rx.output)

    def test_stall_during_packet_build_stops_before_submission(self):
        self.c.tick(PATH, DEVICE, connect=True)
        self.c.tick(PATH, DEVICE, start=True)
        for _ in range(8):
            self.rx.advance(1/60)
            self.c.tick(PATH, DEVICE)
        packets = self.rx.packets
        pack = transport.packet

        def delayed(chunk, number, frame=0):
            self.rx.advance(.12)
            return pack(chunk, number, frame)

        self.rx.advance(1/60)
        with patch.object(transport, 'packet', delayed):
            self.c.tick(PATH, DEVICE)
        self.c.tick(PATH, DEVICE)
        self.assertGreater(packets, 0)
        self.assertEqual(self.rx.packets, packets)
        self.assertTrue(self.rx.closed)
        self.assertFalse(self.rx.output)
        self.assertIn('Stream gap', self.rows()['reason'])
        self.open_device.assert_called_once()

    def test_stall_does_not_resume_on_backlogged_reports(self):
        self.c.tick(PATH, DEVICE, connect=True)
        self.c.tick(PATH, DEVICE, start=True)
        for _ in range(8):
            self.rx.advance(1/60)
            self.c.tick(PATH, DEVICE)
        packets = self.rx.packets
        self.assertTrue(self.rx.pending)
        self.rx.advance(.13)
        self.c.tick(PATH, DEVICE)
        self.c.tick(PATH, DEVICE)
        self.assertEqual(self.rx.packets, packets)
        self.assertFalse(self.rx.output)
        self.assertTrue(self.rx.closed)
        self.assertEqual(self.rows()['ticks_over_target'], '1')
        self.assertIn('Stream gap', self.rows()['reason'])
        self.open_device.assert_called_once()

    def test_lost_feedback_exhausts_credit_and_halts_before_general_timeout(self):
        self.rx.drop_every = 1
        self.c.tick(PATH, DEVICE, connect=True)
        self.c.tick(PATH, DEVICE, start=True)
        for _ in range(80):
            self.rx.advance(1/60)
            self.c.tick(PATH, DEVICE)
        result = self.rows()
        self.assertEqual(result['result'], 'Fault')
        self.assertIn('Stream gap', result['reason'])
        self.assertGreaterEqual(float(result['max_feedback_gap_ms']), 42)
        self.assertLess(float(result['max_feedback_gap_ms']), 500)
        self.assertGreater(int(result['samples_sent']), 0)
        self.assertFalse(self.rx.output)
        self.open_device.assert_called_once()

    def test_report_counts_skipped_replies_and_keeps_last_stop(self):
        self.rx.drop_every = 7
        self.c.tick(PATH, DEVICE, connect=True)
        self.c.tick(PATH, DEVICE, start=True)
        for _ in range(260):
            self.rx.advance(1/60)
            self.c.tick(PATH, DEVICE)
        self.c.tick([], DEVICE)
        self.assertEqual(self.c.status, 'Blackout')
        self.c.stop()
        r = self.rows()
        self.assertEqual(r['reason'], 'Stopped')
        self.assertGreater(int(r['feedback_skipped']), 0)
        self.assertLess(int(r['feedback_accepted']), int(r['packets_sent']))
        self.assertEqual(int(r['samples_sent']), self.rx.received)
        self.assertEqual(int(r['packets_sent']), self.rx.packets)
        self.assertFalse(self.rx.output)

    def test_simulation_is_separate_from_device_measurements(self):
        self.c.tick(PATH, controller.Settings(mode='simulate'), start=True)
        self.c.stop()
        self.assertEqual(self.rows()['mode'], 'simulate')
        self.assertEqual(self.rows()['info_queries'], '—')
        self.assertEqual(self.rows()['feedback_accepted'], '—')
        self.assertEqual(self.rows()['device_error_sum'], '—')
        self.open_device.assert_not_called()
