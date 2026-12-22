"""Wall-clock tests with all network access disabled."""
import ctypes
import os
import time
import unittest
from unittest.mock import patch

from src.lasercontroller import controller, geometry, transport
from tests.shapes import circles
from tools.soak_receiver import RealtimeReceiver


def freeze(seconds):
    """Hold the interpreter like a long cook, so no Python thread can run."""
    hold = ctypes.PyDLL(None).usleep
    end = time.monotonic() + seconds
    while (left := end - time.monotonic()) > 0:
        hold(int(min(left, .5) * 1e6))


class SenderTests(unittest.TestCase):
    def setUp(self):
        guard = patch.object(transport.socket, 'socket', side_effect=AssertionError('network'))
        guard.start()
        self.addCleanup(guard.stop)
        self.rx = RealtimeReceiver()
        self.c = controller.Controller(open_device=lambda _: self.rx, background=True)
        self.addCleanup(self.c.stop)
        self.settings = controller.Settings('device', 'offline.invalid')
        self.paths = geometry.contours(circles(0), geometry.Transform())
        self.c.tick(self.paths, self.settings, connect=True)
        self.c.tick(self.paths, self.settings, start=True)
        for _ in range(4):
            self.c.tick(self.paths, self.settings)
        self.assertIsNotNone(self.c._worker, self.c.status)
        self.assertEqual(self.c._worker.engine.burst, controller.BURST_PACKETS)

    def test_eight_fps(self):
        time.sleep(.04)
        initial = self.rx.received
        start = time.monotonic()
        for i in range(1, 9):
            time.sleep(max(0, start + i/8 - time.monotonic()))
            paths = geometry.contours(circles(i*.05), geometry.Transform())
            self.c.tick(paths, self.settings)
            self.assertTrue(self.c.enabled, self.c.status)
        rate = (self.rx.received-initial)/(time.monotonic()-start)
        self.assertAlmostEqual(rate, 35000, delta=350)
        self.assertEqual(self.rx.underruns, 0)
        self.assertGreater(self.c.frames, 20)
        self.c.stop()
        self.assertTrue(self.rx.closed)
        self.assertFalse(self.rx.output)

    def test_host_hitch_keeps_replaying_the_latest_drawing(self):
        time.sleep(.6)  # Well past the queue depth, with no fresh publication.
        worker = self.c._worker
        self.assertTrue(worker.is_alive())
        self.assertFalse(self.rx.closed)
        self.assertTrue(self.rx.output)
        self.c.tick(self.paths, self.settings)
        self.assertTrue(self.c.enabled, self.c.status)
        self.assertIsNotNone(self.c.started)
        self.assertEqual(self.rx.underruns, 0)

    def test_stale_geometry_stops_without_another_tick(self):
        self.c._worker.MAX_AGE = .25
        self.c._worker.join(.6)
        self.assertTrue(self.rx.closed)
        self.assertFalse(self.rx.output)
        self.c.tick(self.paths, self.settings)
        self.assertIn('Drawing updates stopped', self.c.status)
        self.assertIsNone(self.c.link)

    def test_live_empty_frames_preserve_sender(self):
        self.c.tick([], self.settings)
        time.sleep(.03)
        self.c.tick([], self.settings)
        self.assertFalse(self.rx.closed)
        self.assertTrue(self.c.enabled)
        self.assertIsNone(self.c.started)
        self.assertEqual(self.c.status, 'Blackout')
        self.c.tick(self.paths, self.settings)
        time.sleep(.03)
        self.c.tick(self.paths, self.settings)
        self.assertIsNotNone(self.c.started)
        self.assertEqual(self.rx.underruns, 0)

    @unittest.skipUnless(os.name == 'posix', 'uses usleep')
    def test_frozen_interpreter_resumes_without_rearming(self):
        for seconds in (.6, 1.1):
            freeze(seconds)
            received = self.rx.received
            for _ in range(10):
                time.sleep(.016)
                self.c.tick(self.paths, self.settings)
            self.assertTrue(self.c.enabled, self.c.status)
            self.assertTrue(self.rx.output)
            self.assertGreater(self.rx.received, received)

    def test_silent_device_still_stops_promptly(self):
        for freezes in (0, 2):
            with self.subTest(freezes=freezes):
                if freezes:
                    self.setUp()
                self.rx.replies = lambda: []
                started = time.monotonic()
                while self.c.enabled and time.monotonic() - started < 2:
                    if freezes:
                        freezes -= 1
                        time.sleep(.2)
                    time.sleep(.016)
                    self.c.tick(self.paths, self.settings)
                self.assertFalse(self.c.enabled)
                self.assertLess(time.monotonic() - started, 1)
                self.assertTrue(self.rx.closed)
                self.assertFalse(self.rx.output)

    @unittest.skipUnless(os.name == 'posix', 'uses usleep')
    def test_freeze_past_the_drawing_age_limit_still_stops(self):
        self.c._worker.MAX_AGE = .5
        freeze(.7)
        time.sleep(.05)
        self.c.tick(self.paths, self.settings)
        self.assertFalse(self.c.enabled)
        self.assertFalse(self.rx.output)
        self.assertIn('Drawing updates stopped', self.c.status)
