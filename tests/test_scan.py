import struct
import unittest

from src.lasercontroller import controller, planner, scan, transport


def sample(x, y, red=1):
    return struct.pack('<HHHHH', x, y, red, 0, 0)


def path(x):
    return [planner.Contour([(x, .4, 0, .5, 0), (-x, -.3, .02, 0, 0)], False)]


class ScanTests(unittest.TestCase):
    def test_standalone_reuses_plan_and_matches_controller(self):
        viewer = scan.Plan()
        sender = controller.Controller()
        for size, rate in ((.6, 35000), (.4, 35000), (.4, 18000)):
            tuning = planner.Tuning(dac_rate=rate)
            viewer.update(path(size), tuning)
            sender.tick(path(size), controller.Settings(tuning=tuning))
            snapshot = viewer.repeat
            self.assertEqual(snapshot.packed, sender.repeat.packed)
            self.assertEqual(snapshot.hz, sender.repeat.hz)
            viewer.update(path(size), tuning)
            self.assertIs(snapshot, viewer.repeat)
        self.assertEqual(viewer.status, 'Preview')
        self.assertFalse(hasattr(viewer, 'link'))
        viewer.update([], tuning)
        self.assertIsNone(viewer.repeat)
        self.assertEqual(viewer.status, 'No geometry')

    def test_standalone_metrics_include_blank_travel_and_reset(self):
        cycle = scan.Cycle((sample(0,0,0), sample(0,0), sample(0,0), sample(1,1,0)),
                           32000, 30, None)
        self.assertEqual(scan.metrics(cycle), {
            'samples': 4, 'lit': 2, 'blank': 2, 'blankpct': 50, 'refreshhz': 8000,
            'runs': 1, 'holds': 1, 'peak': 2,
             'qualitypct': 30, 'loadpct': 0, 'litstep': 0, 'blankstep': 0,
            'ratepct': 0, 'bufferpct': 0, 'feedbackms': 0,
            'planms': 0, 'renderms': 0, 'valid': 1, 'connected': 0, 'simulated': 0, 'error': 0,
        })
        self.assertEqual(scan.metrics(None), dict.fromkeys(scan.metrics(cycle), 0))

    def test_lit_runs_holds_density_and_rate(self):
        values = (sample(0,0,0), sample(0,0), sample(0,0), sample(63,63),
                  sample(64,64,0), sample(64,64), sample(4095,4095), sample(4095,4095,0))
        cycle = scan.Cycle(values, 32000, 30, None)
        self.assertEqual(cycle.runs, ((1,4), (5,7)))
        self.assertEqual(cycle.visible, 5)
        self.assertEqual(cycle.holds, 1)
        self.assertEqual(cycle.density, (0,3,3,3,0,1,1,0))
        self.assertEqual(cycle.hz, 4000)
        self.assertEqual(cycle.points[-1], (4095,4095,0,0,0))

    def test_density_keeps_all_cells_and_blank_sentinel_separate(self):
        cells = tuple(sample(x*64, y*64) for x in range(64) for y in range(64))
        cycle = scan.Cycle(cells + (sample(4095, 4095), sample(4095, 4095, 0)), 35000, 30, None)
        self.assertEqual(cycle.density, (1,)*4095 + (2, 2, 0))

    def test_scrubbing_counts_blank_samples_and_wraps(self):
        cycle = scan.Cycle((sample(0,0), sample(1,1,0), sample(2,2)), 35000, 0, None)
        self.assertEqual(cycle.cursor('inspect', 2, 0, 4), 1)
        self.assertEqual(cycle.cursor('inspect', 200, 0, 4), 2)
        self.assertEqual(cycle.cursor('sweep', 1, 2, 4), 1)
        self.assertEqual(cycle.cursor('sweep', 1, 4, 4), 0)
        self.assertIsNone(cycle.cursor('full', 1, 0, 4))

    def test_estimate_includes_first_and_last_blanks_and_full_return(self):
        c = controller.Controller()
        c.tick(path(.9), controller.Settings())
        t = c.tuning
        cycle = c.repeat
        self.assertIsNone(c.started)
        self.assertGreater(len(cycle.packed), len(c.samples) + t.preblank_on_samples + t.postblank_off_samples)
        self.assertEqual(cycle.previous, cycle.points[-1][:2])
        self.assertFalse(cycle.lit[0] or cycle.lit[-1])
        self.assertLess(cycle.hz, t.dac_rate / len(c.samples))

    def test_preview_matches_complete_packets_including_first_cycle(self):
        c = controller.Controller()
        config = controller.Settings(mode='simulate')
        c.tick(path(.7), config)
        c._start(config)
        packets = []
        send = c.link.send

        def capture(port, data):
            if port == transport.DATA:
                packets.append(data)
            send(port, data)

        c.link.send = capture
        c.tick(path(.7), config)
        self.assertGreater(c.frames, 1)
        payload = b''.join(p[4:] for p in packets)
        expected = b''.join(c._cycle(None).packed + c.repeat.packed * c.frames)
        self.assertEqual(payload, expected[:len(payload)])
        self.assertEqual(len(payload), c.samples_sent*10)
        self.assertIs(c.started, c.repeat)

    def test_unfinished_drawing_keeps_its_own_snapshot(self):
        c = controller.Controller(clock=lambda: 0)
        settings = controller.Settings(mode='simulate')
        c._start(settings)
        c.link.used = 3980  # Only 20 samples fit before the buffer reserve.
        c.tick(path(.8), settings)
        started = c.started
        self.assertTrue(c.pending)
        c.link.used = 4000
        c.tick(path(.2), settings)
        self.assertIsNot(c.repeat, started)
        self.assertIs(c.started, started)
        self.assertIs(c.pending, started.packed)
        c.tick([], settings)
        self.assertIsNone(c.started)
        self.assertIsNone(c.repeat)

    def test_animation_finishes_partial_cycle_then_bridges_to_latest_geometry(self):
        c = controller.Controller(clock=lambda: 0)
        settings = controller.Settings(mode='simulate')
        c._start(settings)
        link = c.link
        payload = bytearray()
        send = link.send

        def capture(port, data):
            if port == transport.DATA:
                payload.extend(data[4:])
            send(port, data)

        link.send = capture
        link.used = 3980
        c.tick(path(.8), settings)
        old, end = c.started, c.end
        self.assertEqual(len(payload), 200)
        link.used = 4000
        c.tick(path(.4), settings)  # Still blocked, superseded by the next update.
        link.used = 0
        c.tick(path(.2), settings)
        bridge = c._cycle(end)
        self.assertGreater(c.frames, 2)
        expected = b''.join(old.packed + bridge.packed + c.repeat.packed*(c.frames-1))
        self.assertEqual(payload, expected[:len(payload)])
        self.assertEqual(c.samples_sent*10, len(payload))
