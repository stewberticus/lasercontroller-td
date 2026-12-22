"""Exercise the embedded DAT against local objects without opening sockets."""
import unittest
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

from src.lasercontroller import checks, controller, geometry, planner, scan
from tools import build_tox
from tools.soak_receiver import Receiver


class Table(list):
    def appendRow(self, row):
        self.append(row)


class LiveRuntimeTests(unittest.TestCase):
    def setUp(self):
        modules = {m.__name__.split('.')[-1]: NS(module=m)
                   for m in (checks, controller, geometry, planner, scan)}
        self.table = Table()
        self.owner = NS(inputs=[1], bypass=False, allowCooking=True, time=NS(play=True),
                        op=lambda name: self.table if name == 'session_report' else modules[name],
                        par=NS(Version=Mock(), Mode=Mock(), Rate=Mock(), Laserip=Mock()))
        self.owner.par.Mode.eval.return_value = 'monitor'
        self.owner.par.Rate.eval.return_value = 35000
        self.owner.par.Laserip.eval.return_value = 'offline.invalid'
        self.rt = dict(me=NS(parent=lambda: self.owner))
        exec(build_tox.embedded('runtime'), self.rt)
        self.rx = Receiver()
        self.engine = self.rt['engine']
        self.engine.open_monitor = lambda address: self.rx
        self.engine.clock = lambda: self.rx.now
        self.rt['_publish_display'] = Mock()
        self.addCleanup(self.engine.stop)

    def test_monitor_ignores_sop_and_drawing_controls(self):
        self.rt['tick'](self.owner, connect=True)
        self.rt['tick'](self.owner, start=True)
        self.assertTrue(self.engine.connected)
        self.assertEqual(self.engine.phase, 'Monitoring')
        self.assertFalse(self.rx.output)
        self.assertEqual(self.rx.received, 0)

    def test_dark_hold_sliders_keep_lagging_light_off_the_return_path(self):
        values = dict(Mode='preview', Rate=35000, Laserip='offline.invalid', Scale=1, Intensity=1,
                      Rotate=0, Offsetx=0, Offsety=0, Pointcolor=False, Autostep=False, Quality=70,
                      Litstep=.0116, Blankstep=.0164, Dedup=True, Cornerhold=4, Overlap=0, Simplify=True,
                      Tolerance=.003, Redadvance=0, Optimizeorder=True, Darkbefore=16, Darkafter=12,
                      Retrace=False)
        self.owner.par = NS(**{k: NS(eval=lambda v=v: v) for k, v in values.items()})
        lookup = self.owner.op
        sop = NS(numPrims=1, numVertices=3, errors=lambda: '')
        self.owner.op = lambda name: sop if name == 'in1' else lookup(name)
        bend = [planner.Contour([(-.5, 0, 1, 1, 1), (0, .6, 1, 1, 1), (.5, 0, 1, 1, 1)], False)]
        self.rt['_cache'].read = lambda *args: bend
        self.rt['_display'] = Mock()
        self.rt['tick'](self.owner)
        tuning = self.engine.tuning
        self.assertEqual((tuning.preblank_on_samples, tuning.postblank_off_samples), (16, 12))
        # The straight return runs along y = 0, away from the bend except at its ends.
        cycle = self.engine.repeat
        points, lit, n = cycle.points, cycle.lit, len(cycle.packed)
        ends = [points[start][:2] for start, _ in cycle.runs] + [points[end-1][:2] for _, end in cycle.runs]

        def on_return(shift):
            """Lit samples shown at a position the beam only visits in the dark."""
            return sum(lit[i] and not lit[(i-shift) % n] and points[(i-shift) % n][:2] not in ends
                       for i in range(n))
        self.assertEqual([k for k in range(-12, 17) if on_return(k)], [])
        self.assertGreater(on_return(-14), 0)
        self.assertGreater(on_return(19), 0)

    def test_display_fault_does_not_stop_session_and_history_survives_reconnect(self):
        with patch('builtins.print'):
            self.rt['_publish_display'].side_effect = RuntimeError('missing display')
            self.rt['tick'](self.owner, connect=True)
            self.assertTrue(self.engine.connected)
            self.assertEqual(dict(self.table)['display_error'], 'RuntimeError missing display')
            self.rt['_publish_display'].side_effect = None
            self.rx.replies = lambda: []
            for _ in range(42):
                self.rx.advance(.05)
                self.rt['tick'](self.owner)
        self.assertEqual(dict(self.table)['live_state'], 'Fault')
        self.assertFalse(self.engine.connected)
        self.rx = Receiver()
        self.rt['tick'](self.owner, connect=True)
        self.assertTrue(self.engine.connected)
        self.assertIn('Reply timeout', dict(self.table)['last_fault'])
        self.assertIn('Display recovered', str(self.table))

    def test_event_history_is_bounded_and_deduplicated(self):
        for i in range(100):
            self.rt['_cache'].warnings = [checks.Issue('warning', 'bounds', 'clip', '', i)]
            for _ in range(3):
                self.rt['_display'](self.owner)
        self.assertEqual(self.rt['_event_id'], 100)
        self.assertEqual(len(self.rt['_history']), 64)

    def test_cue_changes_do_not_replay_old_light_or_require_rearming(self):
        class Capture(Receiver):
            def send(self, port, data):
                super().send(port, data)
                if port == 45458:
                    self.rgb.extend(data[i:i+6] for i in range(8, len(data), 10))

        self.rx = Capture(drop_every=17)
        self.rx.rgb = []
        engine = self.engine
        engine.background = False
        engine.open_device = lambda address: self.rx
        settings = controller.Settings('device', 'offline.invalid')
        line = [planner.Contour([(-.5, 0, .1, 0, 0), (.5, 0, .1, 0, 0)], False)]
        dark = [planner.Contour([(-.5, 0, 0, 0, 0), (.5, 0, 0, 0, 0)], False)]
        engine.tick(line, settings, connect=True)
        engine.tick(line, settings, start=True)
        for _ in range(5):
            engine.tick(line, settings)
        for i in range(600):
            self.rx.advance(1/60)
            self.rx.rgb.clear()
            cue = (line, [], line, dark, dark, line)[i % 6]
            engine.tick(cue, settings)
            self.assertTrue(engine.enabled, engine.status)
            self.assertTrue(self.rx.rgb)
            self.assertEqual(any(rgb != bytes(6) for rgb in self.rx.rgb), cue is line)
        self.assertEqual(self.rx.underruns, 0)
