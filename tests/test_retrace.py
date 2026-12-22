"""Back-and-forth drawing removes the dark return trip between passes."""
import math
import random
import struct
import unittest

from src.lasercontroller import controller, planner

AUTO = planner.Tuning(retrace=True, preblank_off_samples=0, postblank_on_samples=0,
                      preblank_on_samples=16, postblank_off_samples=12)


def curve(phase=0., n=120):
    return planner.Contour([(.7*math.sin(3*i/n*5 + phase), .6*math.sin(2*i/n*5 + phase/2), 1, 1, 1)
                            for i in range(n)], False)


def ring(x, r=.15, n=40):
    return planner.Contour([(x + r*math.cos(math.tau*i/n), r*math.sin(math.tau*i/n), 1, 1, 1)
                            for i in range(n)], True)


def line(y):
    return planner.Contour([(-.6, y, 1, 1, 1), (.6, y, 1, 1, 1)], False)


class RetraceTests(unittest.TestCase):
    def setUp(self):
        self.c = controller.Controller()

    def show(self, paths, count):
        if not self.c._plan(paths, AUTO):
            self.c.blackouts += 1
        chunk, _ = self.c._take(count)
        self.c.last_xy = chunk[-1][:4]
        return chunk

    def check_light(self, stream):
        """Light may only move by a drawn step, whatever happens between passes."""
        points = [struct.unpack('<5H', s) for s in stream]
        for a, b in zip(points, points[1:]):
            if any(a[2:]) and any(b[2:]):
                self.assertLessEqual(math.dist(a[:2], b[:2]) / 2047.5, AUTO.lit_step_max + .002)
            elif any(a[2:]) or any(b[2:]):
                # Switch the beam only while still, or along a loop's own seam.
                self.assertLessEqual(math.dist(a[:2], b[:2]) / 2047.5, AUTO.lit_step_max + .002)
        return points

    def test_one_open_curve_never_goes_dark_after_it_starts(self):
        stream = self.show([curve()], 6000)
        points = self.check_light(stream)
        self.assertFalse(any(points[0][2:]))
        self.assertTrue(all(any(p[2:]) for p in points[AUTO.preblank_on_samples:]))
        length = len(self.c.repeat.packed)
        start = AUTO.preblank_on_samples
        there = [p[:2] for p in points[start:start + length]]
        home = [p[:2] for p in points[start + length:start + 2*length]]
        self.assertLess(math.dist(there[-1], home[0]), 2)
        self.assertLess(math.dist(there[0], home[-1]), 2)

    def test_strokes_keep_their_gaps_but_lose_the_return(self):
        paths = [line(-.5), line(0), line(.5)]
        self.show(paths, 4000)
        self.assertEqual([len(cycle.runs) for cycle, _ in self.c.passes], [3, 3])
        one_way = controller.Controller()
        one_way._plan(paths, planner.replace(AUTO, retrace=False))
        self.assertLess(self.c.repeat.blank_travel, one_way.repeat.blank_travel)
        self.check_light(self.show(paths, 4000))

    def test_one_closed_loop_is_unchanged(self):
        self.show([ring(0)], 100)
        self.assertFalse(self.c.passes)
        self.assertTrue(self.c.continuous)

    def test_random_cues_never_light_a_jump(self):
        rng = random.Random(5)
        stream = []
        for i in range(500):
            phase = i * .03
            paths = rng.choice(([curve(phase)], [curve(phase)], [ring(.2)], [ring(-.4), ring(.4)],
                                [line(.3), ring(0), curve(phase)], [line(.1), line(.4)], []))
            stream += self.show(paths, rng.choice((80, 240, 560, 1500)))
        self.check_light(stream)


if __name__ == '__main__':
    unittest.main()
