import math
import unittest
from unittest.mock import patch

from src.lasercontroller import controller, planner, scan


def circle(advance):
    points = [(.5 * math.cos(i * math.tau / 128), .5 * math.sin(i * math.tau / 128),
               .1, .1, .1) for i in range(128)]
    plan = scan.Plan()
    plan.update([planner.Contour(points, True)], planner.Tuning(red_off_advance=advance))
    return plan.repeat.packed


class CircleTests(unittest.TestCase):
    def test_seam_crosses_once_at_speed(self):
        cycle = circle(0)
        lit = [i for i, point in enumerate(cycle) if any(point[4:])]
        self.assertEqual(len(lit), len(cycle))
        self.assertEqual(len(set(point[:4] for point in cycle)), len(cycle))
        self.assertEqual(circle(2), cycle)

    def test_two_red_circles_close_at_speed_with_dark_travel(self):
        paths = [planner.Contour([(x+.25*math.cos(i*math.tau/128), .25*math.sin(i*math.tau/128),
                                   .1, 0, 0) for i in range(128)], True) for x in (-.6, 0)]
        plan = scan.Plan()
        plan.update(paths, planner.Tuning())
        cycle = plan.repeat
        self.assertGreaterEqual(cycle.hz, 90)
        self.assertEqual(len(cycle.runs), 2)
        for start, end in cycle.runs:
            # Six shared positions minus two red cutoff samples.
            for i in range(4):
                a, b = cycle.points[start+i], cycle.points[end-4+i]
                self.assertEqual(a[:2], b[:2])
                self.assertEqual(a[2] + b[2], int(.1 * 4095))
            self.assertFalse(cycle.lit[start-1])
            self.assertFalse(cycle.lit[end])
        self.assertGreater(cycle.blank_travel, 0)
        for point, lit in zip(cycle.points, cycle.lit):
            if -.35 < point[0] / 2047.5 - 1 < -.251:
                self.assertFalse(lit)

    def test_concentric_tangent_motion_and_color_budget(self):
        paths = [planner.Contour([(r*math.cos(i*math.tau/128), r*math.sin(i*math.tau/128),
                                   .1, .1, .1) for i in range(128)], True) for r in (.2, .4, .6)]

        def draw():
            plan = scan.Plan()
            plan.update(paths, planner.Tuning())
            return plan.repeat

        def motion(cycle):
            xy = [p[:2] for p in cycle.points]
            velocity = [(x-a, y-b) for (x, y), (a, b) in zip(xy, xy[-1:] + xy)]
            return (max(math.hypot(*v) for v in velocity),
                    max(map(math.dist, velocity, velocity[-1:] + velocity)))

        with patch.object(planner, '_tangent_return', side_effect=lambda arc: arc):
            original = draw()
        cycle = draw()
        self.assertEqual(len(cycle.packed), 472)  # adaptive three-ring fixture
        self.assertEqual(cycle.hz, original.hz)
        self.assertEqual(cycle.lit, original.lit)
        self.assertLessEqual(motion(cycle)[0], motion(original)[0])
        self.assertLess(motion(cycle)[1], motion(original)[1])
        self.assertEqual(len(cycle.runs), 3)
        for start, end in cycle.runs:
            self.assertEqual(cycle.points[start:end], original.points[start:end])
            for i in range(6):
                a, b = cycle.points[start+i], cycle.points[end-6+i]
                self.assertEqual(a[:2], b[:2])
                self.assertEqual(tuple(x+y for x, y in zip(a[2:], b[2:])), (409,)*3)
                if i >= 4:
                    self.assertEqual(b[2], 0)
                    self.assertEqual(a[2], 409)

    def test_seam_handles_mixed_channels_and_cutoff(self):
        for missing in (None, 4, 5):
            shared = [planner._pack_lit(i/10, 0, 0 if i == missing else .12, .05, .07, 16)
                      for i in range(6)]
            for delta in range(7):
                early, late = planner._blend_seam(shared, delta)
                planner._advance_red(late, delta)
                for a, b, expected in zip(early, late, shared):
                    self.assertEqual(a[:4], b[:4])
                    for offset in (4, 6, 8):
                        def channel(p):
                            return int.from_bytes(p[offset:offset+2], 'little')
                        self.assertEqual(channel(a) + channel(b), channel(expected))

    def test_packet_splits_and_changed_plan(self):
        sender = controller.Controller()
        points = [(x, y, .1, 0, 0) for x, y in ((0, 0), (.4, 0), (0, .4))]
        sender.update([planner.Contour(points, True)], planner.Tuning())
        loop = sender.repeat.packed
        entry, _ = sender._take(7)
        self.assertFalse(any(any(p[4:]) for p in entry))
        stream, _ = sender._take(2 * len(loop) + 3)
        self.assertEqual(tuple(stream), loop * 2 + loop[:3])
        sender.update([planner.Contour([(x+.3, *rest) for x, *rest in points], True)], planner.Tuning())
        tail, _ = sender._take(len(loop) - 3)
        self.assertEqual(tuple(tail), loop[3:])
        sender._begin_frame()
        self.assertEqual(sender.pending[0], loop[-1][:4] + bytes(6))
        new = sender.repeat.packed
        self.assertFalse(any(any(p[4:]) for p in sender.pending[:-len(new)]))
        self.assertEqual(sender.pending[-len(new):], new)

    def test_cutoff_wraps_only_at_real_dark_samples(self):
        red = planner._pack_lit(0, 0, .1, 0, 0, 16)
        blank = planner._pack_blank(0, 0)
        data = [red, blank, red, red, red]
        planner._advance_red(data, 2, continuous=True)
        self.assertEqual(data, [blank, blank, red, red, blank])

    def test_mixed_paths_preserve_corners_and_trim_each_exit(self):
        def square(x):
            return planner.Contour([(x+dx, y, .1, .1, .1) for dx, y in
                                    [(0, 0), (.2, 0), (.2, .2), (0, .2)]], True)
        line = planner.Contour([(-.1, -.4, .1, .1, .1), (.1, -.4, .1, .1, .1)], False)
        paths = [square(-.8), line, square(.5)]
        for overlap in (0, 3):
            def cycle(delta):
                plan = scan.Plan()
                plan.update(paths, planner.Tuning(closed_loop_seam_overlap=overlap, red_off_advance=delta))
                return plan.repeat
            base, changed = cycle(0), cycle(2)
            self.assertEqual(len(base.runs), 3)
            self.assertEqual(base.runs, changed.runs)
            trimmed = {i for _, end in base.runs for i in (end-2, end-1)}
            hold = planner._corner_hold_count(90, 90, planner.Tuning())
            restored = {start + 2 - j for start, _ in base.runs
                        if not overlap and base.points[start][1] >= 2047
                        for j in range(2 - hold)}
            for i, p in enumerate(base.packed):
                if i in restored:
                    self.assertGreater(changed.points[i][2], base.points[i][2])
                    self.assertEqual(changed.packed[i][6:], p[6:])
                    continue
                expected = p[:4] + bytes(2) + p[6:] if i in trimmed else p
                self.assertEqual(changed.packed[i], expected)
            for start, end in base.runs:
                if base.points[start][1] < 2047:
                    continue
                self.assertNotEqual(base.packed[start-2][:4], base.packed[start-1][:4])
                self.assertNotEqual(base.packed[end-1][:4], base.packed[end][:4])
                if not overlap:
                    xy = [p[:4] for p in base.packed[start+3:end]]
                    self.assertEqual(xy[-1-hold:], [xy[-1]] * (hold+1))
                    for corner in ((0, 0), (.2, 0), (.2, .2), (0, .2)):
                        x = -.8 if base.points[start][0] < 2047 else .5
                        self.assertEqual(xy.count(planner._pack_blank(x+corner[0], corner[1])[:4]), 1+hold)

    def test_internal_blanks_and_short_runs(self):
        red = planner._pack_lit(0, 0, .1, 0, 0, 16)
        blank = planner._pack_blank(0, 0)
        data = [red]*3 + [blank, red, blank] + [red]*4
        planner._advance_red(data, 2)
        self.assertEqual(data, [red] + [blank]*5 + [red]*2 + [blank]*2)
