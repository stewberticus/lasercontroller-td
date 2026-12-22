from dataclasses import replace
import math
import random
import unittest

from src.lasercontroller import optimize, planner, scan
from tests import shapes


def path(points, closed=False):
    return planner.Contour([(*p, 1, .3, 0) for p in points], closed)


def segments(route):
    return sorted(tuple(sorted((a, b))) for pts, _, _ in route for a, b in zip(pts, pts[1:]))


def point_distance(point, a, b):
    dx, dy = b[0]-a[0], b[1]-a[1]
    t = ((point[0]-a[0])*dx + (point[1]-a[1])*dy) / (dx*dx + dy*dy)
    t = max(0, min(1, t))
    return math.hypot(point[0]-a[0]-t*dx, point[1]-a[1]-t*dy)


class OptimizeTests(unittest.TestCase):
    def test_straight_line_and_corner_keep_endpoints(self):
        points = path([(0, 0), (.2, 0), (.5, 0), (.5, .1), (.5, .3)]).points
        self.assertEqual(optimize.simplify(points, False, .01), [points[0], points[2], points[-1]])
        self.assertIs(optimize.simplify(points, False, 0), points)
        self.assertEqual(len(points), 5)

    def test_color_edges_reversals_and_repeated_vertices_are_protected(self):
        points = path([(0, 0), (.1, 0), (.2, 0), (.4, 0), (.4, 0), (.3, 0)]).points
        points[1] = (.1, 0, 0, 0, 0)
        self.assertEqual(optimize.simplify(points, False, .04), points)

    def test_closed_curve_error_bound_winding_and_minimum(self):
        circle = path([(math.cos(i*math.tau/240), math.sin(i*math.tau/240))
                       for i in range(240)], True)
        for points in (circle.points, circle.points + circle.points[:1]):
            reduced = optimize.simplify(points, True, .006)
            self.assertLess(len(reduced), len(points))
            self.assertEqual(points[0] == points[-1], reduced[0] == reduced[-1])
            edges = [(a, b) for a, b in zip(reduced, reduced[1:] + reduced[:1]) if a != b]
            self.assertGreater(sum(a[0]*b[1]-a[1]*b[0] for a, b in edges), 0)
            for point in points:
                self.assertLessEqual(min(point_distance(point, a, b) for a, b in edges), .00600001)
        tiny = [(x*.004, y*.004, *rgb) for x, y, *rgb in circle.points]
        self.assertGreaterEqual(len(set(optimize.simplify(tiny, True, .05))), 3)

    def test_order_shortens_full_return_without_losing_strokes(self):
        lines = [path(pts) for pts in [[(1, .8), (-.8, .8)], [(1, 1), (.6, -1)],
                                      [(1, 0), (.4, .6)], [(-.8, 1), (.4, .8)],
                                      [(-.2, .2), (.2, .4)]]]
        greedy = planner._plan_contours(lines, None)
        result = optimize.order(greedy, None, None)
        self.assertLess(optimize.distance(result), .75 * optimize.distance(greedy))
        self.assertEqual(segments(greedy), segments(result))
        plan = scan.Plan()
        plan.update(lines, planner.Tuning(optimize_order=False))
        old = plan.repeat
        plan.update(lines, planner.Tuning())
        self.assertLess(plan.repeat.blank_travel, old.blank_travel)
        self.assertEqual(len(plan.repeat.runs), len(lines))

    def test_mixed_anchored_routes_are_deterministic_and_no_longer(self):
        rng = random.Random(117)
        for anchor in (None, (.9, -.3)):
            for n in (2, 5, 16, 37):
                paths = [path([(rng.random(), rng.random()) for _ in range(4)], bool(i%2))
                         for i in range(n)]
                original = planner._plan_contours(paths, anchor, planner.Tuning())
                route = optimize.order(original, anchor, lambda *_: False)
                self.assertEqual(route, optimize.order(original, anchor, lambda *_: False))
                self.assertEqual(segments(original), segments(route))
                self.assertLessEqual(optimize.distance(route, anchor), optimize.distance(original, anchor))
                for points, closed, _ in route:
                    if closed:
                        self.assertEqual(points[0], points[-1])

    def test_controls_and_cache_invalidation(self):
        paths = [path(pts, True) for pts in shapes.pattern(4, 13)]
        legacy = planner.Tuning(quality=70, simplify_tolerance=0, optimize_order=False)
        plan = scan.Plan()
        plan.update(paths, legacy)
        old = plan.repeat
        self.assertEqual((plan.simplified, plan.vertices), (0, 2000))
        for overlap in (0, 3):
            plan.update(paths, replace(legacy, closed_loop_seam_overlap=overlap))
            greedy = plan.repeat
            plan.update(paths, replace(legacy, closed_loop_seam_overlap=overlap, optimize_order=True))
            self.assertLess(plan.repeat.blank_travel, greedy.blank_travel)
        plan.update(paths, planner.Tuning(quality=70))
        self.assertEqual(plan.vertices + plan.simplified, 2000)
        self.assertGreater(plan.simplified, 500)
        self.assertLess(len(plan.repeat.packed), len(old.packed))
        # Simplification changes the distance traversed in eight seam samples.
        # Isolate the effect of ordering at the same simplification tolerance.
        greedy_simple = scan.Plan()
        greedy_simple.update(paths, planner.Tuning(quality=70, optimize_order=False))
        self.assertLess(plan.repeat.blank_travel, greedy_simple.repeat.blank_travel)
        self.assertEqual(sum(len(c.points) for c in paths), 2000)
        plan.update(paths, legacy)
        self.assertEqual(plan.repeat.packed, old.packed)
        plan.stop()
        self.assertEqual((plan.vertices, plan.simplified), (0, 0))

    def test_blank_distance_uses_packed_return_and_ignores_holds(self):
        plan = scan.Plan()
        plan.update([path([(-.5, 0), (.5, 0)])], planner.Tuning())
        self.assertAlmostEqual(plan.repeat.blank_travel, 1, places=3)
        self.assertEqual(plan._cycle(None).blank_travel, 0)
        self.assertGreater(plan.repeat.hz, 0)

    def test_invalid_tolerance_and_input_limits(self):
        for value in (-1, .2, math.nan):
            with self.assertRaisesRegex(ValueError, 'tolerance'):
                planner.plan_samples([], None, planner.Tuning(simplify_tolerance=value))
        zig = path([(i/4096, .01*(i%2)) for i in range(4096)])
        self.assertEqual(optimize.simplify(zig.points, False, .05), zig.points)
