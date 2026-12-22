import math
import struct
from types import SimpleNamespace
import unittest

from src.lasercontroller import geometry, planner


class Poly(list):
    def __init__(self, coords, closed=False, color=None):
        super().__init__(SimpleNamespace(point=SimpleNamespace(P=p, Cd=color)) for p in coords)
        self.closed = closed


def paths(*prims, **settings):
    return geometry.contours(SimpleNamespace(prims=prims), geometry.Transform(**settings))


def unpack(samples):
    return [struct.unpack('<HHHHH', s) for s in samples]


class GeometryTests(unittest.TestCase):
    def test_cache_tracks_recooks_transform_and_input_loss(self):
        cache = geometry.ContourCache()
        sop = SimpleNamespace(id=1, totalCooks=1, prims=[Poly([(0, 0), (.5, 0)])])
        t = geometry.Transform()
        first = cache.read(sop, t)
        self.assertIs(first, cache.read(sop, t))
        self.assertNotEqual(first, cache.read(sop, geometry.Transform(scale=.25)))
        cache.read(sop, t)
        sop.totalCooks += 1
        sop.prims[0][1].point.P = (.6, 0)
        self.assertNotEqual(first, cache.read(sop, t))
        self.assertEqual(cache.read(None, t), [])
        del sop.totalCooks
        self.assertIsNot(cache.read(sop, t), cache.read(sop, t))

    def test_open_path_never_closes_on_scale(self):
        shape = Poly([(-.4, .4), (-.4, -.4), (.4, -.4), (.4, .4)])
        for scale in (1, .503484, .2):
            with self.subTest(scale=scale):
                result = paths(shape, scale=scale)
                self.assertFalse(result[0].closed)
                samples, end, _ = planner.plan_samples(result, None, planner.Tuning())
                self.assertEqual(end, (.4 * scale, .4 * scale))
                self.assertFalse(any(abs(x - 2047) < 50 and y > 2048 and r for x,y,r,g,b in unpack(samples)))

    def test_closed_loop_and_reversed_duplicate(self):
        coords = [(-.5, 0), (.5, 0), (0, 1)]
        result = paths(Poly(coords, True), Poly(coords[::-1], True))
        samples, _, _ = planner.plan_samples(result, None, planner.Tuning())
        self.assertTrue(all(any(sample[4:]) for sample in samples))
        self.assertEqual(samples, planner.plan_samples(result[:1], None, planner.Tuning())[0])

    def test_rotation_offset_color_and_ignored_z(self):
        p = Poly([(1, 0, 8), (0, 1, -4)], color=(2, .4, -.2, 1))
        x, y, *rgb = paths(p, rotate=90, intensity=.5, x=.1)[0].points[0]
        self.assertAlmostEqual(x, .1)
        self.assertAlmostEqual(y, .5)
        self.assertEqual(rgb, [.5, .2, 0])
        self.assertEqual(paths(p, point_color=False)[0].points[0][2:], (.05,)*3)

    def test_scanned_dots(self):
        for coords in ([(0, 0)], [(1, -1)] * 3, [(0, 0), (.0001, 0)]):
            result = paths(Poly(coords, color=(1, 0, 0)), scale=1)
            dot, = result
            self.assertTrue(dot.closed)
            self.assertTrue(all(-1 <= v <= 1 for pt in dot.points for v in pt[:2]))
            samples, *_ = planner.plan_samples(result, None, planner.Tuning())
            lit = {(x, y) for x, y, r, g, b in unpack(samples) if r and not g and not b}
            self.assertGreaterEqual(len(lit), 6)

    def test_reject_invalid_geometry(self):
        for prim in (Poly([]), Poly([(0,0), (3,0)]),
                     Poly([(math.nan,0), (1,0)]), Poly([(0,0), (1,0)], color=(1,math.inf,0))):
            with self.assertRaises(ValueError):
                paths(prim)

    def test_empty_input(self):
        self.assertEqual([], paths())
        self.assertEqual([], geometry.contours(None, geometry.Transform()))
        self.assertEqual([], planner.plan_samples([], None, planner.Tuning())[0])

    def test_large_frames_and_fragment_counts_fail_before_streaming(self):
        with self.assertRaisesRegex(ValueError, '128 paths'):
            paths(*[Poly([(0, 0), (1, 1)]) for _ in range(129)])
        zigzag = Poly([((-1)**i, i/64) for i in range(64)])
        with self.assertRaisesRegex(ValueError, 'sample limit'):
            planner.plan_samples(paths(zigzag, scale=1), None,
                                 planner.Tuning(auto_step_size=False, lit_step_norm=.004))

    def test_no_lit_bridge_for_partial_duplicate_edges(self):
        result = paths(Poly([(0,0), (1,0)]), Poly([(-1,0), (0,0), (1,0), (1,1)]))
        fragments = planner._dedup_contour_edges(result, .002)
        self.assertEqual([len(c.points) for c in fragments], [2, 2, 2])
        self.assertFalse(any(c.closed for c in fragments))

    def test_auto_step_ignores_manual_density(self):
        path = paths(Poly([(-1,-1),(1,-1),(1,1),(-1,1)], True))
        tuning = planner.Tuning(lit_step_norm=.004, quality=70)
        samples, _, (lit, blank) = planner.plan_samples(path, None, tuning)
        self.assertEqual(samples, planner.plan_samples(path, None, planner.Tuning())[0])
        self.assertTrue(tuning.lit_step_norm < lit <= tuning.lit_step_max)
        self.assertLessEqual(blank, tuning.blank_step_max)

    def test_12bit_encoding(self):
        self.assertEqual(unpack([planner._pack_lit(-1,1,1,.5,0,0)]), [(0,4095,4095,2047,0)])
        self.assertEqual(unpack([planner._pack_blank(0,0)]), [(2047,2047,0,0,0)])

    def test_disconnected_lines_have_blank_travel(self):
        result = paths(Poly([(-1,0),(-.7,0)]), Poly([(.7,0),(1,0)]))
        samples, _, _ = planner.plan_samples(result, None, planner.Tuning())
        gap = [s[2:] for s in unpack(samples) if 1600 < s[0] < 2400]
        self.assertTrue(gap)
        self.assertTrue(all(rgb == (0,0,0) for rgb in gap))

    def test_nearest_open_endpoint(self):
        p = paths(Poly([(-1,0),(1,0)]))[0]
        ordered, _ = planner._orient_contour(p, (.51,0))
        self.assertEqual(ordered, p.points[::-1])
