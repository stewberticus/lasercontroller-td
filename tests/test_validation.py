from types import SimpleNamespace
import unittest

from src.lasercontroller import checks, geometry, planner, scan


class Poly(list):
    def __init__(self, positions, color=(1, 1, 1)):
        super().__init__(SimpleNamespace(point=SimpleNamespace(P=p, Cd=color)) for p in positions)


def read(*prims):
    return geometry.contours(SimpleNamespace(prims=prims), geometry.Transform())


class ValidationTests(unittest.TestCase):
    def test_indexed_action_for_each_input_problem(self):
        line = Poly([(0, 0), (1, 0)])
        cases = [
            (list(line), 'unsupported', None, 'Convert SOP'),
            (Poly([(0, 0), (3, .2)]), 'bounds', 1, 'Scale'),
            (Poly([(0, 0), (0, float('nan'))]), 'nonfinite_xy', 1, 'NaN'),
            (Poly([(0, 0), (1, 0)], (1, float('inf'), 0)), 'nonfinite_cd', 0, 'Cd'),
            (Poly([]), 'empty_primitive', None, 'one point'),
        ]
        for prim, code, index, action in cases:
            with self.subTest(code=code), self.assertRaises(checks.Invalid) as error:
                read(line, prim)
            issue = error.exception.issue
            self.assertEqual((issue.code, issue.primitive, issue.vertex), (code, 1, index))
            self.assertIn(action, issue.action)
            self.assertIn('Primitive 1', issue.location)

    def test_collapsed_fragments_do_not_interrupt_preview(self):
        plan = scan.Plan()
        tuning = planner.Tuning()
        a, b, c = (0, 0), (.5, 0), (1, 0)
        clean = read(Poly([a, b]), Poly([b, c]))
        expected = planner.plan_samples(clean, None, tuning)[0]
        for x in (0, .0005, 0):
            mixed = read(Poly([a, b]), Poly([(x, 0), a, b, c]))
            plan.update(mixed, tuning)
            self.assertFalse(plan.error)
            self.assertEqual(plan.samples, expected)
            self.assertEqual(plan.vertices, 4)

    def test_collapsed_seam_preserves_other_loop(self):
        loop, = read(Poly([(0, 0), (1, 0), (0, 1)]))
        loop.closed = True
        tiny, = read(Poly([(0, 0), (-.0015, 0), (.0015, 0)]))
        tiny.closed = True
        tuning = planner.Tuning(edge_dedup_eps=0)
        stats = planner.PlanStats()
        actual = planner.plan_samples([tiny, loop], None, tuning, stats=stats)
        self.assertEqual(actual, planner.plan_samples([loop], None, tuning))
        self.assertTrue(stats.continuous)
        self.assertEqual(planner.plan_samples([tiny], None, tuning)[0], [])

    def test_limits_and_observed_counts(self):
        with self.assertRaisesRegex(checks.Invalid, '129.*128'):
            read(*([Poly([(0, 0), (1, 1)])] * 129))
        with self.assertRaisesRegex(checks.Invalid, '4097.*4096'):
            read(Poly([(0, 0)] * 4097))

    def test_duplicate_and_spacing_warnings_coexist_and_reset(self):
        plan = scan.Plan()
        paths = read(Poly([(-1, 0), (0, 0), (1, 0)]), Poly([(1, 0), (0, 0), (-1, 0)]))
        plan.update(paths, planner.Tuning(dac_rate=1000, quality=0))
        self.assertFalse(plan.error)
        self.assertEqual(plan.removed, 2)
        issues = checks.report(plan.problem, plan.repeat, plan.removed)
        self.assertEqual([i.code for i in issues], ['spacing_limit', 'duplicate_edges'])
        load = plan.repeat.load
        rows = checks.rows(issues, 2, 6, plan.removed, load)
        self.assertEqual(rows[1][-4:], (2, 6, 2, load))
        self.assertEqual(load, 100)
        plan.update(paths, planner.Tuning(edge_dedup_eps=0))
        self.assertEqual(plan.removed, 0)
        self.assertEqual(checks.report(plan.problem, plan.repeat, plan.removed), (checks.OK,))

    def test_sample_budget_retains_partial_trace(self):
        plan = scan.Plan()
        plan.update(read(Poly([(0, 0), (1, .2)])), planner.Tuning())
        zig = Poly([((-1)**i * 2, i/64) for i in range(64)])
        plan.update(read(zig), planner.Tuning(auto_step_size=False, lit_step_norm=.004))
        self.assertEqual(plan.problem.code, 'sample_limit')
        self.assertIn('16384', plan.problem.message)
        self.assertFalse(plan.error)
        self.assertIsNotNone(plan.repeat)
        self.assertLessEqual(len(plan.samples), planner.MAX_SAMPLES)
        plan.update(read(Poly([(0, 0), (1, .2)], (0, 0, 0))), planner.Tuning())
        self.assertEqual(plan.problem.code, 'no_lit_path')
        plan.update([], planner.Tuning())
        self.assertIsNone(plan.problem)
        self.assertFalse(plan.error)

    def test_live_clipping_interpolates_color_and_splits_at_invalid_vertices(self):
        cache = geometry.ContourCache()
        crossing = Poly([(-2, 0), (2, 0)])
        crossing[0].point.Cd = (1, 0, 0)
        crossing[1].point.Cd = (0, 0, 1)
        split = Poly([(-1, .5), (-.5, .5), (float('nan'), .5), (.5, .5), (1, .5)])
        sop = SimpleNamespace(prims=[[], Poly([]), crossing, split])
        clipped, left, right = cache.read(sop, geometry.Transform(scale=1, intensity=1))
        self.assertEqual(clipped.points, [(-1, 0, .75, 0, .25), (1, 0, .25, 0, .75)])
        self.assertEqual((left.points[-1][0], right.points[0][0]), (-.5, .5))
        self.assertEqual({w.code for w in cache.warnings},
                         {'unsupported', 'empty_primitive', 'bounds', 'nonfinite_xy'})
        self.assertTrue(all(w.severity == 'warning' for w in cache.warnings))
        self.assertEqual(cache.read(SimpleNamespace(prims=[Poly([(2, 0), (3, 0)])]),
                                    geometry.Transform(scale=1)), [])

    def test_clipped_excursions_and_bad_color_never_join(self):
        cache = geometry.ContourCache()
        outside = Poly([(0, 0), (2, 0), (2, 1), (0, 1)])
        bad = Poly([(-1, -1), (0, 0), (1, 1)])
        bad[1].point.Cd = (1, float('inf'), 1)
        first, second = cache.read(SimpleNamespace(prims=[outside, bad]), geometry.Transform(scale=1))
        self.assertEqual(first.points[-1][:2], (1, 0))
        self.assertEqual(second.points[0][:2], (1, 1))
        self.assertEqual(cache.warnings[-1].code, 'nonfinite_cd')

    def test_live_budget_caps_and_keeps_valid_prefix(self):
        cache = geometry.ContourCache()
        lines = [Poly([(0, i/200), (1, i/200)]) for i in range(130)]
        paths = cache.read(SimpleNamespace(prims=lines), geometry.Transform())
        self.assertEqual(len(paths), planner.MAX_PATHS)
        self.assertEqual(cache.warnings[0].code, 'path_limit')
        long = Poly([(i/5000, 0) for i in range(5000)])
        long.closed = True
        path, = cache.read(SimpleNamespace(prims=[long]), geometry.Transform())
        self.assertFalse(path.closed)
        self.assertEqual(len(path.points), geometry.MAX_VERTICES)
        self.assertEqual(cache.warnings[0].code, 'vertex_limit')
        plan = scan.Plan()
        plan.update(paths + read(Poly([(0, 1), (1, 1)])), planner.Tuning())
        self.assertEqual(plan.problem.code, 'path_limit')
        self.assertTrue(plan.repeat.visible)
