from dataclasses import replace
import hashlib
import struct
import unittest
from unittest.mock import patch

from src.lasercontroller import controller, planner, scan


AUTO = planner.Tuning(dac_rate=35000, quality=70)


def lines(n):
    return [planner.Contour([(x, .8 - 1.6 * i / (n - 1), .05, .05, .05)
                             for x in (-.8, .8)], False) for i in range(n)]


class AdaptiveTests(unittest.TestCase):
    def test_adaptive_prepares_route_once_and_checks_open_and_overlapped_cycles(self):
        color_loop = planner.Contour([(-.5, .4, .1, 0, 0), (-.5, .4, 0, 0, .1),
                                      (.3, -.6, 0, .1, 0), (.8, .2, .1, 0, 0)], True)
        # Check both dynamic spacings. The mixed cycle includes dark arcs around the overlap.
        for paths, overlap, expected in (
            (lines(6), 0, 'eb6c2b6d3c9dfd445fbc2d0ebbe5f386c7bf786e3361c3696ee0f942b99504eb'),
            (lines(6)[:3] + [color_loop], 3, '1889ae858abb71f487678a78f39486f278b395b2ac5a9cf5ae3a250c0cb46458'),
        ):
            t = replace(AUTO, red_off_advance=0, edge_dedup_eps=0, closed_loop_seam_overlap=overlap)
            plan = scan.Plan()
            with patch.object(planner, '_prepare', wraps=planner._prepare) as prepare:
                plan.update(paths, t)
                if not overlap:
                    prepare.assert_called_once()
                    self.assertGreater(plan.steps[0], t.lit_step_norm)
            self.assertEqual(hashlib.sha256(b''.join(plan.repeat.packed)).hexdigest(), expected)

    def test_six_lines_include_the_return_and_both_holds(self):
        plan = scan.Plan()
        # v0.4.1 chose this spacing based on 580 path samples alone.
        plan.update(lines(6), replace(AUTO, auto_step_size=False,
                                      lit_step_norm=.0231953125, blank_step_norm=.03479296875))
        self.assertEqual((len(plan.samples), len(plan.repeat.packed)), (580, 637))
        plan.update(lines(6), AUTO)
        data = scan.metrics(plan.repeat)
        self.assertEqual(data['qualitypct'], 70)
        self.assertGreater(data['samples'], len(plan.samples))
        self.assertEqual(data['samples'], 490)
        self.assertGreaterEqual(data['refreshhz'], 60)
        self.assertLess(data['loadpct'], 100)
        self.assertEqual(data['runs'], 6)
        self.assertGreater(plan.steps[0], AUTO.lit_step_norm)
        sender = controller.Controller()
        sender.tick(lines(6), controller.Settings(tuning=AUTO))
        self.assertEqual(sender.repeat.packed, plan.repeat.packed)

    def test_dense_paths_keep_all_runs_and_respect_both_limits(self):
        plan = scan.Plan()
        plan.update(lines(9), AUTO)
        self.assertEqual(plan.steps, (AUTO.lit_step_max, AUTO.blank_step_max))
        data = scan.metrics(plan.repeat)
        self.assertEqual((data['runs'], data['loadpct'], data['valid'], data['error']), (9, 100, 1, 0))

    def test_slower_rate_uses_wider_spacing(self):
        plan = scan.Plan()
        plan.update(lines(2), AUTO)
        steps = plan.steps
        plan.update(lines(2), replace(AUTO, dac_rate=18000))
        self.assertTrue(all(a > b for a,b in zip(plan.steps, steps)))

    def test_native_sop_precision_at_spacing_limit(self):
        # TouchDesigner stores these line coordinates as float32. At a strict
        # step limit even a small increase in distance can cost another sample.
        def f32(x):
            return struct.unpack('<f', struct.pack('<f', x))[0]

        for n, expected in ((6, 490), (9, 610)):
            paths = [planner.Contour([(f32(x), f32(y), r, g, b) for x, y, r, g, b in line.points],
                                     False) for line in lines(n)]
            plan = scan.Plan()
            plan.update(paths, AUTO)
            self.assertEqual(len(plan.repeat.packed), expected)
            self.assertEqual(plan.repeat.load == 100, n == 9)

    def test_both_steps_follow_geometry_and_quality(self):
        plan = scan.Plan()
        plan.update(lines(2), AUTO)
        fine = plan.steps
        self.assertLess(fine[0], AUTO.lit_step_norm)
        self.assertLess(fine[1], AUTO.blank_step_norm)
        self.assertLess(plan.repeat.load, 100)
        plan.update(lines(6), AUTO)
        coarse = plan.steps
        self.assertGreater(coarse[0], AUTO.lit_step_norm)
        self.assertGreater(coarse[1], AUTO.blank_step_norm)
        self.assertGreater(coarse[1], coarse[0])
        plan.update(lines(6), replace(AUTO, quality=100))
        self.assertTrue(all(a < b for a, b in zip(plan.steps, coarse)))
        self.assertLess(plan.repeat.load, 100)

    def test_continuous_spacing_ignores_entry_travel(self):
        square = planner.Contour([(x, y, 1, 0, 0) for x, y in
                                  ((0, 0), (.5, 0), (.5, .5), (0, .5))], True)
        plan = scan.Plan()
        plan.update([square], AUTO)
        original = plan.repeat.packed
        self.assertTrue(all(plan.repeat.lit))
        self.assertGreaterEqual(plan.repeat.hz, 90)
        self.assertLess(plan.steps[0], AUTO.lit_step_norm)
        plan.update([square], replace(AUTO, blank_step_norm=.08))
        self.assertEqual(plan.repeat.packed, original)
        self.assertNotEqual(plan.steps[1], .08)
        plan.update([square], replace(AUTO, quality=70))
        self.assertGreater(plan.steps[0], AUTO.lit_step_min)
        self.assertLess(plan.repeat.load, 100)
        self.assertTrue(all(plan.repeat.lit))

    def test_manual_spacing_has_no_target(self):
        plan = scan.Plan()
        plan.update(lines(6), replace(AUTO, auto_step_size=False))
        self.assertEqual(plan.steps, (AUTO.lit_step_norm, AUTO.blank_step_norm))
        data = scan.metrics(plan.repeat)
        self.assertGreater(data['refreshhz'], 0)
        self.assertIsNone(plan.repeat.quality)
        self.assertNotIn('targethz', data)
        self.assertEqual((data['litstep'], data['blankstep']), plan.steps)

    def test_quality_range_and_direction(self):
        plan = scan.Plan()
        times = []
        for quality in (0, 35, 70, 100):
            plan.update(lines(3), replace(AUTO, quality=quality))
            self.assertEqual(plan.repeat.quality, quality)
            times.append(len(plan.repeat.packed))
        self.assertTrue(all(a < b for a, b in zip(times, times[1:])))
        for invalid in (-1, 101, float('nan')):
            with self.assertRaises(ValueError):
                plan.update(lines(3), replace(AUTO, quality=invalid))

    def test_count_only_matches_encoded_seams_corners_and_transitions(self):
        square = planner.Contour([(x, y, 1, 0, 0) for x, y in
                                  ((-.5, -.5), (.5, -.5), (.5, .5), (-.5, .5))], True)
        for paths in ([square], lines(3) + [square], [square] + lines(3)):
            for overlap in (0, 1, 5):
                t = replace(AUTO, closed_loop_seam_overlap=overlap,
                            preblank_on_samples=0, postblank_off_samples=0)
                ordered = planner._plan_contours(paths, None, t)
                probe, end = planner._plan_ordered_samples(ordered, None, t, count_only=True)
                encoded, actual_end = planner._plan_ordered_samples(ordered, None, t)
                self.assertEqual((probe.first, probe.size, end),
                                 (encoded.data[0], len(encoded.data), actual_end))
                packed = planner.pack_cycle(encoded.data, end, t.blank_step_norm, t)
                _, travel, before, after = planner.cycle_boundary(probe.first, end, t.blank_step_norm, t)
                self.assertEqual((before, after), (1, 1))
                self.assertEqual(len(packed), probe.size + travel + before + after)

    def test_different_transition_is_measured_from_the_actual_cycle(self):
        plan = scan.Plan()
        plan.update(lines(6), AUTO)
        first = plan._cycle(None)
        transition = plan._cycle((1, -1))
        self.assertLess(len(first.packed), len(plan.repeat.packed))
        self.assertLess(transition.hz, plan.repeat.hz)
        self.assertLess(plan.repeat.load, 100)

    def test_planning_time_is_cached_and_resets_on_input_loss(self):
        plan = scan.Plan()
        with patch.object(scan.time, 'perf_counter', side_effect=[1, 1.003]):
            plan.update(lines(6), AUTO)
            plan.update(lines(6), AUTO)
        self.assertAlmostEqual(plan.plan_ms, 3)
        plan.update([], AUTO)
        self.assertEqual(plan.plan_ms, 0)
