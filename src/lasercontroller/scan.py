"""Plan and inspect complete drawings, including blank boundaries."""

from dataclasses import dataclass
from functools import cached_property
import math
import struct
import time

from . import checks
from . import planner


@dataclass(frozen=True, eq=False)
class Cycle:
    packed: tuple
    rate: int
    quality: float | None
    previous: tuple | None  # previous endpoint in DAC coordinates, not another sample
    steps: tuple = (0., 0.)
    load: float = 0.

    @property
    def hz(self):
        return self.rate / len(self.packed)

    @cached_property
    def points(self):
        return tuple(struct.iter_unpack('<HHHHH', b''.join(self.packed)))

    @cached_property
    def lit(self):
        return tuple(bool(r or g or b) for _, _, r, g, b in self.points)

    @cached_property
    def visible(self):
        return sum(self.lit)

    @cached_property
    def blank_travel(self):
        """Packed XY distance entering blank samples, including the cycle boundary."""
        points = self.points
        length = 0.0
        for i, on in enumerate(self.lit):
            if not on:
                prev = points[i-1] if i else self.previous
                if prev is not None:
                    length += math.hypot(points[i][0]-prev[0], points[i][1]-prev[1])
        return length / 2047.5

    @cached_property
    def runs(self):
        """Half-open index ranges of consecutive lit samples in transmission order."""
        edges = [i for i, (a, b) in enumerate(zip((False,) + self.lit, self.lit + (False,)))
                 if a != b]
        return tuple(zip(edges[::2], edges[1::2]))

    @cached_property
    def holds(self):
        return sum(self.points[i][:2] == self.points[i-1][:2]
                   for start, end in self.runs for i in range(start + 1, end))

    @cached_property
    def density(self):
        """Lit visits per 64 x 64 cell of the full DAC field, including repeated samples."""
        cells = [(p[0] >> 6) + (p[1] & 0xfc0) if on else -1
                 for p, on in zip(self.points, self.lit)]
        counts = [0] * 4097  # final slot holds blanks, reset before looking up density
        for cell in cells:
            counts[cell] += 1
        counts[-1] = 0
        return tuple(map(counts.__getitem__, cells))

    @cached_property
    def peak(self):
        return max(self.density)

    def cursor(self, playback, index, seconds, duration):
        if playback == 'sweep':
            return int((seconds % duration) / duration * len(self.packed))
        if playback == 'inspect':
            return max(0, min(len(self.packed) - 1, index - 1))
        return None


def _reduce(paths):
    """Bound retries by halving the largest vertex budget, then path count."""
    longest = max(len(c.points) for c in paths)
    if longest <= 2:
        return paths[:len(paths)//2]
    limit = max(2, longest // 2)
    return [c if len(c.points) <= limit else planner.Contour(c.points[:limit], False)
            for c in paths]


class Plan:
    """A standalone repeat plan. The sender also uses it to build transition cycles."""

    def __init__(self):
        self._clear_plan()
        self.status = 'No geometry'

    def _clear_plan(self):
        self.problem = None
        self.removed = self.simplified = self.vertices = 0
        self.plan_ms = 0.0
        self.error = False
        self.paths = []
        self.tuning = None
        self.continuous = False
        self.samples = []
        self.end = self.steps = None
        self.repeat = self.started = None
        self.passes = ()

    def stop(self, reason='Stopped', *, error=False):
        self._clear_plan()
        self.error = error
        self.status = reason

    def update(self, paths, tuning):
        if self._plan(paths, tuning):
            self.error = False
            self.status = 'Preview'

    def _plan(self, paths, tuning):
        if paths == self.paths and tuning == self.tuning:
            return self.repeat is not None
        started = time.perf_counter()
        self.problem = None
        candidate = paths
        stats = planner.PlanStats()
        while candidate:
            stats = planner.PlanStats()
            try:
                samples, end, steps = planner.plan_samples(candidate, None, tuning, stats=stats)
                break
            except checks.Invalid as exc:
                if exc.issue.code not in ('path_limit', 'sample_limit'):
                    raise
                self.problem = checks.Issue('warning', exc.issue.code,
                                            exc.issue.message, exc.issue.action)
                # Keep complete small contours and shorten expensive strokes
                # without closing a truncated path or increasing scanner steps.
                if exc.issue.code == 'path_limit':
                    candidate = stats.fragments[:planner.MAX_PATHS]
                else:
                    candidate = _reduce(candidate)
        else:
            samples = []
        self.removed = stats.removed
        self.simplified, self.vertices = stats.simplified, stats.vertices
        self.paths, self.tuning = paths, tuning
        if not any(s[4:] != bytes(6) for s in samples):
            self.problem = self.problem or (checks.DARK if paths else None)
            self.samples = []
            self.started = self.repeat = self.end = self.steps = None
            self.continuous = False
            self.passes = ()
            self.plan_ms = 0.
            self.status = 'Blackout' if paths else 'No geometry'
            return False
        self.samples, self.end, self.steps = samples, end, steps
        self.continuous = stats.continuous
        self.passes = ()
        if stats.back is not None:
            # Alternate passes meet at the ends of the route, so neither needs
            # a return trip. The preview shows one pass.
            self.passes = tuple((self._pass(data), last) for data, last in ((samples, end), stats.back))
            self.repeat = self.passes[0][0]
        else:
            self.repeat = self._cycle(end, repeating=True)
        self.plan_ms = (time.perf_counter() - started) * 1000
        return True

    def _pass(self, samples):
        quality = self.tuning.quality if self.tuning.auto_step_size else None
        lit, blank = self.steps
        load = max(lit / self.tuning.lit_step_max, blank / self.tuning.blank_step_max)
        return Cycle(tuple(samples), self.tuning.dac_rate, quality, None, self.steps, 100 * load)

    def _cycle(self, anchor, *, repeating=False):
        if repeating and self.continuous:
            packed = tuple(self.samples)
        else:
            packed = planner.pack_cycle(self.samples, anchor, self.steps[1], self.tuning,
                                        continuous=self.continuous)
        previous = planner._norm_to_12bit_xy(*anchor) if anchor is not None else None
        quality = self.tuning.quality if self.tuning.auto_step_size else None
        lit, blank = self.steps
        load = lit / self.tuning.lit_step_max
        if not (repeating and self.continuous):
            load = max(load, blank / self.tuning.blank_step_max)
        return Cycle(packed, self.tuning.dac_rate, quality, previous, self.steps, 100 * load)


def metrics(cycle, *, plan_ms=0, render_ms=0, connected=False, simulated=False, error=False):
    """Keep the original eight channels first. Only drawing metrics follow Freeze."""
    count = len(cycle.packed) if cycle else 0
    lit = cycle.visible if cycle else 0
    return {
        'samples': count,
        'lit': lit,
        'blank': count - lit,
        'blankpct': 100 * (count - lit) / count if count else 0,
        'refreshhz': cycle.hz if cycle else 0,
        'runs': len(cycle.runs) if cycle else 0,
        'holds': cycle.holds if cycle else 0,
        'peak': cycle.peak if cycle else 0,
        'qualitypct': cycle.quality if cycle and cycle.quality is not None else 0,
        'loadpct': cycle.load if cycle else 0,
        'litstep': cycle.steps[0] if cycle else 0,
        'blankstep': cycle.steps[1] if cycle else 0,
        'planms': plan_ms,
        'renderms': render_ms,
        'valid': int(cycle is not None),
        'connected': int(connected),
        'simulated': int(simulated),
        'error': int(error),
        'ratepct': 0, 'bufferpct': 0, 'feedbackms': 0,
    }
