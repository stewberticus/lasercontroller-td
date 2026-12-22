"""Translate polygon SOPs into validated 2D paths without importing TouchDesigner."""

import math
from dataclasses import dataclass

from . import checks
from . import planner

MAX_VERTICES = 4096
DOT_RADIUS = 0.01


def _dot(point):
    """Scan a small hexagon. Its 60-degree turns survive path simplification."""
    x, y, *rgb = point
    limit = 1 - DOT_RADIUS
    x = min(limit, max(-limit, x))
    y = min(limit, max(-limit, y))
    return planner.Contour([
        (x + DOT_RADIUS * math.cos(i * math.pi / 3),
         y + DOT_RADIUS * math.sin(i * math.pi / 3), *rgb)
        for i in range(6)
    ], True)


@dataclass(frozen=True)
class Transform:
    scale: float = 0.5
    intensity: float = 0.05
    rotate: float = 0
    x: float = 0
    y: float = 0
    point_color: bool = True


def _clip(a, b):
    """Clip one edge in parameter space, interpolating RGB at the cuts."""
    lo, hi = 0., 1.
    for start, end in zip(a[:2], b[:2]):
        delta = end - start
        if not math.isfinite(delta):
            return None
        if not delta:
            if abs(start) > 1:
                return None
            continue
        enter, leave = sorted(((-1 - start) / delta, (1 - start) / delta))
        lo, hi = max(lo, enter), min(hi, leave)
        if lo >= hi:
            return None

    def point(t):
        if t == 0 or t == 1:
            return a if t == 0 else b
        return tuple(max(-1., min(1., x + (y-x)*t)) for x, y in zip(a, b))
    return point(lo), point(hi)


def _fragments(points, closed):
    # Never join across an invalid vertex or an excursion outside the field.
    chain = []
    for i in range(len(points) if closed else len(points)-1):
        a, b = points[i], points[(i+1) % len(points)]
        edge = _clip(a, b) if a and b else None
        if chain and (not edge or chain[-1] != edge[0] or edge[0] != a):
            if planner._contour_span(chain) > planner.SAME_POINT_EPS_NORM:
                yield planner.Contour(chain, False)
            chain = []
        if edge:
            if not chain:
                chain.append(edge[0])
            chain.append(edge[1])
    if planner._contour_span(chain) > planner.SAME_POINT_EPS_NORM:
        yield planner.Contour(chain, False)


def contours(sop, transform, *, warnings=None):
    """Strict for offline validation. Live readers collect bounded warnings."""
    if sop is None:
        return []

    def warn(code, message, action, i=None, j=None):
        if warnings is None:
            raise checks.Invalid(code, message, action, i, j)
        if len(warnings) < 16:
            warnings.append(checks.Issue('warning', code, message, action, i, j))

    count = sop.numPrims if hasattr(sop, 'numPrims') else len(sop.prims)
    if count > planner.MAX_PATHS:
        warn('path_limit', f'{count} primitives exceed the limit of {planner.MAX_PATHS} paths',
             'Reduce the number of primitives before merging geometry.')
    vertices = getattr(sop, 'numVertices', None)
    if vertices is None:
        vertices = sum(len(prim) for prim in sop.prims)
    if vertices > MAX_VERTICES:
        warn('vertex_limit', f'{vertices} vertices exceed the limit of {MAX_VERTICES}',
             'Reduce SOP divisions or resample with fewer vertices.')
    if (not 0 < transform.scale <= 2 or not 0 <= transform.intensity <= 1
            or not math.isfinite(transform.rotate)):
        warn('transform', 'Invalid transform or intensity', 'Reset transform and Intensity.')
        return []
    angle = math.radians(transform.rotate)
    cos = math.cos(angle) * transform.scale
    sin = math.sin(angle) * transform.scale
    paths = []
    remaining = MAX_VERTICES
    for i, prim in enumerate(sop.prims):
        if len(paths) >= planner.MAX_PATHS or not remaining or i >= MAX_VERTICES:
            if count <= planner.MAX_PATHS and vertices <= MAX_VERTICES:
                warn('path_limit', 'Clipped path limit reached', 'Reduce overlapping paths.', i)
            break
        if type(prim).__name__ != 'Poly':
            warn('unsupported', f'{type(prim).__name__} is not a polygon',
                 'Convert to polygons with a Convert SOP.', i)
            continue
        if not len(prim):
            warn('empty_primitive', 'Empty polygon', 'Supply at least one point.', i)
            continue
        points = []
        broken = False
        truncated = len(prim) > remaining
        for j, vertex in enumerate(prim):
            if not remaining:
                break
            remaining -= 1
            point = vertex.point
            pos = point.P
            x = pos[0] * cos - pos[1] * sin + transform.x
            y = pos[0] * sin + pos[1] * cos + transform.y
            if not math.isfinite(x) or not math.isfinite(y):
                warn('nonfinite_xy', 'Non-finite XY position',
                     'Correct NaN or infinite coordinates upstream.', i, j)
                points.append(None)
                broken = True
                continue
            if not (-1 <= x <= 1 and -1 <= y <= 1):
                warn('bounds', 'Geometry clipped to [-1, 1]',
                     'Reduce Scale or adjust Offset X and Offset Y.', i, j)
                broken = True
            cd = getattr(point, 'Cd', None) if transform.point_color else None
            level = transform.intensity
            if cd is None:
                points.append((x, y, level, level, level))
                continue
            try:
                rgb = tuple(float(cd[k]) for k in range(3))
            except (ValueError, TypeError, IndexError, OverflowError):
                rgb = ()
            if not rgb or not all(math.isfinite(c) for c in rgb):
                warn('nonfinite_cd', 'Invalid point color', 'Correct point Cd or disable Use Point Color.', i, j)
                points.append(None)
                broken = True
                continue
            points.append((x, y, *(min(1, max(0, c)) * level for c in rgb)))
        closed = not truncated and bool(getattr(prim, 'closed', False))
        if broken:
            for path in _fragments(points, closed):
                if len(paths) >= planner.MAX_PATHS:
                    warn('path_limit', 'Clipped path limit reached', 'Reduce overlapping paths.', i)
                    break
                paths.append(path)
        elif planner._contour_span(points) > planner.SAME_POINT_EPS_NORM:
            paths.append(planner.Contour(points, closed))
        elif not truncated:
            paths.append(_dot(points[0]))
    return paths


class ContourCache:
    """Reuse validated paths only for the same cooked SOP and transform."""

    def __init__(self):
        self.key = self.paths = None
        self.warnings = []

    def read(self, sop, transform):
        # The caller pulls numPrims/numVertices and checks SOP errors first.
        cooks = getattr(sop, 'totalCooks', None)
        key = (sop.id, cooks, transform) if cooks is not None else None
        if key is None or key != self.key:
            self.key = None
            self.warnings = []
            self.paths = contours(sop, transform, warnings=self.warnings)
            self.key = key
        return self.paths
