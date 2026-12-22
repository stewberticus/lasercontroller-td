"""Geometry-only reductions in transformed XY coordinates. No mutation of input SOP paths."""

import math


def simplify(points, closed, tolerance):
    """Bounded, iterative Ramer-Douglas-Peucker with protected endpoints and corners."""
    if not tolerance or len(points) <= (3 if closed else 2):
        return points
    ring = closed and points[0] != points[-1]
    path = points + [points[0]] if ring else points
    end = len(path) - 1
    keep = bytearray(len(path))
    keep[0] = keep[end] = 1
    cuts = [0]
    for i in range(1, end):
        a, b, c = path[i-1], path[i], path[i+1]
        ux, uy = b[0]-a[0], b[1]-a[1]
        vx, vy = c[0]-b[0], c[1]-b[1]
        # Preserve turns of 45 degrees or more, reversals, repeated positions
        # and both sides of any RGB change. Bound work on pathological inputs.
        if (ux*vx + uy*vy <= abs(ux*vy - uy*vx) or
                a[2:] != b[2:] or b[2:] != c[2:] or i - cuts[-1] == 128):
            keep[i] = 1
            cuts.append(i)
    cuts.append(end)
    stack = list(zip(cuts, cuts[1:]))
    limit = tolerance * tolerance
    while stack:
        lo, hi = stack.pop()
        if hi <= lo + 1:
            continue
        ax, ay = path[lo][:2]
        bx, by = path[hi][:2]
        dx, dy = bx-ax, by-ay
        length2 = dx*dx + dy*dy
        worst = limit
        split = None
        for i in range(lo+1, hi):
            px, py = path[i][0]-ax, path[i][1]-ay
            projection = px*dx + py*dy
            if projection <= 0:
                error = px*px + py*py
            elif projection >= length2:
                rx, ry = px-dx, py-dy
                error = rx*rx + ry*ry
            else:
                cross = px*dy - py*dx
                error = cross*cross / length2
            if error > worst:
                split, worst = i, error
        if split is not None:
            keep[split] = 1
            stack.extend(((lo, split), (split, hi)))
    reduced = [p for i, p in enumerate(points) if keep[i]]
    if closed and len({p[:2] for p in reduced}) < 3:
        return points
    return reduced


def _distance(a, b):
    return math.hypot(b[0]-a[0], b[1]-a[1])


def distance(ordered, anchor=None, overlap_end=None):
    """Length of the cycle's inter-contour gaps, including the return."""
    if not ordered:
        return 0.0
    start = anchor if anchor is not None else ordered[0][0][0]
    previous = start
    length = 0.0
    for path, closed, _ in ordered:
        length += _distance(previous, path[0])
        previous = overlap_end(path) if closed and overlap_end else path[-1]
    return length + _distance(previous, start)


def _reverse(item):
    points, closed, corner = item
    return item if closed else (points[::-1], False, corner)


def _two_opt(route, anchor):
    """Exchange two gaps by reversing the intervening segment of the tour."""
    n = len(route)
    # Limit large networks to a local search. Never reverse a closed contour's winding.
    for i in range(n):
        prev = route[i-1][0][-1] if i or anchor is None else anchor
        first = route[i][0][0]
        incoming = _distance(prev, first)
        best, stop = 1e-9, None
        for j in range(i, min(i+32, n)):
            if i == 0 and j == n-1 and anchor is None:
                continue
            last = route[j][0][-1]
            after = route[j+1][0][0] if j+1 < n else (route[0][0][0] if anchor is None else anchor)
            gain = incoming + _distance(last, after) - _distance(prev, last) - _distance(first, after)
            if gain > best:
                best, stop = gain, j+1
        if stop is not None:
            route[i:stop] = [_reverse(item) for item in reversed(route[i:stop])]


def _relocate_seams(route, anchor, corner_test):
    """Choose a loop entry using both neighbours. Retain the current seam on ties."""
    for i, (points, closed, _) in enumerate(route):
        if not closed or len(points) < 4:
            continue
        before = route[i-1][0][-1] if i or anchor is None else anchor
        after = route[(i+1) % len(route)][0][0] if i+1 < len(route) or anchor is None else anchor
        best = _distance(before, points[0]) + _distance(points[0], after)
        start = 0
        for j in range(1, len(points)-1):
            p = points[j]
            length = _distance(before, p) + _distance(p, after)
            if length < best - 1e-9:
                start, best = j, length
        if start:
            loop = points[start:-1] + points[:start+1]
            route[i] = loop, True, corner_test(loop[-2], loop[0], loop[1])


def order(ordered, anchor, corner_test):
    if len(ordered) < 2:
        return ordered
    route = ordered.copy()
    for _ in range(2):
        _two_opt(route, anchor)
        _relocate_seams(route, anchor, corner_test)
    return route if distance(route, anchor) < distance(ordered, anchor) - 1e-9 else ordered
