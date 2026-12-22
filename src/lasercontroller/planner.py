"""Offline path planner, adapted from the prototype in lasercube.py."""

import math
import struct
from dataclasses import dataclass, replace

from . import checks
from . import optimize

SAME_POINT_EPS_NORM = 0.001
MAX_PATHS = 128
MAX_SAMPLES = 16384
_SAMPLE_PACK = struct.Struct('<HHHHH').pack


@dataclass
class Contour:
    points: list  # (x, y, r, g, b)
    closed: bool


@dataclass(frozen=True)
class Tuning:
    dac_rate: int = 35000
    auto_step_size: bool = True
    quality: float = 70.0
    lit_step_norm: float = 0.022
    blank_step_norm: float = 0.03
    lit_step_min: float = 0.004
    lit_step_max: float = 0.04
    blank_step_min: float = 0.008
    blank_step_max: float = 0.10
    preblank_on_samples: int = 7
    postblank_on_samples: int = 4
    preblank_off_samples: int = 7
    postblank_off_samples: int = 4
    departure_blanks: int = 0
    arrival_blanks: int = 0
    corner_angle_deg: float = 100.0
    corner_delta_deg: float = 20.0
    min_corner_hold: int = 1
    max_corner_hold: int = 4
    color_off_threshold: int = 16
    edge_dedup_eps: float = 0.002
    closed_loop_seam_overlap: int = 0
    closed_loop_seam_overlap_dim: float = 0.3
    simplify_tolerance: float = .003
    optimize_order: bool = True
    red_off_advance: int = 2
    retrace: bool = False


def _norm_to_12bit_xy(x, y):
    xi = max(0, min(4095, int((x + 1.0) * 2047.5)))
    yi = max(0, min(4095, int((y + 1.0) * 2047.5)))
    return xi, yi


def _norm_to_12bit_color(c, color_off_threshold):
    ci = max(0, min(4095, int(c * 4095.0)))
    return 0 if ci <= color_off_threshold else ci


def _pack_lit(x, y, r, g, b, color_off_threshold):
    xi, yi = _norm_to_12bit_xy(x, y)
    return _SAMPLE_PACK(
        xi,
        yi,
        _norm_to_12bit_color(r, color_off_threshold),
        _norm_to_12bit_color(g, color_off_threshold),
        _norm_to_12bit_color(b, color_off_threshold),
    )


def _pack_blank(x, y):
    xi, yi = _norm_to_12bit_xy(x, y)
    return _SAMPLE_PACK(xi, yi, 0, 0, 0)


def _contour_span(points):
    if not points:
        return 0.0
    xs = [p[0] for p in points]
    ys = [p[1] for p in points]
    return max(max(xs) - min(xs), max(ys) - min(ys))


def _interp_segment(p0, p1, n, color_off_threshold, color_scale):
    """Yield interpolated lit samples from p0 to p1 (exclusive of p0, inclusive of p1).

    p0, p1 are 5-tuples (x, y, r, g, b) in normalized space.
    color_scale multiplies all RGB channels (1.0 = full brightness, 0.0 = beam off).
    """
    x0, y0, r0, g0, b0 = p0
    x1, y1, r1, g1, b1 = p1
    if n == 1:
        yield _pack_lit(x1, y1, r1 * color_scale, g1 * color_scale, b1 * color_scale, color_off_threshold)
        return
    # Most SOP edges have one color. Quantize it once per edge.
    if r0 == r1 and g0 == g1 and b0 == b1:
        r = _norm_to_12bit_color(r0 * color_scale, color_off_threshold)
        g = _norm_to_12bit_color(g0 * color_scale, color_off_threshold)
        b = _norm_to_12bit_color(b0 * color_scale, color_off_threshold)
        for i in range(1, n + 1):
            t = i / n
            x, y = _norm_to_12bit_xy(x0 + (x1-x0)*t, y0 + (y1-y0)*t)
            yield _SAMPLE_PACK(x, y, r, g, b)
        return
    for i in range(1, n + 1):
        t = i / n
        x = x0 + (x1 - x0) * t
        y = y0 + (y1 - y0) * t
        r = (r0 + (r1 - r0) * t) * color_scale
        g = (g0 + (g1 - g0) * t) * color_scale
        b = (b0 + (b1 - b0) * t) * color_scale
        yield _pack_lit(x, y, r, g, b, color_off_threshold)


def _step_count(start, end, step):
    dist = math.hypot(end[0] - start[0], end[1] - start[1])
    return 0 if dist <= SAME_POINT_EPS_NORM else math.ceil(dist / step)


def _blank_bridge(start, end, n):
    x0, y0 = start
    x1, y1 = end
    bridge = []
    for i in range(1, n + 1):
        t = i / n
        x = x0 + (x1 - x0) * t
        y = y0 + (y1 - y0) * t
        bridge.append(_pack_blank(x, y))
    return bridge


def _sample_limit(size):
    return checks.Invalid('sample_limit', f'At least {size} samples exceed the sample limit of {MAX_SAMPLES}',
                          'Simplify the input paths or reduce the number of contours.')


class _Samples:
    """Use the same moves and holds for budget probes and final encoding."""

    def __init__(self, count_only):
        self.data = None if count_only else []
        self.first = None
        self.size = 0

    def hold(self, point, count=1):
        if count and self.first is None:
            self.first = point
        self.size += count
        if self.data is not None:
            self.data.extend([point] * count)

    def blank(self, start, end, step):
        n = _step_count(start, end, step)
        self.size += n
        if self.data is not None:
            self.data.extend(_blank_bridge(start, end, n))

    def line(self, start, end, tuning, scale=1.0, length=None):
        if length is None:
            n = max(1, _step_count(start, end, tuning.lit_step_norm))
        else:
            n = math.ceil(length / tuning.lit_step_norm) if length else 1
        self.size += n
        if self.data is not None:
            self.data.extend(_interp_segment(start, end, n, tuning.color_off_threshold, scale))


def cycle_boundary(first, anchor, blank_step, tuning):
    """Return travel ends at the actual quantized entry point, even on an open path."""
    x, y = struct.unpack_from('<HH', first)
    start = (x / 2047.5 - 1, y / 2047.5 - 1)
    travel = _step_count(anchor, start, blank_step) if anchor is not None else 0
    return start, travel, max(1, tuning.preblank_on_samples), max(1, tuning.postblank_off_samples)


def pack_cycle(samples, anchor, blank_step, tuning, *, continuous=False):
    start, travel, before, after = cycle_boundary(samples[0], anchor, blank_step, tuning)
    prefix = _blank_bridge(anchor, start, travel) if travel else []
    prefix.extend([samples[0][:4] + bytes(6)] * before)
    suffix = [] if continuous else [samples[-1][:4] + bytes(6)] * after
    return tuple(prefix + samples + suffix)


def _compute_deflection_deg(p_prev, p_cur, p_next):
    """Deflection angle at p_cur: 0=straight-through, 90=right-angle, 180=reversal."""
    ax = p_cur[0] - p_prev[0]
    ay = p_cur[1] - p_prev[1]
    bx = p_next[0] - p_cur[0]
    by = p_next[1] - p_cur[1]
    la = math.hypot(ax, ay)
    lb = math.hypot(bx, by)
    if la <= SAME_POINT_EPS_NORM or lb <= SAME_POINT_EPS_NORM:
        return 0.0
    cos_t = max(-1.0, min(1.0, (ax * bx + ay * by) / (la * lb)))
    return math.degrees(math.acos(cos_t))


def _corner_hold_count(deflection_deg, prev_deflection_deg, tuning):
    """Hold samples at p_cur based on two triggers:
    1. Absolute: interior angle < corner_angle_deg (catches extreme reversals).
    2. Delta: deflection changes by more than corner_delta_deg vs the previous vertex.
    Hold count scales min->max with the stronger of the two signals.
    """
    interior_deg = 180.0 - deflection_deg
    frac = 0.0
    # Absolute guard: fires when the interior angle is sharper than the threshold.
    if interior_deg < tuning.corner_angle_deg and tuning.corner_angle_deg > 0.0:
        frac = max(frac, min(1.0, (tuning.corner_angle_deg - interior_deg) / tuning.corner_angle_deg))
    # Delta trigger: fires when this vertex bends significantly differently from its predecessor.
    delta = abs(deflection_deg - prev_deflection_deg)
    if delta > tuning.corner_delta_deg:
        delta_range = 180.0 - tuning.corner_delta_deg
        if delta_range > 0.0:
            frac = max(frac, min(1.0, (delta - tuning.corner_delta_deg) / delta_range))
        else:
            frac = max(frac, 1.0)
    if frac <= 0.0:
        return 0
    return int(round(tuning.min_corner_hold + (tuning.max_corner_hold - tuning.min_corner_hold) * frac))


def _choose_seam_index(loop, tuning):
    """Choose the best vertex to use as the closed-loop seam start.

    For paths with corners (any deflection > corner_delta_deg):
        pick the sharpest corner — the seam is hidden inside the corner dwell.
    For smooth paths (circles, curves):
        pick the flattest vertex — galvo has maximum linear momentum through
        the reconnect, minimising any visible bright spot.

    Returns (seam_index, seam_is_corner).
    """
    n = len(loop)
    if n < 3:
        return 0, False
    deflections = [
        _compute_deflection_deg(loop[(i - 1) % n], loop[i], loop[(i + 1) % n])
        for i in range(n)
    ]
    max_defl = max(deflections)
    if max_defl > tuning.corner_delta_deg:
        return deflections.index(max_defl), True
    return deflections.index(min(deflections)), False


def _orient_contour(contour, anchor_xy, tuning=None):
    """Return (oriented_points, seam_is_corner) for the contour.

    For closed loops, rotates the start vertex to the best seam position:
    - if the path has any corner (deflection > corner_delta_deg): sharpest corner
    - otherwise (smooth curve): flattest vertex
    For open paths seam_is_corner is always False.
    """
    pts = contour.points
    if not pts:
        return [], False
    if contour.closed:
        loop = pts[:]
        if len(loop) > 1:
            ax, ay, *_ = loop[0]
            bx, by, *_ = loop[-1]
            if math.hypot(bx - ax, by - ay) <= SAME_POINT_EPS_NORM:
                loop = loop[:-1]
        if not loop:
            return [], False
        if tuning is not None and len(loop) >= 3:
            seam_i, seam_is_corner = _choose_seam_index(loop, tuning)
            rotated = loop[seam_i:] + loop[:seam_i]
        else:
            rotated = loop
            seam_is_corner = False
        return rotated + [rotated[0]], seam_is_corner
    sd = math.hypot(pts[0][0] - anchor_xy[0], pts[0][1] - anchor_xy[1]) if anchor_xy is not None else float('inf')
    ed = math.hypot(pts[-1][0] - anchor_xy[0], pts[-1][1] - anchor_xy[1]) if anchor_xy is not None else float('inf')
    return (list(reversed(pts)) if ed < sd else list(pts)), False


def _plan_contours(contours, anchor_xy, tuning=None):
    """Greedy nearest-neighbor ordering across contours.
    Returns list of (oriented_points, closed, seam_is_corner).
    """
    # A closed loop's seam is independent of the current position. Compute it once.
    remaining = []
    for c in contours:
        loop = _orient_contour(c, None, tuning) if c.closed else None
        # Removing a near-duplicate seam can collapse a tiny closed loop.
        # Exclude it before routing so it cannot affect travel or loop continuity.
        if _contour_span(loop[0] if loop else c.points) > SAME_POINT_EPS_NORM:
            remaining.append((c, loop))
    cur = anchor_xy
    out = []
    while remaining:
        best_i = 0
        best_dist = float('inf')
        best_oriented = None
        best_seam_is_corner = False
        for i, (ctr, loop) in enumerate(remaining):
            oriented, seam_is_corner = loop or _orient_contour(ctr, cur, tuning)
            if not oriented:
                continue
            d = 0.0 if cur is None else math.hypot(oriented[0][0] - cur[0], oriented[0][1] - cur[1])
            if d < best_dist:
                best_dist = d
                best_i = i
                best_oriented = oriented
                best_seam_is_corner = seam_is_corner
        if best_oriented is None:
            remaining.pop(best_i)
            continue
        out.append((best_oriented, remaining[best_i][0].closed, best_seam_is_corner))
        cur = (best_oriented[-1][0], best_oriented[-1][1])
        remaining.pop(best_i)
    return out


def _append_transition_samples(samples, prev_lit_point, prev_lit_xy, start_point, tuning):
    if prev_lit_xy is None:
        return False
    px, py = prev_lit_xy
    x0, y0, _r0, _g0, _b0 = start_point
    if math.hypot(x0 - px, y0 - py) <= SAME_POINT_EPS_NORM:
        return False
    if prev_lit_point is not None:
        preblank_off = _pack_lit(*prev_lit_point, tuning.color_off_threshold)
        samples.hold(preblank_off, tuning.preblank_off_samples)
    last_blank = _pack_blank(px, py)
    samples.hold(last_blank, tuning.postblank_off_samples + tuning.departure_blanks)
    samples.blank((px, py), (x0, y0), tuning.blank_step_norm)
    arrival_blank = _pack_blank(x0, y0)
    samples.hold(arrival_blank, tuning.preblank_on_samples + tuning.arrival_blanks)
    return True


def _append_contour_start(samples, point, tuning, transitioned_from_blank):
    lit = _pack_lit(*point, tuning.color_off_threshold)
    samples.hold(lit, 1 + (tuning.postblank_on_samples if transitioned_from_blank else 0))


@dataclass
class _Stroke:
    """Geometry fixed for one route in one frame, independent of Auto Step spacing."""
    lengths: list
    holds: list
    dwell: int


def _prepare(ordered, tuning):
    strokes = []
    for points, closed, _ in ordered:
        lengths = [math.hypot(b[0]-a[0], b[1]-a[1]) for a, b in zip(points, points[1:])]
        lengths = [d if d > SAME_POINT_EPS_NORM else 0 for d in lengths]
        holds = [0] * len(lengths)
        previous = 0.0
        if closed and len(points) >= 4:
            previous = _compute_deflection_deg(*points[-3:])
        for i in range(0 if closed else 1, len(lengths)):
            a = points[i-1] if i else points[-2]
            angle = _compute_deflection_deg(a, points[i], points[i+1])
            if lengths[i-1]:
                holds[i] = _corner_hold_count(angle, previous, tuning)
            previous = angle
        strokes.append(_Stroke(lengths, holds, sum(holds)))
    return strokes


def _append_polyline_contour(samples, oriented, stroke, tuning, transitioned_from_blank, closed, *, continuous=False):
    _append_contour_start(samples, oriented[0], tuning, transitioned_from_blank)
    if samples.data is None:
        step = tuning.lit_step_norm
        samples.size += stroke.dwell + sum(math.ceil(d / step) if d else 1 for d in stroke.lengths)
    else:
        for i, length in enumerate(stroke.lengths):
            if stroke.holds[i] and (i or not closed):
                samples.hold(_pack_lit(*oriented[i], tuning.color_off_threshold), stroke.holds[i])
            samples.line(oriented[i], oriented[i+1], tuning, length=length)
            if samples.size > MAX_SAMPLES:
                raise _sample_limit(samples.size)
        # Keep the seam hold contiguous with the lit closure, before any overlap.
        if closed and stroke.holds and stroke.holds[0]:
            samples.hold(samples.data[-1], stroke.holds[0])
    if continuous:
        # The closing edge visits the seam once, followed by its corner holds.
        samples.size -= 1
        if samples.data is not None:
            del samples.data[0]
            samples.first = samples.data[0]
        else:
            n = max(1, math.ceil(stroke.lengths[0] / tuning.lit_step_norm))
            samples.first = next(_interp_segment(oriented[0], oriented[1], n, tuning.color_off_threshold, 1))
        return oriented[-1]
    if closed:
        return _moving_seam(samples, oriented, stroke, tuning)
    return oriented[-1]


def _overlap(oriented, tuning, samples=None):
    final_point = oriented[-1]
    seg_idx = 1
    if len(oriented) >= 2:
        budget = tuning.closed_loop_seam_overlap * tuning.lit_step_norm
        dim = tuning.closed_loop_seam_overlap_dim
        walk = oriented[-1]
        for seg_idx in range(1, len(oriented)):
            seg_next = oriented[seg_idx]
            seg_len = math.hypot(seg_next[0] - walk[0], seg_next[1] - walk[1])
            if seg_len <= SAME_POINT_EPS_NORM:
                continue
            if seg_len >= budget:
                t = budget / seg_len
                ex = walk[0] + (seg_next[0] - walk[0]) * t
                ey = walk[1] + (seg_next[1] - walk[1]) * t
                over_pt = (ex, ey, *(walk[k] + (seg_next[k] - walk[k]) * t for k in (2, 3, 4)))
                if samples is not None:
                    samples.line(walk, over_pt, tuning, dim)
                final_point = over_pt
                break
            else:
                if samples is not None:
                    samples.line(walk, seg_next, tuning, dim)
                budget -= seg_len
                walk = seg_next
                final_point = seg_next
    return final_point, seg_idx


def _dedup_contour_edges(contours, eps, stats=None):
    """Remove edges already drawn by an earlier contour (direction-agnostic, within eps).

    Contours whose every edge is a duplicate are dropped entirely.
    Contours with only some duplicate edges are split into open polyline fragments
    covering only the novel edges.
    """
    seen = set()

    result = []
    for c in contours:
        pts = c.points
        n = len(pts)
        if n < 2:
            result.append(c)
            continue
        grid = [(round(p[0] / eps), round(p[1] / eps)) for p in pts]
        edge_count = n if c.closed else n-1
        new_edges = []
        for i in range(edge_count):
            j = (i+1) % n
            a, b = grid[i], grid[j]
            key = (a, b) if a <= b else (b, a)
            if key not in seen:
                seen.add(key)
                new_edges.append((i, j))
            elif stats is not None:
                stats.removed += 1
        if not new_edges:
            continue
        if len(new_edges) == edge_count:
            result.append(c)
            continue
        # Partial dedup — rebuild as open polyline fragments of consecutive new edges.
        next_of = dict(new_edges)
        outgoing = {i for i, _ in new_edges}
        incoming = {j for _, j in new_edges}
        starts = outgoing - incoming
        if not starts:
            starts = {new_edges[0][0]}
        visited = set()
        for start in sorted(starts):
            if start in visited:
                continue
            chain = [pts[start]]
            cur = start
            is_closed = False
            while True:
                visited.add(cur)
                nxt = next_of.get(cur)
                if nxt is None:
                    break
                if nxt == start:
                    is_closed = True
                    break
                if nxt in visited:
                    break
                chain.append(pts[nxt])
                cur = nxt
            # A duplicate edge can isolate a repeated endpoint. Discard that
            # fragment before counting paths, retaining the other open strokes.
            if _contour_span(chain) > SAME_POINT_EPS_NORM:
                result.append(Contour(points=chain, closed=is_closed))
    return result


def _tangent_return(arc):
    """Keep four on-path steps, then ease back to the blank travel anchor."""
    xy = [struct.unpack_from('<HH', sample) for sample in arc]
    anchor, prior, start = xy[0], xy[3], xy[4]
    steps = len(arc) - 5
    candidate = xy[:5]
    for i in range(1, steps + 1):
        t = i / steps
        blend = t*t*(3 - 2*t)
        tangent = steps*t*(1-t)**2
        point = tuple(round(a + (b-a)*blend + (a-p)*tangent)
                      for a, b, p in zip(start, anchor, prior))
        if not all(0 <= v <= 4095 for v in point):
            return arc
        candidate.append(point)

    def motion(points):
        speeds = [(b[0]-a[0], b[1]-a[1]) for a, b in zip(points, points[1:])]
        speeds.append((0, 0))
        return max(math.hypot(*v) for v in speeds), max(map(math.dist, speeds, speeds[1:]))

    step, change = motion(xy)
    new_step, new_change = motion(candidate)
    if new_step > step or new_change >= change:
        return arc
    return arc[:5] + [_SAMPLE_PACK(x, y, 0, 0, 0) for x, y in candidate[5:]]


def _blend_seam(shared, advance):
    """Split each RGB sample across two moving passes without doubling it."""
    # Match _advance_red: a missing red channel stops the cutoff early.
    red_width = len(shared)
    for point in reversed(shared):
        if not advance or point[4:6] == bytes(2):
            break
        red_width -= 1
        advance -= 1
    early, late = [], []
    for i, point in enumerate(shared):
        x, y, r, g, b = struct.unpack('<HHHHH', point)
        first = [round(v * (i+1) / (len(shared)+1)) for v in (r, g, b)]
        first[0] = round(r * (i+1) / (red_width+1)) if i < red_width else r
        early.append(_SAMPLE_PACK(x, y, *first))
        # Keep the original red tail until the global cutoff runs once.
        red = r - first[0] if i < red_width else r
        late.append(_SAMPLE_PACK(x, y, red, g-first[1], b-first[2]))
    return early, late


def _moving_seam(loop, oriented, stroke, tuning):
    """Wrap one contour in dark approach and departure arcs at its own anchors."""
    span = min(8, (loop.size - 1 - stroke.dwell) // 2)
    end, segment = oriented[-1], 1
    closure = loop.size
    if tuning.closed_loop_seam_overlap:
        end, segment = _overlap(oriented, tuning, loop)
    if not span:
        return end
    loop.size += 4 * span
    loop.first = loop.first[:4] + bytes(6)
    if loop.data is None:
        return end

    if (span == 8 and closure > 2*span + 1 and not stroke.dwell
            and not tuning.closed_loop_seam_overlap):
        shared = loop.data[-3:] + loop.data[1:4]
        if tuning.red_off_advance <= len(shared) and all(any(p[4:]) for p in shared):
            # Exact copies of the encoded curve keep both passes registered.
            dark = bytes(6)
            before = [p[:4] + dark for p in reversed(loop.data[-span-1:])]
            after = [p[:4] + dark for p in loop.data[:span+1]]
            inbound = _tangent_return(before + before[-2::-1])[::-1]
            outbound = _tangent_return(after + after[-2::-1])
            early, late = _blend_seam(shared, tuning.red_off_advance)
            loop.data = inbound[:-3] + early + loop.data[4:-3] + late + outbound[4:]
            return end

    # Skip corner holds on the dark approach. Retain all of them on the lit pass.
    entry = [loop.first]
    approach = [loop.data[closure - 1]]
    for i in range(closure - 2, -1, -1):
        xy = loop.data[i][:4]
        if xy != entry[-1][:4]:
            entry.append(xy + bytes(6))
            approach.append(loop.data[i])
            if len(entry) == span + 1:
                break
    entry.extend([entry[-1]] * (span + 1 - len(entry)))

    # Start at the actual end of any dim overlap, even partway along an edge.
    departure = [_pack_blank(*end[:2])]
    start = end
    for i in range(len(oriented) - 1):
        target = oriented[1 + (segment - 1 + i) % (len(oriented) - 1)]
        count = _step_count(start, target, tuning.lit_step_norm)
        for j in range(1, min(count, span + 1 - len(departure)) + 1):
            departure.append(_pack_blank(*(a + (b-a) * (j/count)
                                           for a, b in zip(start[:2], target[:2]))))
        if len(departure) > span:
            break
        start = target
    departure.extend([departure[-1]] * (span + 1 - len(departure)))
    # Reuse the moving approach to cover the seam before the lit pass.
    # Keep travel dark and preserve point colors, including intentional gaps.
    inbound = entry[-2::-1]
    if not tuning.closed_loop_seam_overlap:
        for j in range(min(3, span, len(approach))):
            x, y, r, g, b = struct.unpack('<HHHHH', approach[j])
            dim = tuning.closed_loop_seam_overlap_dim
            # Red Delta removes these red samples from the end of the pass.
            red = r if j + stroke.holds[0] < tuning.red_off_advance else int(r * dim)
            inbound[-1-j] = _SAMPLE_PACK(x, y, red, int(g * dim), int(b * dim))
    loop.data = (entry + inbound + loop.data[1:] +
                 departure[1:] + departure[-2::-1])
    return end


def _advance_red(data, advance, *, continuous=False):
    """Trim red before each original RGB blank, including the cycle suffix."""
    if not advance:
        return
    dark = bytes(6)
    remaining = advance
    if continuous:
        # Only a real dark sample can trigger cutoff across a repeating seam.
        remaining = 0
        for i, point in enumerate(data[:advance]):
            if point[4:] == dark:
                remaining = advance - i
                break
            if point[4:6] == bytes(2):
                break
    for i in range(len(data) - 1, -1, -1):
        point = data[i]
        if point[4:] == dark:
            remaining = advance
        elif remaining and point[4:6] != bytes(2):
            data[i] = point[:4] + bytes(2) + point[6:]
            remaining -= 1
        else:
            remaining = 0


def _continuous(ordered, anchor, tuning):
    return (anchor is None and len(ordered) == 1 and ordered[0][1]
            and len(ordered[0][0]) >= 4 and not tuning.closed_loop_seam_overlap)


def _plan_ordered_samples(ordered, anchor_xy, tuning, *, count_only=False, strokes=None):
    continuous = _continuous(ordered, anchor_xy, tuning)
    samples = _Samples(count_only)
    prev_lit_xy = anchor_xy
    prev_lit_point = None
    if strokes is None:
        strokes = _prepare(ordered, tuning)
    for (oriented, closed, _), stroke in zip(ordered, strokes):
        transitioned = _append_transition_samples(samples, prev_lit_point, prev_lit_xy, oriented[0], tuning)
        if closed:
            loop = _Samples(count_only)
            last_pt = _append_polyline_contour(loop, oriented, stroke, tuning, False, True, continuous=continuous)
            if samples.first is None:
                samples.first = loop.first
            samples.size += loop.size
            if not count_only:
                samples.data.extend(loop.data)
            # Already blank at departure. Never relight for an inter-path hold.
            prev_lit_point = None
        else:
            last_pt = _append_polyline_contour(samples, oriented, stroke, tuning, transitioned, False)
            prev_lit_point = last_pt
        if not count_only and samples.size > MAX_SAMPLES:
            raise _sample_limit(samples.size)
        prev_lit_xy = last_pt[:2]
    if not count_only:
        _advance_red(samples.data, tuning.red_off_advance, continuous=continuous)
    return samples, prev_lit_xy


def _compute_auto_steps_from_samples(ordered, anchor_xy, tuning, strokes):
    """Estimate work once at reference spacing. Refresh emerges from the final path."""
    if tuning.dac_rate <= 0 or not 0 <= tuning.quality <= 100:
        raise ValueError('Use a positive sample rate and Quality from 0 to 100')
    reference = replace(tuning, lit_step_norm=.02, blank_step_norm=.03)
    path, end = _plan_ordered_samples(ordered, anchor_xy, reference, count_only=True, strokes=strokes)
    work = path.size
    if work and not _continuous(ordered, anchor_xy, tuning):
        _, travel, before, after = cycle_boundary(path.first, end, reference.blank_step_norm, reference)
        work += travel + before + after

    # A typical 35k scan reaches full spacing near 1000 reference samples.
    # Scale sublinearly with rate so slower devices retain some detail.
    demand = work / (1000 * math.sqrt(tuning.dac_rate / 35000))
    quality = tuning.quality / 100
    # Higher quality buys denser strokes. Widen travel more quickly only on dense paths.
    pressure = demand * (1.35 - .5 * quality)
    lit_fraction = .18 + .30 * (1 - quality) + .73 * pressure
    blank_fraction = .10 + .20 * (1 - quality) + .32 * pressure + .58 * pressure**3
    lit = max(tuning.lit_step_min, min(1., lit_fraction) * tuning.lit_step_max)
    blank = max(tuning.blank_step_min, min(1., blank_fraction) * tuning.blank_step_max)
    return lit, blank


def _with_spacing(ordered, anchor_xy, tuning):
    strokes = _prepare(ordered, tuning)
    if not tuning.auto_step_size:
        return tuning, strokes
    lit, blank = _compute_auto_steps_from_samples(ordered, anchor_xy, tuning, strokes)
    return replace(tuning, lit_step_norm=lit, blank_step_norm=blank), strokes


def _travel(ordered, anchor, tuning):
    return optimize.distance(ordered, anchor, lambda pts: _overlap(pts, tuning)[0])


@dataclass
class PlanStats:
    fragments: list | None = None
    back: tuple | None = None  # (samples, end) of the same route drawn in reverse
    continuous: bool = False
    removed: int = 0
    simplified: int = 0
    vertices: int = 0


def plan_samples(contours, anchor_xy, tuning, *, stats=None):
    """Top-level: list[Contour] -> list[bytes] of packed 10-byte samples.

    `anchor_xy` is the current galvo position in normalized space (or None
    on first plan). Used to choose entry orientation for each contour.
    """
    if not 0 <= tuning.red_off_advance <= 16:
        raise ValueError('Red Delta must be between 0 and 16 samples')
    if tuning.lit_step_norm <= 0 or tuning.blank_step_norm <= 0:
        raise ValueError('Step sizes must be positive')
    if tuning.edge_dedup_eps > 0.0:
        contours = _dedup_contour_edges(contours, tuning.edge_dedup_eps, stats)
    if len(contours) > MAX_PATHS:
        if stats is not None:
            stats.fragments = contours
        raise checks.Invalid('path_limit', f'{len(contours)} paths after deduplication exceed the path limit of {MAX_PATHS}',
                             'Simplify fragments or remove overlapping edges upstream.')
    if not 0 <= tuning.simplify_tolerance <= .05:
        raise ValueError('Simplification tolerance must be between 0 and 0.05')
    if tuning.simplify_tolerance:
        reduced = []
        for path in contours:
            points = optimize.simplify(path.points, path.closed, tuning.simplify_tolerance)
            if points is not path.points and _contour_span(points) <= SAME_POINT_EPS_NORM:
                points = path.points
            if stats is not None:
                stats.simplified += len(path.points) - len(points)
            reduced.append(Contour(points, path.closed))
        contours = reduced
    if stats is not None:
        stats.vertices = sum(len(c.points) for c in contours)
    ordered = _plan_contours(contours, anchor_xy, tuning)
    greedy = ordered
    if tuning.optimize_order:
        def corner(a, b, c):
            return _compute_deflection_deg(a, b, c) > tuning.corner_delta_deg

        ordered = optimize.order(greedy, anchor_xy, corner)
    if ordered is not greedy and tuning.closed_loop_seam_overlap:
        # The exit position for an overlapped loop depends on the chosen lit step.
        # Compare the two routes at their respective final spacings.
        candidate, strokes = _with_spacing(ordered, anchor_xy, tuning)
        baseline, original = _with_spacing(greedy, anchor_xy, tuning)
        if _travel(ordered, anchor_xy, candidate) >= _travel(greedy, anchor_xy, baseline):
            ordered, tuning, strokes = greedy, baseline, original
        else:
            tuning = candidate
    else:
        tuning, strokes = _with_spacing(ordered, anchor_xy, tuning)
    if stats is not None:
        stats.continuous = _continuous(ordered, anchor_xy, tuning)
    samples, prev_lit_xy = _plan_ordered_samples(ordered, anchor_xy, tuning, strokes=strokes)
    if stats is not None and tuning.retrace and not stats.continuous and ordered:
        # Draw the route home instead of flying back in the dark. Loops keep
        # their winding and seam, where they both start and end.
        route = [(pts if closed else pts[::-1], closed, corner) for pts, closed, corner in reversed(ordered)]
        back, end = _plan_ordered_samples(route, None, tuning)
        stats.back = back.data, end
    return samples.data, prev_lit_xy, (tuning.lit_step_norm, tuning.blank_step_norm)
