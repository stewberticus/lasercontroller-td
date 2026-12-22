"""TouchDesigner Script TOP. Rendering is isolated from the output callbacks."""

import math
import time
import textwrap

import cv2 as cv
import numpy as np

from . import typography


W, H = 1152, 768
LEFT, TOP, SIZE = 48, 76, 592
BG = (12, 17, 25)
GRID = (29, 40, 53)
BORDER = (49, 65, 81)
WHITE = (233, 241, 250)
MUTED = (153, 173, 197)
DIM = (92, 113, 137)
LIT = (83, 235, 197)
BLANK = (255, 168, 78)
PINK = (249, 117, 169)
AA = cv.LINE_AA


def _ramp(colors):
    x = np.linspace(0, len(colors) - 1, 256)
    return [tuple(map(int, rgb)) for rgb in np.column_stack([
        np.interp(x, range(len(colors)), values) for values in zip(*colors)
    ])]


ORDER = _ramp([LIT, (60, 202, 255), (118, 145, 255), (184, 125, 255), PINK])
DENSITY = _ramp([(71, 138, 246), (58, 227, 211), (253, 219, 91), (255, 88, 66)])
ORDER_RGB = np.asarray(ORDER, dtype=np.uint8)
LEGENDS = {view: np.asarray([ramp[round(255*i/389)] for i in range(390)], dtype=np.uint8)
           for view, ramp in [('order', ORDER), ('density', DENSITY)]}
X_PIXELS = tuple(LEFT + round(SIZE * x / 4095) for x in range(4096))
Y_PIXELS = tuple(TOP + SIZE - round(SIZE * y / 4095) for y in range(4096))


def _text(im, x, y, value, color=WHITE, size=.58, weight=1, right=False):
    typography.draw(im, x, y, value, color, size, weight, right)


def _line(im, a, b, color, width=1):
    cv.line(im, a, b, color, width, AA)


def _mix(color, factor):
    return tuple(round(c * factor + b * (1-factor)) for c, b in zip(color, BG))


def _xy(point):
    return X_PIXELS[point[0]], Y_PIXELS[point[1]]


def _arrow(im, point, delta, color):
    dx, dy = delta
    length = math.hypot(dx, dy)
    if length < 1:
        return
    ux, uy = dx / length, dy / length
    for side in (-1, 1):
        back = (round(point[0] - ux*9 - uy*5*side), round(point[1] - uy*9 + ux*5*side))
        _line(im, back, point, color, 2)


def _dash(im, a, b, phase, color):
    dx, dy = b[0]-a[0], b[1]-a[1]
    length = math.hypot(dx, dy)
    if not length:
        return phase
    distance = 0
    while distance < length:
        step = min(length-distance, (7 if phase < 7 else 13) - phase)
        if phase < 7:
            p = [(round(a[0] + dx*t/length), round(a[1] + dy*t/length))
                 for t in (distance, distance + step)]
            _line(im, *p, color, 1)
        phase = (phase + step) % 13
        distance += step
    return phase


def _grid(im):
    for i in range(9):
        x, y = LEFT+i*SIZE//8, TOP+i*SIZE//8
        color = BORDER if i in (0, 4, 8) else GRID
        cv.line(im, (x, TOP), (x, TOP+SIZE), color)
        cv.line(im, (LEFT, y), (LEFT+SIZE, y), color)
        if i % 2 == 0:
            _text(im, LEFT-9, y+5, f'{1-i/4:g}', MUTED, .44, right=True)
            _text(im, x-8, TOP+SIZE+22, f'{i/4-1:g}', MUTED, .44)
    for x in (LEFT, LEFT+SIZE):
        for y in (TOP, TOP+SIZE):
            _line(im, (x, y), (x+(12 if x == LEFT else -12), y), DIM)
            _line(im, (x, y), (x, y+(12 if y == TOP else -12)), DIM)


def _background():
    im = np.empty((H, W, 3), dtype=np.uint8)
    im[:] = BG
    _grid(im)
    _line(im, (675,76), (675,673), BORDER)
    return im


# One immutable grid per instance. Animated geometry still redraws every sample.
BACKGROUND = _background()


def _colors(cycle, view):
    n = len(cycle.packed)
    if view == 'density':
        peak = max(2, cycle.peak)
        return [DENSITY[round(255*(v-1)/(peak-1))] if v else BLANK for v in cycle.density]
    if view == 'rgb':
        peak = max(1, max(max(p[2:]) for p in cycle.points))
        return [tuple(round(c*255/peak) for c in p[2:]) for p in cycle.points]
    span = max(1, n-1)
    return [ORDER[round(255*i/span)] for i in range(n)]


def _paths(im, cycle, colors, view, showblank, dots, markers, cursor):
    coords = [_xy(p) for p in cycle.points]
    stop = len(coords) if cursor is None else cursor
    if showblank:
        previous = _xy(cycle.previous) if cycle.previous is not None else coords[0]
        phase = travelled = 0
        for i, point in enumerate(coords):
            if not cycle.lit[i] or (i and not cycle.lit[i-1]):
                color = BLANK if i <= stop else _mix(BLANK, .36)
                phase = _dash(im, previous, point, phase, color)
                travelled += math.dist(previous, point)
                if travelled >= 54 and markers:
                    _arrow(im, point, (point[0]-previous[0], point[1]-previous[1]), color)
                    travelled = -50
            else:
                phase = travelled = 0
            previous = point
    # Dim the future first so an overlapping edge cannot hide the traced prefix.
    for future in (True, False):
        if future and cursor is None:
            continue
        for start, end in cycle.runs:
            distance = 0
            for i in range(start, end):
                p = coords[i]
                if i > start:
                    distance += math.dist(p, coords[i-1])
                arrow = distance >= 80
                if arrow:
                    distance = -70
                if (i > stop) != future:
                    continue
                color = _mix(colors[i], .28) if future else colors[i]
                if i > start or (i == 0 and cycle.lit[-1]):
                    _line(im, coords[i-1], p, color, 1 if future or dots else 2)
                    if markers and arrow:
                        prev = coords[max(start,i-2)]
                        _arrow(im, p, (p[0]-prev[0], p[1]-prev[1]), color)
                if dots or view == 'density' or start+1 == end:
                    size = min(7, 2 + cycle.density[i]//2) if view == 'density' else 2
                    cv.circle(im, p, size, color, -1, AA)
    if markers:
        badges = []
        for number, (start, _) in enumerate(cycle.runs[:32], 1):
            x, y = coords[start]
            color = colors[start] if start <= stop else _mix(colors[start], .65)
            cv.circle(im, (x,y), 5, BG, -1, AA)
            cv.circle(im, (x,y), 5, color, 2, AA)
            for dx, dy in ((19,-21), (-21,-21), (19,21), (-21,21)):
                pos = (x+dx, y+dy)
                if not (LEFT+9 < pos[0] < LEFT+SIZE-9 and TOP+9 < pos[1] < TOP+SIZE-9):
                    continue
                if all(math.dist(pos, other) > 30 for other in badges):
                    badges.append(pos)
                    cv.circle(im, pos, 13, BG, -1, AA)
                    cv.circle(im, pos, 13, color, 1, AA)
                    _text(im, pos[0]-(5 if number<10 else 9), pos[1]+5, number, WHITE, .44)
                    break
    if cursor is not None:
        pos = coords[cursor]
        cv.circle(im, pos, 11, BG, 4, AA)
        cv.circle(im, pos, 11, WHITE, 2, AA)
        cv.circle(im, pos, 4, WHITE if cycle.lit[cursor] else BLANK, -1, AA)


def _timeline(im, cycle, cursor):
    n = len(cycle.packed)
    width = W-96
    idx = np.minimum(n-1, ((np.arange(width)+.5)*n/width).astype(int))
    strip = ORDER_RGB[np.round(idx*255/max(n-1,1)).astype(int)]
    strip[~np.asarray(cycle.lit)[idx]] = BLANK
    im[711:724, LEFT:LEFT+width] = strip
    if cursor is not None:
        x = LEFT + round((width-1)*(cursor+.5)/n)
        _line(im, (x,704), (x,731), WHITE, 2)
    _text(im, LEFT, 751, '0 ms', MUTED, .5)
    _text(im, W//2-62, 751, 'SAMPLE ORDER', MUTED, .47)
    _text(im, W-48, 751, f'{1000/cycle.hz:.2f} ms', WHITE, .5, right=True)


def _sidebar(im, cycle, view, cursor, blank, source):
    x, right = 716, W-46
    n = len(cycle.packed)
    below = cycle.load >= 100
    _text(im, x, 94, 'ESTIMATED REFRESH', MUTED, .55)
    _text(im, x, 157, f'{cycle.hz:.1f} Hz', BLANK if below else LIT, 1.58, 3)
    _text(im, x, 195, f'{cycle.rate:,} pps', WHITE, .62)
    mode = f'Q {cycle.quality:g}%' if cycle.quality is not None else 'Manual'
    _text(im, right, 195, f'{mode} / Step {cycle.load:.0f}%', BLANK if below else MUTED, .53, right=True)
    _line(im, (x,216), (right,216), BORDER)
    _text(im, x, 250, f'{n:,} samples', WHITE, .72, 2)
    runs = len(cycle.runs)
    _text(im, right, 250, '1 lit run' if runs == 1 else f'{runs} lit runs', MUTED, .55, right=True)
    split = x + round((right-x)*cycle.visible/n)
    im[270:281,x:split] = LIT
    im[270:281,split:right] = BLANK
    _text(im, x, 308, f'Lit  {cycle.visible:,}', LIT)
    _text(im, right, 308, f'Blank  {n-cycle.visible:,}  ({100*(1-cycle.visible/n):.0f}%)', BLANK, right=True)
    for y, label, value in ((346,'Repeated lit samples',cycle.holds),
                            (379,'Peak per cell (64 x 64)',cycle.peak)):
        _text(im, x, y, label, MUTED, .55)
        _text(im, right, y, value, WHITE, .62, right=True)
    _line(im, (x,401), (right,401), BORDER)
    if view == 'rgb':
        _text(im, x, 437, 'RGB / normalized to peak', WHITE, .62)
    else:
        im[423:433, x:right] = LEGENDS[view]
        start, end = ('First sample','Last sample') if view == 'order' else ('1 visit',f'{max(2,cycle.peak)} visits')
        _text(im, x, 458, start, MUTED, .52)
        _text(im, right, 458, end, MUTED, .52, right=True)
    for i in range(0, 48, 14):
        _line(im, (x+i,485), (x+i+7,485), BLANK, 2)
    _text(im, x+68, 492, 'Blank travel' if blank else 'Blank travel hidden', MUTED, .56)
    _line(im, (x,515), (right,515), BORDER)
    k = cycle.runs[0][0] if cursor is None else cursor
    px, py, r, g, b = cycle.points[k]
    label = 'FIRST LIT' if cursor is None else ('LIT' if cycle.lit[k] else 'BLANK')
    _text(im, x, 550, f'{label}  #{k+1}', LIT if cycle.lit[k] else BLANK, .64, 2)
    _text(im, right, 550, f'{1000*k/cycle.rate:.3f} ms', WHITE, .56, right=True)
    _text(im, x, 588, f'X  {px/2047.5-1:+.4f}      Y  {py/2047.5-1:+.4f}', WHITE, .60)
    _text(im, x, 624, f'RGB  {r}   {g}   {b}', WHITE, .6)
    _text(im, x, 666, source.upper(), MUTED, .50)
    detail = f'{cycle.density[k]} LIT IN CELL' if view == 'density' and cycle.lit[k] else '12-BIT XYRGB'
    _text(im, right, 666, detail, MUTED, .50, right=True)


def render(cycle, state, source, view, blank, dots, markers, cursor, title, issue):
    im = BACKGROUND.copy()
    _text(im, LEFT, 40, title, WHITE, .8, 2)
    _text(im, 277, 40, '/   ' + {'order':'DRAW ORDER', 'density':'SAMPLE DENSITY', 'rgb':'POINT COLOR'}[view], LIT, .60)
    label = state[:44] + ('...' if len(state) > 44 else '')
    _text(im, W-46, 40, label, BLANK if state.startswith(('Output','Error')) else WHITE, .58, right=True)
    if cycle is None:
        _text(im, 244, 374, 'No drawing', MUTED, 1.1, 2)
        if issue.severity == 'error':
            _text(im, 716, 220, issue.code.replace('_', ' ').upper(), BLANK, .66)
            _text(im, 716, 264, issue.location, MUTED, .58)
            for i, line in enumerate(textwrap.wrap(issue.message, 31)[:4]):
                _text(im, 716, 311 + 32*i, line, WHITE, .60)
            _text(im, 716, 473, 'NEXT STEP', LIT, .55)
            for i, line in enumerate(textwrap.wrap(issue.action, 32)[:4]):
                _text(im, 716, 514 + 31*i, line, WHITE, .58)
        else:
            _text(im, 716, 285, 'SCAN PREVIEW', LIT, .66)
            _text(im, 716, 334, state[:28], WHITE, .67)
            if state == 'No geometry':
                _text(im, 716, 478, 'Connect a polygon SOP.', MUTED, .62)
            _text(im, 716, 516, 'Play the timeline to update.', MUTED, .6)
    else:
        _paths(im, cycle, _colors(cycle, view), view, blank, dots, markers, cursor)
        _sidebar(im, cycle, view, cursor, blank, source)
        _timeline(im, cycle, cursor)
    rgba = cv.cvtColor(im, cv.COLOR_RGB2RGBA)
    return cv.flip(rgba, 0)


_last = None


def onCook(scriptOp):
    global _last
    comp = scriptOp.parent()
    runtime = comp.op('runtime').module
    cycle = runtime.snapshot
    p = comp.par
    cursor = cycle.cursor(p.Playback.eval(), p.Sampleindex.eval(), absTime.seconds,
                          p.Sweepseconds.eval()) if cycle else None
    source = ('Held / ' if p.Holdpreview.eval() else '') + runtime.source
    key = (cycle, runtime.engine.status, source, p.Previewview.eval(), p.Showblank.eval(),
           p.Showpoints.eval(), p.Showorder.eval(), cursor, runtime.title, runtime.issue if cycle is None else None)
    if key != _last or scriptOp.width != W:
        started = time.perf_counter()
        image = render(*key)
        rendered = time.perf_counter()
        scriptOp.copyNumpyArray(image)
        uploaded = time.perf_counter()
        peaks = runtime._peaks
        peaks['preview'] = max(peaks['preview'], rendered - started)
        peaks['upload'] = max(peaks['upload'], uploaded - rendered)
        runtime.render_ms = (uploaded - started) * 1000 if cycle else 0.0
        _last = key


def onGetCookLevel(scriptOp):
    return CookLevel.WHEN_USED
