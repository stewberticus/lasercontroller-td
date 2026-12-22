"""Each runtime DAT owns a controller or a standalone, offline scan plan."""

import time
from collections import deque
from datetime import datetime

from . import checks
from . import geometry
from . import planner
from . import scan


controller_dat = me.parent().op('controller')
controller = controller_dat.module if controller_dat is not None else None
engine = controller.Controller(background=True) if controller else scan.Plan()
title = 'LaserController' if controller else 'LaserPreview'
snapshot = None
source = ''
render_ms = 0.0
_published = None
_validation = None
_device = None
_session_key = None
issue = checks.WAITING
source_counts = (0, 0)
_cache = geometry.ContourCache()
_last_end = _last_entered = None
_status_values = None
_peaks = dict(outside=0., input=0., controller=0., display=0., preview=0., upload=0., frame=0.)
_next_stats = 0.


# Persist through Stop and reconnect, with no file writes on the frame thread.
_history = deque(maxlen=64)
_event_id = 0
_last_event = None
_display_error = ''
_report_error = ''
_live_state = 'Idle'
_last_fault = None


def _record_event(state, detail):
    global _event_id
    _event_id += 1
    stamp = datetime.now().isoformat(timespec='milliseconds')
    metrics = engine.device_metrics()
    phase = engine.phase
    queue = engine.capacity - engine.free if engine.connected else 'unknown'
    age = metrics.get('feedbackms', -1)
    if engine.report and engine.report.end is not None and engine.reason:
        phase = engine.report.last_phase
        if engine.report.final_queue is not None:
            queue = engine.report.final_queue
        if engine.report.final_feedback_ms is not None:
            age = engine.report.final_feedback_ms
    event = (f'{stamp} | {phase} | {state} | {detail[:240]} | '
             f'prims={source_counts[0]} vertices={source_counts[1]} '
             f'queued={queue} feedback_ms={age:.1f}')
    _history.append((f'event_{_event_id}', event))
    return event


def _observe():
    global _last_event, _live_state, _last_fault
    report = engine.report
    if engine.error:
        state = 'Fault'
    elif engine.enabled and engine.repeat is None:
        state = 'Blackout'
    elif engine.repeat and issue.severity == 'warning' and not engine.reason:
        state = 'Degraded'
    else:
        state = engine.phase
    _live_state = state
    detail = engine.status
    if report and report.end is not None and engine.phase == 'Offline' and engine.reason:
        detail = report.reason
    empty = report.empty if report else 0
    key = (report, state, detail, issue.code, issue.primitive, issue.vertex, empty)
    if key != _last_event:
        first_fault = state == 'Fault' and (not _last_event or _last_event[:2] != key[:2])
        _last_event = key
        event = _record_event(state, f'{detail} | empty_reports={empty} | '
                                    f'{issue.code} {issue.location} {issue.message}')
        if first_fault:
            _last_fault = event


def _findings(owner):
    global issue
    cycle = engine.repeat
    problem = engine.problem
    if problem is None and engine.error:
        problem = checks.Issue('error', 'runtime', engine.status, 'Check the input SOP and controller status.')
    if problem is None and not cycle and owner.inputs and not engine.error:
        if controller and engine.session and engine.session.mode == 'monitor':
            problem = checks.Issue('info', 'monitor', 'Monitor only', 'Geometry is ignored in this mode.')
        elif not _cache.warnings:
            problem = checks.Issue('info', 'empty', 'Input has no primitives', 'Provide polygon lines or loops.')
    issues = checks.report(problem, cycle, engine.removed)
    if _cache.warnings and not engine.error:
        issues = tuple(_cache.warnings) + tuple(i for i in issues if i not in (checks.OK, checks.WAITING))
    issue = issues[0]
    return issues


def _validate(owner, issues):
    global _validation
    cycle = engine.repeat
    load = round(cycle.load, 2) if cycle else 0
    rows = checks.rows(issues, *source_counts, engine.removed, load)
    if rows != _validation:
        table = owner.op('report')
        table.clear()
        for row in rows:
            table.appendRow(row)
        _validation = rows
    return [str(source_counts[0]), str(source_counts[1]), str(engine.removed), str(load),
            issue.severity, issue.message, issue.location or '—', issue.action or '—']


def diagnostics():
    mode = engine.session.mode if controller and engine.enabled else None
    data = scan.metrics(snapshot, plan_ms=engine.plan_ms, render_ms=render_ms,
                        connected=bool(controller and engine.connected), simulated=mode == 'simulate',
                        error=engine.error)
    if controller:
        data.update(engine.device_metrics())
    return data


def _publish(owner, data):
    """Avoid dirtying downstream CHOPs when the trace and live readings are unchanged."""
    global _published
    values = tuple(data.values())
    if _published != values:
        counts = owner.op('counts')
        for i, value in enumerate(values):
            if _published is None or value != _published[i]:
                setattr(counts.par, f'const{i}value', value)
        _published = values


def _session(owner):
    """Update once a second and on state changes. Preserve the last run after stop."""
    global _session_key, _next_stats
    report = engine.report
    key = (report, engine.phase, report.result if report else None, _display_error)
    now = engine.clock()
    if key == _session_key and now < _next_stats:
        return
    table = owner.op('session_report')
    table.clear()
    table.appendRow(('field', 'value'))
    table.appendRow(('version', owner.par.Version.eval()))
    if report:
        for row in report.rows(now):
            table.appendRow(row)
        report.next_update = now + 1
    else:
        table.appendRow(('result', 'Idle'))
    for stage, seconds in _peaks.items():
        table.appendRow(('max_' + stage + '_ms', round(seconds * 1000, 3)))
    table.appendRow(('live_state', _live_state))
    table.appendRow(('last_fault', _last_fault or '—'))
    table.appendRow(('display_error', _display_error or '—'))
    for row in _history:
        table.appendRow(row)
    _next_stats = now + 1
    _session_key = key


def _display(owner):
    global _display_error, _report_error, _session_key
    issues = _findings(owner)
    if controller:
        _observe()
    # Only isolate publication failures. Input, control and sender faults still stop.
    try:
        _publish_display(owner, issues)
    except Exception as exc:
        detail = f'{type(exc).__name__} {exc}'[:240]
        if detail != _display_error:
            _display_error = detail
            print(title, 'diagnostics unavailable', detail)
            if controller:
                _record_event('Display error', detail)
    else:
        if _display_error:
            _display_error = ''
            if controller:
                _record_event('Display recovered', '')
    if controller:
        try:
            _session(owner)
        except Exception as exc:
            detail = str(exc)[:240]
            if detail != _report_error:
                print(title, 'session report unavailable', detail)
                _record_event('Report error', detail)
            _report_error = detail
            _session_key = None
        else:
            _report_error = ''


def _publish_display(owner, issues):
    global snapshot, source, render_ms, _device, _status_values
    status = owner.op('status')
    cycle = engine.started or engine.repeat
    if cycle is None or snapshot is None or not owner.par.Holdpreview.eval():
        snapshot = cycle
        source = 'Sender' if engine.started else 'Repeat plan'
    if snapshot is None:
        render_ms = 0.0
    data = diagnostics()
    _publish(owner, data)
    label = engine.status
    if issue.severity == 'warning' and engine.repeat:
        label = 'Degraded / ' + label
    values = [label, str(len(engine.paths)), str(len(engine.samples))]
    if controller:
        values.extend((str(engine.messages), str(engine.frames),
                       f'{engine.free} / {engine.capacity}' if engine.capacity else '—'))
        readings = engine.device_values()
        if readings != _device:
            table = owner.op('telemetry')
            for i, value in enumerate(readings):
                if _device is None or value != _device[i]:
                    table[i+1, 1] = value
            _device = readings
    values.extend((
        str(data['samples']), str(data['lit']), str(data['blank']),
        f"{data['refreshhz']:.2f}" if snapshot else '—',
        f"{data['litstep']:.5f}" if snapshot else '—',
        f"{data['blankstep']:.5f}" if snapshot else '—',
        f"{data['ratepct']:.1f}% rate / {data['bufferpct']:.1f}% queued" if data['connected'] else '—',
    ))
    values.extend(_validate(owner, issues))
    values.extend((str(engine.simplified), str(engine.vertices),
                   f'{snapshot.blank_travel:.4f}' if snapshot else '—'))
    # Reading a DAT cell after each write forced a fresh cook for each row.
    # This runtime is the only writer. Compare with the last published batch.
    for row, value in enumerate(values):
        if _status_values is None or _status_values[row] != value:
            status[row, 1] = value
    _status_values = values


def stop(owner, reason='Stopped', *, error=False, problem=None):
    global source_counts
    if problem is None:
        source_counts = (0, 0)
    _cache.key = None
    _cache.warnings = []
    engine.stop(reason, error=error)
    engine.problem = problem
    if owner is not None and owner.valid and owner.op('status') is not None:
        _display(owner)


def tick(owner, start=False, *, connect=False):
    global source_counts, _last_end, _last_entered
    entered = time.perf_counter()
    try:
        if owner.bypass or not owner.allowCooking or not owner.time.play:
            stop(owner, 'Paused')
            return
        mode = owner.par.Mode.eval() if controller else 'preview'
        sop = owner.op('in1') if mode != 'monitor' and owner.inputs else None
        if sop is None and (mode not in ('device', 'monitor') or
                            (mode == 'device' and engine.phase in
                             ('Configuring', 'Verifying', 'Enabling', 'Streaming'))):
            stop(owner, 'No geometry')
            return
        source_counts = (sop.numPrims, sop.numVertices) if sop is not None else (0, 0)
        par = owner.par
        if mode == 'monitor':
            paths = []
            _cache.key = None
            _cache.warnings = []
            tuning = planner.Tuning(dac_rate=par.Rate.eval())
        else:
            transform = geometry.Transform(
                scale=par.Scale.eval(), intensity=par.Intensity.eval(), rotate=par.Rotate.eval(),
                x=par.Offsetx.eval(), y=par.Offsety.eval(), point_color=par.Pointcolor.eval(),
            )
            tuning = planner.Tuning(
                dac_rate=par.Rate.eval(), auto_step_size=par.Autostep.eval(),
                quality=par.Quality.eval(), lit_step_norm=par.Litstep.eval(),
                blank_step_norm=par.Blankstep.eval(), edge_dedup_eps=.002 if par.Dedup.eval() else 0,
                max_corner_hold=par.Cornerhold.eval(), closed_loop_seam_overlap=par.Overlap.eval(),
                simplify_tolerance=par.Tolerance.eval() if par.Simplify.eval() else 0,
                red_off_advance=par.Redadvance.eval(), retrace=bool(par.Retrace.eval()),
                optimize_order=par.Optimizeorder.eval(),
                # No stationary lit samples at the ends of open paths. The
                # earlier sender proved on hardware that they show as bright
                # dots, which also jump when a path changes drawing direction.
                preblank_off_samples=0, postblank_on_samples=0,
                # The mirrors and the beam switch lag the samples. Wait in the
                # dark at both ends of a blank so neither lag lights the travel.
                preblank_on_samples=par.Darkbefore.eval(),
                postblank_off_samples=par.Darkafter.eval(),
            )
            if sop is not None and sop.errors():
                _cache.key = None
                _cache.warnings = [checks.Issue('warning', 'sop_error', 'Invalid input SOP',
                                                'Resolve errors on the upstream SOP.')]
                paths = []
            else:
                paths = _cache.read(sop, transform)
        prepared = time.perf_counter()
        if controller:
            settings = controller.Settings(mode, par.Laserip.eval().strip(), tuning)
            previous = engine.report
            engine.tick(paths, settings, start, connect=connect)
            if previous is not engine.report:
                _peaks.update(dict.fromkeys(_peaks, 0.))
                _last_end = None
            if _last_end is not None:
                _peaks['frame'] = max(_peaks['frame'], entered - _last_entered)
                _peaks['outside'] = max(_peaks['outside'], entered - _last_end)
            _peaks['input'] = max(_peaks['input'], prepared - entered)
            _peaks['controller'] = max(_peaks['controller'], time.perf_counter() - prepared)
        else:
            engine.update(paths, tuning)
        displaying = time.perf_counter()
        _display(owner)
        _last_entered = entered
        _last_end = time.perf_counter()
        _peaks['display'] = max(_peaks['display'], _last_end - displaying)
    except checks.Invalid as exc:
        stop(owner, 'Error / ' + exc.issue.message, error=True, problem=exc.issue)
    except Exception as exc:
        stop(owner, 'Error / ' + str(exc), error=True)
