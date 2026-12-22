"""Build inside TouchDesigner. Supply an empty scratch COMP to build()."""

import hashlib
import json
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / 'src' / 'lasercontroller'
COMPONENT = ROOT / 'components' / 'LaserController.tox'
PREVIEW = COMPONENT.with_name('LaserPreview.tox')
MANIFEST = COMPONENT.with_name('manifest.json')
MODULES = ('ui_font', 'typography', 'checks', 'optimize', 'planner', 'geometry', 'transport', 'scan', 'qualification', 'controller', 'runtime')
CALLBACKS = ('controls', 'watch', 'frame', 'scope')
PREVIEW_MODULES = ('ui_font', 'typography', 'checks', 'optimize', 'planner', 'geometry', 'scan', 'runtime')
PREVIEW_CALLBACKS = ('watch', 'frame', 'scope')
ARTIFACTS = (COMPONENT, PREVIEW)


def manifest():
    files = [Path(__file__).resolve(), *sorted(SOURCE.rglob('*.py')), *ARTIFACTS]
    return {path.relative_to(ROOT).as_posix(): hashlib.sha256(path.read_bytes()).hexdigest()
            for path in files}


def embedded(name):
    """Resolve sibling imports as component-local DATs in the released copy."""
    path = SOURCE / (name if name in MODULES else 'callbacks/' + name)
    code = path.with_suffix('.py').read_text(encoding='utf-8')
    return re.sub(r'^from \. import (\w+)$', r"\1 = me.parent().op('\1').module", code, flags=re.M)


def _number(page, name, label, default, low, high, integer=False):
    append = page.appendInt if integer else page.appendFloat
    par = append(name, label=label)[0]
    par.min, par.max = low, high
    par.normMin, par.normMax = low, high
    par.clampMin = par.clampMax = True
    par.default = par.val = default
    return par


def _state(page):
    state = page.appendStr('State', label='Status')[0]
    state.expr = "me.op('status')[0, 1].val"
    state.readOnly = True


def _output_parameters(comp):
    output = comp.appendCustomPage('Output')
    _state(output)
    mode = output.appendMenu('Mode', label='Mode')[0]
    mode.menuNames = ['preview', 'simulate', 'device', 'monitor']
    mode.menuLabels = ['Preview only', 'Simulate offline', 'LaserCube device', 'Monitor only (no output)']
    mode.default = mode.val = 'preview'
    mode.help = 'Use Monitor only for a status check. It has no data socket. Preview and simulation are offline.'
    address = output.appendStr('Laserip', label='Device IPv4')[0]
    address.default = address.val = '192.168.1.1'
    address.enableExpr = "me.par.Mode.eval() in ('device', 'monitor')"
    rate = _number(output, 'Rate', 'Sample Rate (pps)', 35000, 1000, 35000, True)
    rate.help = 'A connected device must report support for this rate.'
    connect = output.appendPulse('Connect', label='Connect / Monitor')[0]
    connect.startSection = True
    connect.enableExpr = "me.par.Mode.eval() in ('device', 'monitor') and me.par.Phase.eval() == 'Offline'"
    connect.help = 'Request device information only. Stop disconnects.'
    start = output.appendPulse('Start', label='Start / Arm')[0]
    start.enableExpr = ("me.par.Mode.eval() == 'simulate' or (me.par.Mode.eval() == 'device' "
                        "and me.par.Phase.eval() == 'Monitoring' and me.par.Blocker.eval() == '—')")
    start.help = 'Starts simulation, or requests physical output after a separate device check.'
    output.appendPulse('Stop', label='Stop / Disconnect')


def _device(comp):
    page = comp.appendCustomPage('Device')
    table = _node(comp, 'tableDAT', 'telemetry', -80, -1470)
    table.clear()
    table.appendRow(('field', 'value'))
    for i, (name, label) in enumerate(comp.op('controller').module.DEVICE_FIELDS, 1):
        table.appendRow((name.lower(), 'Offline' if i == 1 else '—'))
        par = page.appendStr(name, label=label)[0]
        par.expr = f"me.op('telemetry')[{i}, 1].val"
        par.readOnly = True
        par.startSection = name in ('Currentrate', 'Interlock', 'Replyage')
    assert table[0, 0].val == 'field' and table[1, 0].val == 'phase'
    output = _node(comp, 'outDAT', 'device', 370, -1470)
    output.par.label = 'Device Status'
    output.par.connectorder = 4
    output.inputConnectors[0].connect(table)
    summary = _node(comp, 'tableDAT', 'session_report', -80, -1700)
    session = _node(comp, 'outDAT', 'session', 370, -1700)
    session.par.label = 'Session Report'
    session.par.connectorder = 5
    session.inputConnectors[0].connect(summary)


def _optimization(page):
    simplify = page.appendToggle('Simplify', label='Simplify Paths')[0]
    simplify.default = simplify.val = True
    simplify.startSection = True
    simplify.help = 'Remove redundant vertices after duplicate edges. Protect endpoints, corners and color changes.'
    tolerance = _number(page, 'Tolerance', 'XY Tolerance', .003, 0, .05)
    tolerance.enableExpr = 'me.par.Simplify.eval()'
    tolerance.help = 'Maximum deviation in transformed XY units. The field runs from -1 to +1.'
    order = page.appendToggle('Optimizeorder', label='Optimize Draw Order')[0]
    order.default = order.val = True
    order.help = 'Shorten blank travel around the full cycle. Turn off to use the original greedy order.'
    retrace = page.appendToggle('Retrace', label='Draw Back and Forth')[0]
    retrace.default = retrace.val = True
    retrace.help = 'Draw the route forward, then in reverse. This removes the dark return trip between drawings.'


def _parameters(comp, preview_only):
    if not preview_only:
        _output_parameters(comp)
    preview = comp.appendCustomPage('Preview')
    if preview_only:
        _state(preview)
    view = preview.appendMenu('Previewview', label='View')[0]
    view.menuNames = ['order', 'density', 'rgb']
    view.menuLabels = ['Draw order', 'Sample density', 'Point color']
    view.default = view.val = 'order'
    playback = preview.appendMenu('Playback', label='Trace')[0]
    playback.menuNames = ['full', 'sweep', 'inspect']
    playback.menuLabels = ['Full drawing', 'Slow sweep', 'Inspect sample']
    playback.default = playback.val = 'full'
    hold = preview.appendToggle('Holdpreview', label='Freeze Preview')[0]
    hold.help = ('Hold this drawing and its metrics while the input changes.' if preview_only else
                 'Hold this drawing for inspection. Geometry and output keep updating.')
    duration = _number(preview, 'Sweepseconds', 'Seconds per Sweep', 5., .5, 30)
    duration.enableExpr = "me.par.Playback.eval() == 'sweep'"
    index = _number(preview, 'Sampleindex', 'Sample Index', 1, 1, 20000, True)
    index.enableExpr = "me.par.Playback.eval() == 'inspect'"
    index.help = 'One-based index in the complete drawing, including blank samples.'
    for name, label, default in [('Showblank', 'Blank Travel', True),
                                  ('Showorder', 'Run Numbers and Arrows', True),
                                  ('Showpoints', 'Sample Dots', False)]:
        par = preview.appendToggle(name, label=label)[0]
        par.default = par.val = default
        par.startSection = name == 'Showblank'
    geo = comp.appendCustomPage('Geometry')
    _number(geo, 'Scale', 'Scale', .5, .001, 2)
    _number(geo, 'Rotate', 'Rotation (degrees)', 0., -180, 180)
    _number(geo, 'Offsetx', 'Offset X', 0., -1, 1)
    _number(geo, 'Offsety', 'Offset Y', 0., -1, 1)
    intensity = _number(geo, 'Intensity', 'Intensity', .05, 0, 1)
    intensity.startSection = True
    color = geo.appendToggle('Pointcolor', label='Use Point Color (Cd)')[0]
    color.default = color.val = True
    sampling = comp.appendCustomPage('Sampling')
    if preview_only:
        _number(sampling, 'Rate', 'Sample Rate (pps)', 35000, 1000, 35000, True)
    auto = sampling.appendToggle('Autostep', label='Auto Step')[0]
    auto.default = auto.val = True
    quality = _number(sampling, 'Quality', 'Quality (%)', 70., 0, 100)
    quality.enableExpr = 'me.par.Autostep.eval()'
    quality.help = 'Higher values favor detail. Lower values favor faster redraws.'
    _number(sampling, 'Litstep', 'Lit Step', .022, .004, .04).enableExpr = 'not me.par.Autostep.eval()'
    _number(sampling, 'Blankstep', 'Blank Step', .03, .008, .10).enableExpr = 'not me.par.Autostep.eval()'
    _number(sampling, 'Cornerhold', 'Maximum Corner Hold', 4, 1, 10, True)
    _number(sampling, 'Redadvance', 'Red Delta (samples)', 2, 0, 16, True)
    before = _number(sampling, 'Darkbefore', 'Dark Hold Before Line (samples)', 16, 1, 60, True)
    before.help = 'Raise this if light streaks along a blank path where it reaches the next line.'
    after = _number(sampling, 'Darkafter', 'Dark Hold After Line (samples)', 12, 1, 60, True)
    after.help = 'Raise this if light streaks along a blank path where it leaves a line.'
    _number(sampling, 'Overlap', 'Loop Seam Overlap', 0, 0, 5, True)
    dedup = sampling.appendToggle('Dedup', label='Remove Duplicate Edges')[0]
    dedup.default = dedup.val = True
    _optimization(sampling)
    diag = comp.appendCustomPage('Diagnostics')
    fields = [('Contours', 'Contours'), ('Samples', 'Path Samples')]
    if not preview_only:
        fields.extend([('Packets', 'Packets Sent'), ('Drawings', 'Drawings Sent'),
                       ('Buffer', 'Free / Capacity')])
    fields.extend([
        ('Cyclesamples', 'Preview Cycle Samples'), ('Litsamples', 'Lit Samples'),
        ('Blanksamples', 'Blank Samples'), ('Estimatedhz', 'Estimated Refresh (Hz)'),
        ('Activelit', 'Planned Lit Step'), ('Activeblank', 'Planned Blank Step'), ('Deviceload', 'Device Rate / Queue'),
        ('Sourceprims', 'Input Primitives'), ('Vertices', 'Input Vertices'),
        ('Removededges', 'Removed Edges'), ('Spacingload', 'Live Spacing Load (%)'),
        ('Severity', 'Input Validation'), ('Issue', 'Finding'), ('Location', 'Location'), ('Fix', 'Next Step'),
        ('Simplified', 'Vertices Simplified'), ('Plannedvertices', 'Planned Vertices'),
        ('Blanktravel', 'Preview Blank Distance')
    ])
    status = comp.op('status')
    status.appendRow(('State', 'No geometry'))
    for index, (name, label) in enumerate(fields, 1):
        status.appendRow((label, '—' if name in ('Buffer', 'Estimatedhz') else 0))
        par = diag.appendStr(name, label=label)[0]
        par.expr = f"me.op('status')[{index}, 1].val"
        par.readOnly = True
        par.startSection = name in ('Cyclesamples', 'Sourceprims', 'Severity', 'Simplified')
    version = diag.appendStr('Version', label='Version')[0]
    version.default = version.val = re.search(
        r"__version__ = '([^']+)'", (SOURCE / '__init__.py').read_text(encoding='utf-8')
    )[1]
    version.readOnly = True


def _node(parent, kind, name, x, y):
    node = parent.create(kind, name)
    node.nodeX, node.nodeY = x, y
    return node


def _callback(comp, name, kind, x, **params):
    node = _node(comp, kind, name, x, -480)
    node.par.active = False
    node.par.executeloc = 'here'
    node.par.language = 'python'
    node.text = embedded(name)
    for key, value in params.items():
        setattr(node.par, key, value)
    node.par.active = True
    return node


def _metrics(comp, order):
    counts = _node(comp, 'constantCHOP', 'counts', -80, -1010)
    names = comp.op('scan').module.metrics(None)
    counts.seq.const.numBlocks = len(names)
    for index, name in enumerate(names):
        setattr(counts.par, f'const{index}name', name)
        setattr(counts.par, f'const{index}value', 0)
    output = _node(comp, 'outCHOP', 'metrics', 370, -1010)
    output.par.label = 'Diagnostics'
    output.par.connectorder = order
    output.inputConnectors[0].connect(counts)


def create_controller(host, preview_only=False):
    name = 'LaserPreview' if preview_only else 'LaserController'
    comp = _node(host, 'baseCOMP', name, 1800 if preview_only else 0, 0)
    source = _node(comp, 'inSOP', 'in1', -400, 0)
    source.par.label = 'Polygon Geometry'
    if not preview_only:
        output = _node(comp, 'outSOP', 'out1', 400, 0)
        output.par.label = 'Source Geometry'
        output.inputConnectors[0].connect(source)
    status = _node(comp, 'tableDAT', 'status', 0, 0)
    status.clear()
    _parameters(comp, preview_only)
    for i, name in enumerate(PREVIEW_MODULES if preview_only else MODULES):
        node = _node(comp, 'textDAT', name, -520 + 260*i, -240)
        node.par.language = 'python'
        node.text = embedded(name)
    _metrics(comp, 1 if preview_only else 2)
    report = _node(comp, 'tableDAT', 'report', -80, -1240)
    validation = _node(comp, 'outDAT', 'validation', 370, -1240)
    validation.par.label = 'Geometry Validation'
    validation.par.connectorder = 2 if preview_only else 3
    validation.inputConnectors[0].connect(report)
    if not preview_only:
        _device(comp)
        _callback(comp, 'controls', 'parameterexecuteDAT', -260, op='..',
                  pars='Connect Start Stop Mode Laserip Rate', builtin=False, onpulse=True, valuechange=True)
    _callback(comp, 'watch', 'opexecuteDAT', 0, op='..', destroy=True, wirechange=True, flagchange=True)
    _callback(comp, 'frame', 'executeDAT', 260, frameend=True, exit=True,
              start=True, playstatechange=True, projectpresave=True)
    code = _node(comp, 'textDAT', 'scope', -460, -780)
    code.par.language = 'python'
    code.text = embedded('scope')
    image = comp.create('scriptTOP', 'scan_image', initialize=False)
    image.nodeX, image.nodeY = -80, -780
    image.par.callbacks = 'scope'
    image.par.resolutionw, image.par.resolutionh = 1152, 768
    top = _node(comp, 'outTOP', 'preview', 370, -780)
    top.par.label = 'Scan Preview'
    top.par.connectorder = 0 if preview_only else 1
    top.inputConnectors[0].connect(image)
    comp.par.opviewer = './preview'
    comp.nodeWidth, comp.nodeHeight = 450, 300
    comp.viewer = True
    comp.currentPage = 'Preview' if preview_only else 'Output'
    comp.op('runtime').module.tick(comp)
    return comp


def build(host):
    if host.children:
        raise ValueError('Build requires an empty scratch COMP')
    comp = create_controller(host)
    assert comp.par.Mode.eval() == 'preview' and comp.par.State.eval() == 'No geometry'
    assert not comp.errors(recurse=True), comp.errors(recurse=True)
    comp.save(str(COMPONENT), createFolders=True)
    viewer = create_controller(host, preview_only=True)
    assert viewer.par.State.eval() == 'No geometry'
    assert not viewer.errors(recurse=True), viewer.errors(recurse=True)
    viewer.save(str(PREVIEW), createFolders=True)
    MANIFEST.write_text(json.dumps(manifest(), indent=2) + '\n', encoding='utf-8')
    return tuple(str(path) for path in ARTIFACTS)
