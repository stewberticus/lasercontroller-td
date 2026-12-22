"""TouchDesigner smoke checks. Call each step on a separate frame while playing."""

from pathlib import Path
import runpy
from tempfile import TemporaryDirectory
from shutil import copyfile

ROOT = Path(__file__).resolve().parents[1]


def _instances(host):
    return host.op('Alpha'), host.op('nested/Beta')


def _engine(comp):
    return comp.op('runtime').module.engine


def _check_channels(comp, out):
    runtime = comp.op('runtime').module
    values = {c.name: c.eval() for c in out.chans()}
    expected = runtime.diagnostics()
    assert list(values) == list(expected), values
    for name, value in expected.items():
        if name != 'renderms':  # Published at the frame end following a TOP cook.
            assert abs(values[name] - value) < .001, (name, values[name], value)
    assert values['connected'] == 0
    assert values['valid'] == (runtime.snapshot is not None)
    if runtime.snapshot:
        assert values['planms'] > 0
        assert values['samples'] == values['lit'] + values['blank']
        assert 0 < values['loadpct'] <= 100
    return values


def _check_viewer(host):
    viewer = host.op('nested/Inspector')
    _check_channels(viewer, host.op('nested/numbers'))
    assert host.op('nested/display').width == 1152
    return viewer.op('runtime').module.snapshot


def _report(host):
    for comp in _instances(host):
        print(comp.path, comp.par.Mode.eval(), comp.par.State.eval(),
              comp.par.Samples.eval(), comp.par.Packets.eval())
    assert not host.errors(recurse=True), host.errors(recurse=True)
    assert not host.warnings(recurse=True), host.warnings(recurse=True)


def load(host):
    assert not host.children, 'Use an empty scratch COMP'
    nested = host.create('baseCOMP', 'nested')
    with TemporaryDirectory() as folder:
        path = Path(folder) / 'LaserController.tox'
        copyfile(ROOT / 'components' / path.name, path)
        for owner, name in ((host, 'Alpha'), (nested, 'Beta')):
            comp = owner.loadTox(str(path))
            comp.name = name
            assert comp.currentPage.name == 'Output'
            assert comp.par.Mode.eval() == 'preview'
            assert comp.par.Laserip.eval() == '192.168.1.1'
            assert comp.par.Redadvance.eval() == 2
            assert (comp.par.Darkbefore.eval(), comp.par.Darkafter.eval()) == (16, 12)
            assert comp.par.Retrace.eval()
            assert _engine(comp).link is None
            for dat in comp.children:
                if dat.isDAT and hasattr(dat.par, 'file'):
                    assert not dat.par.file.eval() and not dat.par.syncfile.eval(), dat.path
            circle = owner.create('circleSOP', 'source')
            circle.par.type = 'poly'
            comp.inputConnectors[0].connect(circle)
            diagnostics = owner.create('nullCHOP', 'diagnostics')
            diagnostics.inputConnectors[0].connect(comp.outputConnectors[2])
        path = Path(folder) / 'LaserPreview.tox'
        copyfile(ROOT / 'components' / path.name, path)
        viewer = nested.loadTox(str(path))
        viewer.name = 'Inspector'
        assert viewer.currentPage.name == 'Preview'
        assert not {'Mode', 'Start', 'Stop', 'Laserip'}.intersection(p.name for p in viewer.customPars)
        assert all(viewer.op(name) is None for name in ('controller', 'transport', 'controls'))
        viewer.inputConnectors[0].connect(nested.op('source'))
        viewer.par.Scale = .75
        for index, (kind, name) in enumerate([('nullTOP', 'display'), ('nullCHOP', 'numbers')]):
            out = nested.create(kind, name)
            out.inputConnectors[0].connect(viewer.outputConnectors[index])
    a, b = _instances(host)
    assert _engine(a) is not _engine(b)
    a.par.Scale = .25
    b.par.Scale = .75
    _report(host)


def _pixels(comp):
    comp.op('scan_image').cook(force=True)
    top = comp.op('preview')
    top.cook(force=True)
    image = top.numpyArray()
    assert image.shape == (768, 1152, 4)
    assert image[:, :, :3].max() > .5
    return image.copy()


def simulate(host):
    a, b = _instances(host)
    _report(host)
    assert 0 < int(a.par.Samples.eval()) < int(b.par.Samples.eval())
    viewer = host.op('nested/Inspector')
    assert _check_viewer(host).packed == _engine(b).repeat.packed
    shared = _check_channels(b, host.op('nested/diagnostics'))
    assert shared['simulated'] == shared['error'] == 0
    for name, value in shared.items():
        if name not in ('planms', 'renderms'):
            assert host.op('nested/numbers')[name].eval() == value, name
    _pixels(viewer)
    viewer.par.Holdpreview = True
    viewer.par.Scale = .3
    viewer.par.Quality = 60
    for comp in (a, b):
        assert comp.par.State.eval() == 'Preview'
        assert comp.op('out1').numPoints == 40
        assert _engine(comp).link is None
        _pixels(comp)
    for comp in (a, b):
        comp.par.Mode = 'simulate'
        assert comp.par.Mode.eval() == 'simulate'
        comp.par.Start.pulse()


def disconnect(host):
    a, b = _instances(host)
    _report(host)
    for comp in (a, b):
        assert comp.par.State.eval() == 'Simulating'
        assert int(comp.par.Packets.eval()) > 0
        rt = comp.op('runtime').module
        assert rt.snapshot is rt.engine.started
    assert _check_channels(a, host.op('diagnostics'))['simulated'] == 1
    assert _check_channels(b, host.op('nested/diagnostics'))['simulated'] == 1
    viewer = host.op('nested/Inspector')
    held = _check_viewer(host)
    assert host.op('nested/numbers')['renderms'].eval() > 0
    assert host.op('nested/numbers')['qualitypct'].eval() == 70
    assert held.packed == _engine(b).repeat.packed
    assert held.packed != _engine(viewer).repeat.packed
    viewer.inputConnectors[0].disconnect()
    a.inputConnectors[0].disconnect()


def reconnect(host):
    a, b = _instances(host)
    _report(host)
    assert _engine(a).link is None and not _engine(a).pending and not _engine(a).samples
    assert _engine(b).enabled
    assert a.op('runtime').module.snapshot is None
    assert int(a.par.Cyclesamples.eval()) == 0
    assert _check_viewer(host) is None
    assert not any(_check_channels(a, host.op('diagnostics')).values())
    assert not any(c.eval() for c in host.op('nested/numbers').chans())
    viewer = host.op('nested/Inspector')
    viewer.par.Holdpreview = False
    viewer.inputConnectors[0].connect(host.op('nested/source'))
    a.inputConnectors[0].connect(host.op('source'))
    b.par.Stop.pulse()


def check(host):
    a, b = _instances(host)
    _report(host)
    cycle = _check_viewer(host)
    assert host.op('nested/numbers')['qualitypct'].eval() == 60
    assert _check_channels(b, host.op('nested/diagnostics'))['simulated'] == 0
    assert 0 < len(cycle.packed) < len(_engine(b).repeat.packed)
    for comp in (a, b):
        assert _engine(comp).link is None and not _engine(comp).enabled
        assert comp.par.State.eval().startswith('Disarmed')
        assert int(comp.par.Samples.eval()) > 0
    print('Standalone import, rename, nesting, simulation, input loss and stop passed')


def budget(host):
    """Exercise the same parallel-line fixture as tests/test_budget.py with native SOPs."""
    stage = host.create('baseCOMP', 'Budget')
    components = []
    for name, index in [('LaserPreview', 1), ('LaserController', 2)]:
        comp = stage.loadTox(str(ROOT / 'components' / (name + '.tox')))
        out = stage.create('nullCHOP', name + '_metrics')
        out.inputConnectors[0].connect(comp.outputConnectors[index])
        report = stage.create('nullDAT', name + '_report')
        report.inputConnectors[0].connect(comp.outputConnectors[index + 1])
        components.append((comp, out))

    for count in (6, 12):
        paths = stage.create('mergeSOP', 'paths' + str(count))
        for i in range(count):
            line = stage.create('lineSOP', f'line{count}_{i}')
            line.par.pax, line.par.pbx = -.8, .8
            line.par.pay = line.par.pby = .8 - 1.6 * i / (count - 1)
            line.outputConnectors[0].connect(paths)
        for comp, out in components:
            comp.inputConnectors[0].disconnect()
            comp.inputConnectors[0].connect(paths)
            comp.par.Quality = 70
            comp.par.Scale = 1
            runtime = comp.op('runtime').module
            runtime.tick(comp)
            values = _check_channels(comp, out)
            print(comp.name, count, 'lines', values['samples'], 'samples', values['refreshhz'], 'Hz')
            assert values['runs'] == count and values['qualitypct'] == 70, values
            assert (values['loadpct'] >= 100) == (count == 12) and not values['error'], values
            report = stage.op(comp.name + '_report')
            assert report[1, 1].val == ('spacing_limit' if count == 12 else 'ready'), report.text
            assert abs(float(report[1, 9].val) - values['loadpct']) < .01
        assert _engine(components[0][0]).repeat.packed == _engine(components[1][0]).repeat.packed

    for comp, out in components:
        runtime = comp.op('runtime').module
        comp.par.Autostep = False
        runtime.tick(comp)
        values = _check_channels(comp, out)
        assert values['qualitypct'] == 0 and values['litstep'] > 0
        comp.par.Holdpreview = True
        comp.par.Scale = 2  # Clip the crossing lines to the field.
        runtime.tick(comp)
        values = _check_channels(comp, out)
        assert values['error'] == 0 and values['valid'] == 1 and values['samples'] > 0, values
        report = stage.op(comp.name + '_report')
        assert report[1, 1].val == 'bounds' and report[1, 2].val == report[1, 3].val == '0'
        assert comp.par.Location.eval() == 'Primitive 0, vertex 0'
        assert 'Scale' in comp.par.Fix.eval()
        comp.par.Holdpreview = False
        comp.par.Scale = 1
        comp.par.Autostep = True
        runtime.tick(comp)
        values = _check_channels(comp, out)
        assert values['valid'] == 1 and values['error'] == 0 and values['loadpct'] >= 100
        assert report[1, 1].val == 'spacing_limit'
    _report(host)


def device_setup(host, test_rate=6000):
    """Use a fresh nested controller so none of the user's links are affected."""
    stage = host.create('baseCOMP', 'offline_receiver')
    comp = stage.loadTox(str(ROOT / 'components' / 'LaserController.tox'))
    comp.inputConnectors[0].connect(stage.create('lineSOP', 'line'))
    assert comp.par.Mode.eval() == 'preview' and comp.par.Phase.eval() == 'Offline'
    assert len(comp.outputConnectors) == 6
    for name, kind, index in [('info', 'nullDAT', 4), ('metrics', 'nullCHOP', 2), ('report', 'nullDAT', 5)]:
        stage.create(kind, name).inputConnectors[0].connect(comp.outputConnectors[index])
    receiver = runpy.run_path(str(ROOT / 'tools' / 'soak_receiver.py'))['RealtimeReceiver']
    _engine(comp).open_monitor = lambda address: receiver()
    _engine(comp).open_device = lambda address: receiver()
    comp.par.Laserip = 'offline.invalid'
    # The control-path smoke test tolerates slower development hosts. Run a
    # separate real-time check at the intended rate before qualification.
    comp.par.Rate = test_rate
    comp.par.Mode = 'monitor'


def device_connect(host):
    comp = host.op('offline_receiver/LaserController')
    assert comp.par.Laserip.eval() == 'offline.invalid' and _engine(comp).link is None
    comp.par.Connect.pulse()


def _session_report(stage):
    table = stage.op('report')
    assert table[0, 0].val == 'field' and table[0, 1].val == 'value'
    return {table[i, 0].val: table[i, 1].val for i in range(1, table.numRows)}


def monitor_stop(host):
    stage = host.op('offline_receiver')
    comp = stage.op('LaserController')
    link = _engine(comp).link
    assert comp.par.Mode.eval() == 'monitor' and not comp.par.Start.enable
    assert comp.par.Phase.eval() == 'Monitoring', comp.par.State.eval()
    assert comp.par.Blocker.eval() == 'Monitor only'
    assert link.commands and all(cmd == bytes([0x77]) for cmd in link.commands)
    assert not link.output and not link.packets
    assert _session_report(stage)['mode'] == 'monitor'
    comp.par.Stop.pulse()


def monitor_check(host):
    stage = host.op('offline_receiver')
    comp = stage.op('LaserController')
    report = _session_report(stage)
    assert report['result'] == 'Stopped' and report['mode'] == 'monitor', report
    assert int(report['info_replies']) > 0 and report['samples_sent'] == report['packets_sent'] == '0'
    assert comp.par.Phase.eval() == 'Offline' and _engine(comp).link is None
    comp.par.Mode = 'device'


def device_monitor(host):
    stage = host.op('offline_receiver')
    comp = stage.op('LaserController')
    link = _engine(comp).link
    assert comp.par.Phase.eval() == 'Monitoring', comp.par.State.eval()
    assert comp.par.Device.eval() == 'Mock Cube' and comp.par.Temperature.eval() == '24'
    table = stage.op('info')
    assert (table[0, 0].val, table[0, 1].val) == ('field', 'value')
    readings = {table[i, 0].val: table[i, 1].val for i in range(1, table.numRows)}
    assert readings['phase'] == 'Monitoring' and readings['device'] == 'Mock Cube'
    assert readings['temperature'] == '24' and readings['battery'] == '91%'
    assert readings['capacity'] == '6000' and readings['blocker'] == '—'
    assert stage.op('metrics')['connected'].eval() == 1
    assert link.commands and all(command == bytes([0x77]) for command in link.commands)
    assert not link.output and not link.packets and not link.closed
    assert comp.par.Laserip.eval() == 'offline.invalid' and comp.par.Blocker.eval() == '—'
    comp.par.Start.pulse()


def device_stop(host):
    comp = host.op('offline_receiver/LaserController')
    link = _engine(comp).link
    assert comp.par.Phase.eval() == 'Streaming', comp.par.State.eval()
    assert link.output and link.packets > 0 and _engine(comp).last_feedback is not None
    print('Mock receiver stats', link.packets, link.received, link.low, link.high, link.underruns, link.missing)
    comp.par.Stop.pulse()


def device_check(host):
    stage = host.op('offline_receiver')
    comp = stage.op('LaserController')
    assert comp.par.Phase.eval() == 'Offline' and comp.par.Device.eval() == '—'
    assert stage.op('info')[1, 1].val == 'Offline' and stage.op('metrics')['connected'].eval() == 0
    assert _engine(comp).link is None
    report = _session_report(stage)
    assert report['mode'] == 'device' and report['last_phase'] == 'Streaming'
    assert report['result'] == 'Stopped' and int(report['feedback_accepted']) > 0
    assert int(report['samples_sent']) > 0 and int(report['max_post_send_samples']) > 0
    comp.par.Mode = 'preview'
    comp.par.Laserip = ''
    _report(host)
