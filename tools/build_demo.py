"""Build the demo network inside TouchDesigner. Supply an empty COMP to build()."""

from pathlib import Path

COMPONENTS = Path(__file__).resolve().parents[1] / 'components'

GUIDE = """LaserController demo

1. Play the timeline. The preview shows what the laser would draw.
2. Select this project's top COMP and open its Demo page. Pick a shape, or switch
   Audio Source to Audio Device In to react to your own sound.
3. LaserController starts in Preview only, which opens no network connection.
   See README.md before connecting a laser. Output is a Class 4 beam.

test_beat or audio_device -> audio_source -> AudioReactive (low, mid, high)
circle or AtomGeoReactive -> shape -> color -> LaserController -> preview
"""

# A 120 BPM pattern of a 60 Hz kick, a 900 Hz tone and hats, so no input is needed.
BEAT = 'absTime.seconds * 2'
TONES = (
    ('kick', 'sin', 60, f'.8 * max(0, 1 - 3 * ({BEAT} % 1))'),
    ('tone', 'sin', 900, f'.5 * max(0, 1 - 2 * (({BEAT} + .5) % 2))'),
    ('hats', 'whitenoise', 440, f'.8 * max(0, 1 - 5 * (({BEAT} * 2 + 1) % 2))'),
)


def _node(host, kind, name, x, y, *inputs, **params):
    node = host.create(kind, name)
    node.nodeX, node.nodeY = x, y
    for i, source in enumerate(inputs):
        node.inputConnectors[i].connect(source.outputConnectors[0])
    for key, value in params.items():
        setattr(node.par, key, value)
    return node


def _load(host, name, x, y, source):
    comp = host.loadTox(str(COMPONENTS / (name + '.tox')))
    comp.nodeX, comp.nodeY = x, y
    comp.inputConnectors[0].connect(source.outputConnectors[0])
    return comp


def _menu(page, name, label, items):
    par = page.appendMenu(name, label=label)[0]
    par.menuNames = [key for key, _ in items]
    par.menuLabels = [text for _, text in items]
    par.default = par.val = items[0][0]
    return par


def build(host):
    page = host.appendCustomPage('Demo')
    _menu(page, 'Shape', 'Shape', [('atom', 'Atom'), ('circle', 'Circle')])
    _menu(page, 'Audio', 'Audio Source', [('beat', 'Built-in Beat'), ('device', 'Audio Device In')])

    guide = _node(host, 'textDAT', 'READ_ME', -1000, 500)
    guide.text = GUIDE

    tones = []
    for i, (name, wave, hz, level) in enumerate(TONES):
        tone = _node(host, 'audiooscillatorCHOP', name, -1000, 200 - 130 * i,
                     wavetype=wave, frequency=hz)
        tone.par.amp.expr = level
        tones.append(tone)
    beat = _node(host, 'mathCHOP', 'test_beat', -800, 70, *tones, chopop='add')
    device = _node(host, 'audiodeviceinCHOP', 'audio_device', -800, -200)
    device.par.active.expr = "parent().par.Audio == 'device'"
    source = _node(host, 'switchCHOP', 'audio_source', -600, 0, beat, device)
    source.par.index.expr = 'parent().par.Audio.menuIndex'
    audio = _load(host, 'AudioReactive', -400, 0, source)
    bands = _node(host, 'nullCHOP', 'bands', -180, 0, audio)

    atom = _load(host, 'AtomGeoReactive', 0, 0, bands)
    circle = _node(host, 'circleSOP', 'circle', 0, -250, type='poly', divs=64)
    for axis in ('radx', 'rady'):
        getattr(circle.par, axis).expr = ".8 + .5 * op('bands')['low']"
    shape = _node(host, 'switchSOP', 'shape', 220, 0, atom, circle)
    shape.par.input.expr = 'parent().par.Shape.menuIndex'
    color = _node(host, 'pointSOP', 'color', 400, 0, shape, doclr='on')
    color.par.diffr.expr = "min(1, .15 + op('bands')['low'])"
    color.par.diffg.expr = "min(1, .25 + op('bands')['mid'])"
    color.par.diffb.expr = "min(1, .60 + op('bands')['high'])"

    laser = _load(host, 'LaserController', 600, 0, color)
    laser.par.Scale = .7
    view = _node(host, 'nullTOP', 'preview', 1130, 0)
    view.inputConnectors[0].connect(laser.outputConnectors[1])
    for i, (kind, name, port) in enumerate([('nullDAT', 'validation', 3), ('nullDAT', 'device', 4),
                                            ('nullDAT', 'session', 5)]):
        _node(host, kind, name, 1130, -180 - 130 * i).inputConnectors[0].connect(laser.outputConnectors[port])
    view.viewer = laser.viewer = bands.viewer = True
    host.par.opviewer = './preview'
    assert laser.par.Mode.eval() == 'preview'
    return laser
