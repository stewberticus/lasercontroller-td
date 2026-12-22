def onPulse(par):
    owner = parent()
    runtime = owner.op('runtime').module
    if par.name == 'Stop':
        runtime.stop(owner)
    elif par.name == 'Connect':
        runtime.tick(owner, connect=True)
    elif par.name == 'Start':
        runtime.tick(owner, start=True)


def onValueChange(par, prev):
    reasons = {'Mode': 'Mode changed', 'Laserip': 'Device address changed',
               'Rate': 'Sample rate changed'}
    if par.name in reasons:
        runtime = parent().op('runtime').module
        if runtime.engine.session is not None:
            runtime.stop(parent(), reasons[par.name])
