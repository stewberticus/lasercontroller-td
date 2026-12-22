def onWireChange(changeOp):
    parent().op('runtime').module.stop(parent(), 'Wiring changed')


def onFlagChange(changeOp, flag):
    if changeOp.bypass or not changeOp.allowCooking:
        parent().op('runtime').module.stop(parent(), 'Paused')


def onDestroy():
    owner = parent()
    if owner is not None and owner.valid:
        runtime = owner.op('runtime')
        if runtime is not None and runtime.valid:
            runtime.module.stop(None)
