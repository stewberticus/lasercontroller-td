def onFrameEnd(frame):
    parent().op('runtime').module.tick(parent())


def onPlayStateChange(state):
    if not state:
        parent().op('runtime').module.stop(parent(), 'Paused')


def onExit():
    parent().op('runtime').module.stop(parent(), 'Exiting')


def onProjectPreSave():
    parent().op('runtime').module.stop(parent(), 'Project save')


def onStart():
    parent().op('runtime').module.stop(parent(), 'Loaded')
