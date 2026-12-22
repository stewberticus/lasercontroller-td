"""Socket-free comparison of refill headroom and sample-based stop deadlines."""
import time
from unittest.mock import patch

from src.lasercontroller import controller, planner, transport
from tools.soak_receiver import Receiver, RealtimeReceiver


def probe(target=None, gap=.06737, wall_seconds=0):
    rx = RealtimeReceiver() if wall_seconds else Receiver()
    clock = time.monotonic if wall_seconds else lambda: rx.now
    settings = controller.Settings('device', 'offline.invalid')
    path = [planner.Contour([(-.4, 0, .1, 0, 0), (.4, 0, .1, 0, 0)], False)]
    engine = controller.Controller(clock, lambda _: rx, lambda _: rx)
    if target is not None:
        engine._refill_target = lambda rate: target
    with patch.object(transport.socket, 'socket', side_effect=AssertionError('unexpected socket')):
        engine.tick(path, settings, connect=True)
        engine.tick(path, settings, start=True)
        start = clock()
        frames = round((wall_seconds or 1)*60)
        for i in range(frames + 1):
            if wall_seconds:
                time.sleep(max(0, start + (i+1)/60 - clock()))
            else:
                rx.advance(gap if i == frames else 1/60)
            engine.tick(path, settings)
            if engine.error:
                break
        elapsed = clock()-start
        packets = rx.packets
        if engine.error:
            engine.tick(path, settings)
            assert rx.packets == packets and rx.closed and not rx.output
        else:
            engine.stop()
        return dict(target=engine._refill_target(settings.tuning.dac_rate), seconds=round(elapsed, 4), low=rx.low, high=rx.high,
                    missing=rx.missing, underruns=rx.underruns, packets=packets,
                    max_tick_ms=round(engine.report.max_tick*1000, 3),
                    window_ms=round(engine.report.window*1000, 3), reason=engine.report.reason)


if __name__ == '__main__':
    for depth in (1500, None):
        print(probe(depth))
