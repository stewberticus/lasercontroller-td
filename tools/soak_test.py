"""Accelerated, socket-free transport qualification. Run with python3 -m tools.soak_test."""
import argparse
import csv
import math
import sys

from src.lasercontroller import controller, planner
from tools.soak_receiver import Receiver


def run(seconds, fps, capacity, drop_every=0, jitter=0, short=False):
    """Exercise the Device state machine with a private receiver and an invalid network address."""
    rx = Receiver(capacity, drop_every)
    engine = controller.Controller(clock=lambda: rx.now, open_device=lambda address: rx)
    settings = controller.Settings('device', 'offline.invalid')
    # Alternate two drawings periodically to test transition cycles without benchmarking the planner.
    sizes = (.04, .05) if short else (.7, .9)
    paths = [[planner.Contour([(x, y, .05, .05, .05) for x, y in
                              ((-a, -a), (a, -a), (a, a), (-a, a))], True)] for a in sizes]
    engine.tick(paths[0], settings, connect=True)
    engine.tick(paths[0], settings, start=True)
    for _ in range(6):
        rx.advance(1/fps)
        engine.tick(paths[0], settings)
        if engine.enabled or engine.error:
            break
    start = rx.now
    for i in range(round(seconds*fps)):
        if not engine.enabled:
            break
        rx.advance((1 + jitter*math.sin(i*1.7))/fps)
        engine.tick(paths[(i//fps) % 2], settings)
    elapsed = rx.now-start
    fault = engine.status if engine.error else ''
    engine.stop()
    ok = (not fault and not rx.underruns and rx.received > 0 and rx.closed and not rx.output
          and rx.high <= rx.capacity - rx.capacity//3 and elapsed >= seconds-1/fps)
    return dict(fps=fps, capacity=capacity, short=int(short), drop_every=drop_every, jitter=jitter,
                seconds=round(elapsed, 3), packets=rx.packets, samples=rx.received, low=rx.low, high=rx.high,
                underruns=rx.underruns, missing_samples=rx.missing, result='PASS' if ok else 'FAIL', fault=fault)


def suite(seconds):
    for fps, capacity, drop, jitter, short in (
        (60, 6000, 0, 0, False), (30, 6000, 0, 0, True),
        (60, 8000, 13, .20, False), (30, 8000, 17, .15, False),
    ):
        yield run(seconds, fps, capacity, drop, jitter, short)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=int, default=60, help='virtual seconds per case')
    args = parser.parse_args()
    if args.seconds < 1:
        parser.error('seconds must be positive')
    writer = None
    failed = False
    for row in suite(args.seconds):
        if writer is None:
            writer = csv.DictWriter(sys.stdout, fieldnames=list(row), delimiter='\t', lineterminator='\n')
            writer.writeheader()
        writer.writerow(row)
        failed |= row['result'] != 'PASS'
    raise SystemExit(int(failed))
