"""Deterministic test drawings."""
import math
from math import cos, sin, tau
from types import SimpleNamespace


class Poly(list):
    closed = True


def circles(angle, divisions=64):
    # Project three 3D rotations into XY, including edge-on views.
    prims = []
    for j, radius in enumerate((.25, .55, .85)):
        poly = Poly()
        for i in range(divisions):
            x = radius*cos(i*tau/divisions)
            y = radius*sin(i*tau/divisions)
            tilt = cos(angle*(j+1))
            point = ((x, y*tilt), (x*tilt, y), (x*cos(angle)-y*sin(angle)*tilt, x*sin(angle)+y*cos(angle)*tilt))[j]
            poly.append(SimpleNamespace(point=SimpleNamespace(P=point)))
        prims.append(poly)
    return SimpleNamespace(prims=prims)


LEVELS = ((1, 32), (2, 32), (3, 48), (4, 64), (5, 80))


def pattern(level, frame):
    """A deterministic moving rosette in each cell, independent of host playback speed."""
    side, vertices = LEVELS[level]
    phase = frame * math.tau / 90
    paths = []
    for i in range(side * side):
        cx = (2 * (i % side) + 1) / side - 1
        cy = 1 - (2 * (i // side) + 1) / side
        angle = phase + i * 2.39996
        points = []
        for k in range(vertices):
            theta = math.tau * k / vertices
            radius = (.68 + .14 * math.sin(3 * theta + angle)
                      + .075 * math.cos(5 * theta - 2 * angle)) / side
            points.append((cx + radius * math.cos(theta + angle * .25),
                           cy + radius * math.sin(theta + angle * .25)))
        paths.append(points)
    return paths
