"""Baseline-aligned text for the preview Script TOP."""

import base64
from functools import lru_cache
import zlib

import cv2 as cv
import numpy as np

from . import ui_font


_ATLAS = np.frombuffer(zlib.decompress(base64.b64decode(ui_font.MASKS)),
                       dtype=np.uint8).reshape(2, 44, 95, 40)


@lru_cache(maxsize=256)
def _label(value, pixels, bold):
    indices = [ord(c) - 32 if ' ' <= c <= '~' else 31 for c in value]
    widths = [ui_font.WIDTHS[95 * bold + i] for i in indices]
    mask = np.zeros((44, sum(widths) + 8), np.uint8)
    offset = 0
    for i, advance in zip(indices, widths):
        region = mask[:, offset:offset + 40]
        np.maximum(region, _ATLAS[bold, :, i, :region.shape[1]], out=region)
        offset += advance
    scale = pixels / 32
    alpha = cv.resize(mask, None, fx=scale, fy=scale, interpolation=cv.INTER_AREA)
    return alpha[:, :, None].astype(np.float32) / 255, round(offset * scale)


def draw(im, x, y, value, color, size, weight, right):
    pixels = round(size * 32)
    alpha, width = _label(str(value)[:128], pixels, int(weight > 1))
    x -= round(3 * pixels / 32) + (width if right else 0)
    y -= round(33 * pixels / 32)
    h, w = alpha.shape[:2]
    left, top = max(0, x), max(0, y)
    if left >= min(im.shape[1], x+w) or top >= min(im.shape[0], y+h):
        return
    region = im[top:y+h, left:x+w]
    a = alpha[top-y:top-y+region.shape[0], left-x:left-x+region.shape[1]]
    region[:] = region * (1 - a) + np.asarray(color, dtype=np.float32) * a
