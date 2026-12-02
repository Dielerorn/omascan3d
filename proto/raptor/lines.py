"""Laser line centre extraction (sub-pixel) for near-vertical lines."""
from __future__ import annotations

import cv2
import numpy as np


def row_peaks(img, thresh=24.0, black=16.0, half=4, min_sep=6):
    """Sub-pixel laser peaks along every image row.

    Returns arrays (row, x_subpixel, strength) for all peaks.  A peak is a
    local maximum of the lightly smoothed row profile above ``thresh`` over
    the black level; its position is the intensity centroid of a +-half window.
    """
    f = cv2.GaussianBlur(img, (5, 5), 1.0).astype(np.float32) - black
    np.maximum(f, 0, out=f)
    # local maxima along x: strictly greater than left, >= right, above threshold
    mx = cv2.dilate(f, np.ones((1, 2 * (min_sep // 2) + 1), np.uint8))
    mask = (f >= mx) & (f > thresh)
    rows, cols = np.nonzero(mask)
    if rows.size == 0:
        return rows, cols.astype(np.float32), cols.astype(np.float32)
    h, w = f.shape
    ok = (cols >= half) & (cols < w - half)
    rows, cols = rows[ok], cols[ok]
    offs = np.arange(-half, half + 1)
    win = f[rows[:, None], cols[:, None] + offs[None, :]]
    # subtract local floor so that the centroid is not biased by background
    win = win - win.min(axis=1, keepdims=True)
    s = win.sum(axis=1)
    good = s > 1e-3
    x = cols + (win * offs).sum(axis=1) / np.where(good, s, 1)
    # merge plateau duplicates (same row, adjacent columns)
    keep = np.ones(rows.size, bool)
    same = (rows[1:] == rows[:-1]) & (np.abs(x[1:] - x[:-1]) < min_sep)
    keep[1:][same] = False
    keep &= good
    return rows[keep], x[keep].astype(np.float32), f[rows, cols][keep]
