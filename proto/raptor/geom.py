"""Stereo geometry helpers.

Conventions (verified against the factory calibration with live data):
  * LEFT camera  = USB interface 2 (second mono node), RIGHT = interface 0.
  * The firmware streams both mono images horizontally mirrored; flip them
    (x -> W-1-x) before using the calibration.
  * X_right = R @ X_left + T, millimetres, left camera frame is the reference.
"""
from __future__ import annotations

import cv2
import numpy as np


def skew(t):
    return np.array([[0, -t[2], t[1]], [t[2], 0, -t[0]], [-t[1], t[0], 0]], np.float64)


def normalize(pts, K, D):
    """Pixel coordinates (N,2) -> undistorted normalized coordinates (N,2)."""
    pts = np.asarray(pts, np.float64).reshape(-1, 1, 2)
    if len(pts) == 0:
        return np.zeros((0, 2))
    return cv2.undistortPoints(pts, K, D).reshape(-1, 2)


def triangulate(nl, nr, R, T):
    """Midpoint triangulation of normalized left/right points.

    Returns (X (N,3) in the left frame, gap (N,) = distance between the rays).
    """
    dl = np.c_[nl, np.ones(len(nl))]
    dr = np.c_[nr, np.ones(len(nr))] @ R        # R.T @ d for each row
    cr = -R.T @ T
    a = (dl * dl).sum(1)
    b = (dl * dr).sum(1)
    c = (dr * dr).sum(1)
    d = dl @ cr
    e = dr @ cr
    den = a * c - b * b
    s = (d * c - b * e) / den
    t = (b * d - a * e) / den
    p1 = dl * s[:, None]
    p2 = cr + dr * t[:, None]
    return (p1 + p2) / 2, np.linalg.norm(p1 - p2, axis=1)
