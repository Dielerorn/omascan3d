"""Retro-reflective marker dots: detection, stereo triangulation, pose from a marker map."""
from __future__ import annotations

import cv2
import numpy as np


def detect(img, level=110, min_area=60, max_area=9000):
    """Find bright filled ellipses.  Returns (N,3): x, y (sub-pixel centre), equivalent radius."""
    _, mask = cv2.threshold(img, level, 255, cv2.THRESH_BINARY)
    # laser lines are a few pixels wide; an opening removes them and keeps discs
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
    core = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
    n, lab, stats, _ = cv2.connectedComponentsWithStats(core, connectivity=8)
    out = []
    h, w = img.shape
    for i in range(1, n):
        x, y, bw, bh, area = stats[i]
        if area < min_area or area > max_area:
            continue
        if x <= 1 or y <= 1 or x + bw >= w - 1 or y + bh >= h - 1:
            continue
        if not 0.33 < bw / bh < 3.0 or area / (bw * bh) < 0.6:
            continue
        m = (lab[y:y + bh, x:x + bw] == i).astype(np.uint8)
        cnt, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        c = max(cnt, key=len)
        if len(c) < 12:
            continue
        (ex, ey), (ma, mi), _ = cv2.fitEllipse(c)
        if mi <= 0 or ma <= 0:
            continue
        big, small = max(ma, mi), min(ma, mi)
        # the blob must fill its fitted ellipse and not be a sliver
        if small / big < 0.25 or abs(area - np.pi * big * small / 4) > 0.25 * area:
            continue
        # intensity-weighted centroid over a slightly grown mask
        pad = 3
        x0, y0, x1, y1 = max(x - pad, 0), max(y - pad, 0), min(x + bw + pad, w), min(y + bh + pad, h)
        roi = img[y0:y1, x0:x1].astype(np.float32)
        grown = cv2.dilate((lab[y0:y1, x0:x1] == i).astype(np.uint8), np.ones((5, 5), np.uint8))
        wgt = np.clip(roi - level * 0.5, 0, None) * grown
        s = wgt.sum()
        if s <= 0:
            continue
        ys, xs = np.mgrid[y0:y1, x0:x1]
        out.append(((wgt * xs).sum() / s, (wgt * ys).sum() / s, np.sqrt(big * small) / 2))
    return np.array(out, np.float64).reshape(-1, 3)


def stereo_markers(tri, ml, mr, y_tol=1.5, z_range=(120.0, 900.0)):
    """Match left/right detections on rectified rows and triangulate.

    ``tri`` is a LaserTriangulator (for its rectification).  Returns
    (X (N,3) in the left camera frame, left pixel (N,2), radius mm (N,)).
    """
    if len(ml) == 0 or len(mr) == 0:
        return np.zeros((0, 3)), np.zeros((0, 2)), np.zeros(0)
    L = tri._rect(np.ascontiguousarray(ml[:, :2]), False)
    R = tri._rect(np.ascontiguousarray(mr[:, :2]), True)
    dmin = tri.f * tri.B / z_range[1]
    dmax = tri.f * tri.B / z_range[0]
    cand = []
    for i in range(len(L)):
        dy = np.abs(R[:, 1] - L[i, 1])
        disp = (L[i, 0] - tri.cx1) - (R[:, 0] - tri.cx2)
        ok = (dy < y_tol) & (disp > dmin) & (disp < dmax)
        # a disc looks about the same size in both views
        ok &= np.abs(np.log(mr[:, 2] / ml[i, 2])) < 0.5
        for j in np.nonzero(ok)[0]:
            cand.append((i, j, dy[j], disp[j]))
    if not cand:
        return np.zeros((0, 3)), np.zeros((0, 2)), np.zeros(0)
    cand = np.array(cand)
    # keep only unambiguous pairs (each left and right blob used once)
    li, lc = np.unique(cand[:, 0], return_counts=True)
    ri, rc = np.unique(cand[:, 1], return_counts=True)
    amb_l = set(li[lc > 1].astype(int))
    amb_r = set(ri[rc > 1].astype(int))
    X, px, rad = [], [], []
    for i, j, _, disp in cand:
        i, j = int(i), int(j)
        if i in amb_l or j in amb_r:
            continue
        Z = tri.f * tri.B / disp
        y = (L[i, 1] + R[j, 1]) / 2
        p = np.array([(L[i, 0] - tri.cx1) * Z / tri.f, (y - tri.cy) * Z / tri.f, Z])
        X.append(p @ tri.R1)
        px.append(ml[i, :2])
        rad.append(ml[i, 2] * Z / tri.f)
    return np.array(X).reshape(-1, 3), np.array(px).reshape(-1, 2), np.array(rad)


def kabsch(A, B):
    """Rigid transform (R, t) minimising |R A + t - B|."""
    ca, cb = A.mean(0), B.mean(0)
    H = (A - ca).T @ (B - cb)
    U, _, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    R = Vt.T @ np.diag([1, 1, d]) @ U.T
    return R, cb - R @ ca


def match_constellation(F, M, tol=0.35, min_inliers=3):
    """Match frame markers F (n,3) to map markers M (m,3) by pairwise distances.

    Returns (R, t, pairs (k,2), rms) mapping frame -> map, or None.
    """
    n, m = len(F), len(M)
    if n < min_inliers or m < min_inliers:
        return None
    dF = np.linalg.norm(F[:, None] - F[None], axis=2)
    dM = np.linalg.norm(M[:, None] - M[None], axis=2)
    # vote[i, a] = number of (j, b) with |dF[i, j] - dM[a, b]| < tol
    vote = np.zeros((n, m), np.int32)
    for j in range(n):
        diff = np.abs(dF[:, j][:, None, None] - dM[None])       # (n, m, m)
        vote += (diff < tol).any(axis=2) & (dF[:, j] > 1e-6)[:, None]
    best = None
    order = np.dstack(np.unravel_index(np.argsort(-vote, axis=None), vote.shape))[0]
    tried = 0
    for i, a in order:
        if vote[i, a] < min_inliers - 1 or tried > 40:
            break
        tried += 1
        # grow a consistent set around the seed (i, a)
        pairs = [(i, a)]
        cand = np.argsort(-vote[:, :].max(axis=1))
        for j in cand:
            if j == i:
                continue
            bs = np.nonzero(np.abs(dM[a] - dF[i, j]) < tol)[0]
            for b in bs:
                if any(b == q for _, q in pairs):
                    continue
                if all(abs(dF[j, p] - dM[b, q]) < tol for p, q in pairs):
                    pairs.append((j, b))
                    break
        if len(pairs) < min_inliers:
            continue
        P = np.array(pairs)
        R, t = kabsch(F[P[:, 0]], M[P[:, 1]])
        err = np.linalg.norm(F[P[:, 0]] @ R.T + t - M[P[:, 1]], axis=1)
        rms = float(np.sqrt((err ** 2).mean()))
        if best is None or len(pairs) > len(best[2]) or (len(pairs) == len(best[2]) and rms < best[3]):
            best = (R, t, P, rms)
            if len(pairs) >= min(n, m):
                break
    return best


def match_predicted(F, M, R, t, radius=4.0):
    """Pairs (frame idx, map idx) by nearest neighbour after applying a pose guess."""
    if len(F) == 0 or len(M) == 0:
        return np.zeros((0, 2), np.int64)
    W = F @ R.T + t
    d = np.linalg.norm(W[:, None] - M[None], axis=2)
    j = d.argmin(1)
    ok = d[np.arange(len(F)), j] < radius
    pairs = np.c_[np.nonzero(ok)[0], j[ok]]
    # one-to-one
    _, first = np.unique(pairs[:, 1], return_index=True)
    return pairs[np.sort(first)]
