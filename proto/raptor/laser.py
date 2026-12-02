"""Laser-line frame pair -> 3D points.

Each frame shows one family of near-parallel laser lines (7 "parallel" lines,
or one of two 11-line "cross" families that the firmware alternates frame by
frame).  Every line is a cone of light leaving a diffractive element: the
factory calibration stores the cross lines directly as cones (apex, axis,
half-angle) and the parallel lines as curved planes that share one emitter,
from which the equivalent cones are derived here.

The cones are only used to decide *which* line a pixel belongs to: a left
peak is intersected with each candidate cone, the resulting point is projected
into the right image, and the candidate is kept when a right peak really is
there.  The 3D coordinate itself comes from stereo triangulation of the
matched left/right peaks, so laser pointing drift does not affect accuracy.
"""
from __future__ import annotations

import cv2
import numpy as np
from scipy.spatial import cKDTree

from .lines import row_peaks


# ---------------------------------------------------------------------------
# laser cones
# ---------------------------------------------------------------------------
def planes_to_cones(planes):
    """Factory 'x = a y^2 + b y + c z + d' surfaces -> cones (apex, axis, half-angle deg).

    All parallel lines leave one emitter; the central line is flat and its
    normal is the common cone axis.  The emitter height is not observable
    from the plane coefficients and is taken as y = 0.
    """
    P = np.asarray(planes, np.float64)
    M = np.c_[np.ones(len(P)), -P[:, 2]]
    (ex, ez), *_ = np.linalg.lstsq(M, P[:, 3], rcond=None)
    apex = np.array([ex, 0.0, ez])
    n = np.c_[np.ones(len(P)), -P[:, 1], -P[:, 2]]
    n /= np.linalg.norm(n, axis=1)[:, None]
    mid = int(np.argmin(np.abs(P[:, 0])))
    g = n[mid]
    u = np.linalg.svd(n)[2][2]
    alpha = np.degrees(np.arcsin(np.clip(np.cross(n, g) @ u, -1, 1)))
    cones = np.zeros((len(P), 7))
    cones[:, 0:3] = apex
    cones[:, 3:6] = g
    cones[:, 6] = 90.0 - alpha
    return cones


def intersect_cones(d, cones):
    """Rays X = t*d (N,3) with cones (K,7).  Returns t (K,N), nan where no hit."""
    A = cones[:, 0:3]
    n = cones[:, 3:6]
    cos = np.cos(np.radians(cones[:, 6]))[:, None]
    dn = n @ d.T                                # (K,N)
    An = (A * n).sum(1)[:, None]
    dd = (d * d).sum(1)[None]
    dA = A @ d.T
    AA = (A * A).sum(1)[:, None]
    c2 = cos * cos
    qa = dn * dn - c2 * dd
    qb = -2 * (dn * An - c2 * dA)
    qc = An * An - c2 * AA
    disc = qb * qb - 4 * qa * qc
    ok = disc >= -1e-9 * np.abs(qb * qb)
    sq = np.sqrt(np.clip(disc, 0, None))
    with np.errstate(divide="ignore", invalid="ignore"):
        t1 = (-qb - sq) / (2 * qa)
        t2 = (-qb + sq) / (2 * qa)
        best = np.full(t1.shape, np.nan)
        for t in (t1, t2):
            side = (t * dn - An) * cos >= -1e-9         # correct nappe
            good = ok & side & (t > 0) & (np.isnan(best) | (t < best))
            best = np.where(good, t, best)
    return best


def cone_angle(X, cone):
    """Angle (deg) between (X - apex) and the cone axis."""
    w = X - cone[0:3]
    c = (w @ cone[3:6]) / np.linalg.norm(w, axis=1)
    return np.degrees(np.arccos(np.clip(c, -1, 1)))


class Family:
    """One set of laser lines that is lit together."""

    def __init__(self, name, cones):
        self.name = name
        self.cones = np.array(cones, np.float64)
        self.factory = self.cones.copy()

    def __len__(self):
        return len(self.cones)

    def intersect(self, d):
        return intersect_cones(d, self.cones)

    def refine(self, X, line, rate=1.0, min_points=200):
        """Nudge each cone's half-angle towards what stereo actually measured."""
        for k in range(len(self.cones)):
            m = line == k
            if m.sum() < min_points:
                continue
            target = float(np.median(cone_angle(X[m], self.cones[k])))
            if abs(target - self.factory[k, 6]) < 0.5:        # sanity: stay near factory
                self.cones[k, 6] += rate * (target - self.cones[k, 6])


def families(calib):
    half = len(calib.cones) // 2
    return {"parallel": Family("parallel", planes_to_cones(calib.planes)),
            "cross_a": Family("cross_a", calib.cones[:half]),
            "cross_b": Family("cross_b", calib.cones[half:])}


# ---------------------------------------------------------------------------
# chains of peaks
# ---------------------------------------------------------------------------
def link_rows(rows, x, tol=2.0):
    """Link each peak to its continuation in the next row.

    Peaks must be sorted by (row, x).  Returns nxt (index or -1) and prv.
    """
    n = len(rows)
    nxt = np.full(n, -1, np.int64)
    prv = np.full(n, -1, np.int64)
    if n == 0:
        return nxt, prv
    r0 = int(rows.min())
    starts = np.searchsorted(rows, np.arange(r0, int(rows.max()) + 2))
    for r in range(r0, int(rows.max())):
        a0, a1 = starts[r - r0], starts[r - r0 + 1]
        b0, b1 = a1, starts[r - r0 + 2]
        if a1 == a0 or b1 == b0:
            continue
        xa, xb = x[a0:a1], x[b0:b1]
        if len(xb) > 1:
            j = np.clip(np.searchsorted(xb, xa), 1, len(xb) - 1)
            j = np.where(np.abs(xb[j - 1] - xa) <= np.abs(xb[j] - xa), j - 1, j)
        else:
            j = np.zeros(len(xa), np.int64)
        dist = np.abs(xb[j] - xa)
        for o in np.argsort(dist):
            if dist[o] > tol:
                break
            if prv[b0 + j[o]] < 0:
                nxt[a0 + o] = b0 + j[o]
                prv[b0 + j[o]] = a0 + o
    return nxt, prv


def chain_ids(nxt, prv):
    """Label connected chains.  Returns (ids, count)."""
    ids = np.full(len(nxt), -1, np.int64)
    heads = np.nonzero(prv < 0)[0]
    cur = heads.copy()
    lab = np.arange(len(heads))
    while len(cur):
        ids[cur] = lab
        cur = nxt[cur]
        keep = cur >= 0
        cur, lab = cur[keep], lab[keep]
    return ids, len(heads)


# ---------------------------------------------------------------------------
# triangulator
# ---------------------------------------------------------------------------
class LaserTriangulator:
    def __init__(self, stereo, z_range=(120.0, 900.0), match_radius=2.5,
                 coarse_radius=7.0, min_chain=12, thresh=24.0):
        s = self.s = stereo
        self.z_range = z_range
        self.match_radius, self.coarse_radius = match_radius, coarse_radius
        self.min_chain, self.thresh = min_chain, thresh
        w, h = s.size
        self.R1, self.R2, self.P1, self.P2, self.Q, _, _ = cv2.stereoRectify(
            s.Kl, s.Dl, s.Kr, s.Dr, (w, h), s.R, s.T.reshape(3, 1),
            flags=cv2.CALIB_ZERO_DISPARITY, alpha=-1)
        self.f = self.P1[0, 0]
        self.cx1, self.cy = self.P1[0, 2], self.P1[1, 2]
        self.cx2 = self.P2[0, 2]
        self.B = -self.P2[0, 3] / self.f      # baseline, mm (positive)
        self._M = self.R2 @ s.R
        self._t = self.R2 @ s.T
        self.refined = set()

    # -- coordinate helpers --------------------------------------------------
    def _rays(self, pts):
        n = cv2.undistortPoints(pts.reshape(-1, 1, 2), self.s.Kl, self.s.Dl).reshape(-1, 2)
        return np.c_[n, np.ones(len(n))]

    def _rect(self, pts, right):
        s = self.s
        K, D, R, P = (s.Kr, s.Dr, self.R2, self.P2) if right else (s.Kl, s.Dl, self.R1, self.P1)
        return cv2.undistortPoints(pts.reshape(-1, 1, 2), K, D, R=R, P=P).reshape(-1, 2)

    def _project_right_rect(self, X):
        """Left-frame points (...,3) -> rectified right pixel coordinates."""
        Y = X @ self._M.T + self._t
        with np.errstate(divide="ignore", invalid="ignore"):
            u = self.f * Y[..., 0] / Y[..., 2] + self.cx2
            v = self.f * Y[..., 1] / Y[..., 2] + self.cy
        return u, v

    # -- pieces --------------------------------------------------------------
    def _candidates(self, family, d, tree, radius):
        t = family.intersect(d)                                  # (K,N)
        X = t[:, :, None] * d[None]
        valid = np.isfinite(t) & (X[..., 2] > self.z_range[0]) & (X[..., 2] < self.z_range[1])
        u, v = self._project_right_rect(np.where(valid[..., None], X, 1.0))
        q = np.stack([u, v], -1).reshape(-1, 2)
        q[~valid.reshape(-1)] = -1e6
        dist, idx = tree.query(q, k=1, distance_upper_bound=radius)
        K, N = t.shape
        return t, np.isfinite(dist).reshape(K, N), idx.reshape(K, N)

    def _consensus(self, hit, cid, nc):
        K, N = hit.shape
        votes = np.zeros((nc, K), np.int64)
        for k in range(K):
            np.add.at(votes[:, k], cid[hit[k]], 1)
        size = np.bincount(cid, minlength=nc)
        best = votes.argmax(1)
        bv = votes.max(1)
        second = np.sort(votes, 1)[:, -2] if K > 1 else np.zeros(nc, np.int64)
        good = (bv >= self.min_chain) & (bv >= 0.5 * size) & (bv >= 1.5 * second)
        label = np.where(good, best, -1)[cid]
        sel = np.nonzero(label >= 0)[0]
        return label, sel[hit[label[sel], sel]]

    def _triangulate(self, sel, j, Lr, Rr, rn, rp):
        """Interpolate along the right chain to the left's rectified row, then triangulate."""
        yl = Lr[sel, 1]
        yj = Rr[j, 1]
        other = np.where(yl >= yj, rn[j], rp[j])
        has = other >= 0
        o2 = np.where(has, other, j)
        dy = Rr[o2, 1] - yj
        with np.errstate(divide="ignore", invalid="ignore"):
            w = np.where(np.abs(dy) > 1e-6, (yl - yj) / dy, 0.0)
        ok = has & (w >= -0.25) & (w <= 1.25)
        xr = Rr[j, 0] + w * (Rr[o2, 0] - Rr[j, 0])
        disp = (Lr[sel, 0] - self.cx1) - (xr - self.cx2)
        ok &= disp > 1e-3
        sel, disp, yl = sel[ok], disp[ok], yl[ok]
        Z = self.f * self.B / disp
        Xr = np.stack([(Lr[sel, 0] - self.cx1) * Z / self.f, (yl - self.cy) * Z / self.f, Z], 1)
        return sel, Xr @ self.R1          # R1.T @ X -> left camera frame

    # -- main ----------------------------------------------------------------
    def process(self, left, right, family, refine=True):
        """Return dict with points (N,3) in the left camera frame and metadata."""
        rl, xl, sl = row_peaks(left, self.thresh)
        rr, xr, _ = row_peaks(right, self.thresh)
        out = {"points": np.zeros((0, 3)), "line": np.zeros(0, np.int64),
               "pix": np.zeros((0, 2)), "strength": np.zeros(0), "resid": np.zeros(0),
               "n_left": len(rl), "n_right": len(rr)}
        if len(rl) < self.min_chain or len(rr) < self.min_chain:
            return out
        o = np.lexsort((xl, rl)); rl, xl, sl = rl[o], xl[o], sl[o]
        o = np.lexsort((xr, rr)); rr, xr = rr[o], xr[o]
        Lp = np.c_[xl, rl].astype(np.float64)
        Rp = np.c_[xr, rr].astype(np.float64)
        d = self._rays(Lp)
        Lr = self._rect(Lp, False)
        Rr = self._rect(Rp, True)
        tree = cKDTree(Rr)
        nxt, prv = link_rows(rl, xl)
        cid, nc = chain_ids(nxt, prv)
        rn, rp = link_rows(rr, xr)

        key = family.name
        if refine and key not in self.refined:
            # first contact: generous radius, then pull the cones onto the data
            t, hit, idx = self._candidates(family, d, tree, self.coarse_radius)
            label, sel = self._consensus(hit, cid, nc)
            if len(sel):
                s2, P = self._triangulate(sel, idx[label[sel], sel], Lr, Rr, rn, rp)
                family.refine(P, label[s2])
                if len(s2) > 500:
                    self.refined.add(key)
        t, hit, idx = self._candidates(family, d, tree, self.match_radius)
        label, sel = self._consensus(hit, cid, nc)
        if len(sel) == 0:
            return out
        sel, P = self._triangulate(sel, idx[label[sel], sel], Lr, Rr, rn, rp)
        if refine and len(sel) > 500:
            family.refine(P, label[sel], rate=0.1)
        Xs = t[label[sel], sel][:, None] * d[sel]
        out.update(points=P, line=label[sel], pix=Lp[sel], strength=sl[sel],
                   resid=np.linalg.norm(P - Xs, axis=1))
        return out


def slant(img, level=80):
    """Line slant signature: (down-right, down-left, vertical) overlap counts."""
    m = img[::2, ::2] > level
    dr = int((m[:-4, :-3] & m[4:, 3:]).sum())
    dl = int((m[:-4, 3:] & m[4:, :-3]).sum())
    st = int((m[:-4] & m[4:]).sum())
    return dr, dl, st
