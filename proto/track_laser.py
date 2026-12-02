#!/usr/bin/env python3
"""Marker-tracked laser scan from a recording -> merged point cloud (prototype)."""
import sys
import time

import numpy as np

from raptor import markers as mk
from raptor.laser import LaserTriangulator, families
from raptor.recording import Recording
from raptor.ply import write_ply


class MarkerMap:
    def __init__(self):
        self.pos = np.zeros((0, 3))
        self.count = np.zeros(0, np.int64)

    def add(self, P):
        self.pos = np.vstack([self.pos, P])
        self.count = np.r_[self.count, np.ones(len(P), np.int64)]

    def update(self, idx, P):
        """Running mean of the observations."""
        c = self.count[idx][:, None]
        self.pos[idx] = (self.pos[idx] * c + P) / (c + 1)
        self.count[idx] += 1


def track(rec, verbose=True):
    cal = rec.calib
    name = "CROSS_LAS_L_SCAN" if rec.meta["kind"] == "cross" else "LAS_L_SCAN"
    tri = LaserTriangulator(cal.find(name, rec.w))
    fams = families(cal)
    mmap = MarkerMap()
    poses = {}
    R, t = np.eye(3), np.zeros(3)
    have_pose = False
    frames = []
    stats = []
    for i in range(len(rec)):
        L, Rimg = rec.pair(i)
        F, _, _ = mk.stereo_markers(tri, mk.detect(L), mk.detect(Rimg))
        how = "-"
        pose = None
        if len(mmap.pos) == 0:
            if len(F) >= 4:
                mmap.add(F)
                pose = (np.eye(3), np.zeros(3), np.arange(len(F)), np.arange(len(F)), 0.0)
                how = "init"
        else:
            pairs = mk.match_predicted(F, mmap.pos, R, t, radius=5.0) if have_pose else np.zeros((0, 2), int)
            if len(pairs) >= 3:
                Rn, tn = mk.kabsch(F[pairs[:, 0]], mmap.pos[pairs[:, 1]])
                err = np.linalg.norm(F[pairs[:, 0]] @ Rn.T + tn - mmap.pos[pairs[:, 1]], axis=1)
                keep = err < max(0.5, 3 * np.median(err))
                if keep.sum() >= 3:
                    pairs = pairs[keep]
                    Rn, tn = mk.kabsch(F[pairs[:, 0]], mmap.pos[pairs[:, 1]])
                    err = np.linalg.norm(F[pairs[:, 0]] @ Rn.T + tn - mmap.pos[pairs[:, 1]], axis=1)
                    if np.sqrt((err ** 2).mean()) < 0.5:
                        pose = (Rn, tn, pairs[:, 0], pairs[:, 1], float(np.sqrt((err ** 2).mean())))
                        how = "pred"
            if pose is None and len(F) >= 3:
                m = mk.match_constellation(F, mmap.pos)
                if m is not None and len(m[2]) >= 3 and m[3] < 0.5:
                    # re-associate everything with the found pose
                    pairs = mk.match_predicted(F, mmap.pos, m[0], m[1], radius=1.5)
                    if len(pairs) >= 3:
                        Rn, tn = mk.kabsch(F[pairs[:, 0]], mmap.pos[pairs[:, 1]])
                        err = np.linalg.norm(F[pairs[:, 0]] @ Rn.T + tn - mmap.pos[pairs[:, 1]], axis=1)
                        pose = (Rn, tn, pairs[:, 0], pairs[:, 1], float(np.sqrt((err ** 2).mean())))
                        how = "const"
        if pose is not None:
            R, t, fi, mi, rms = pose
            have_pose = True
            poses[i] = (R.copy(), t.copy())
            W = F @ R.T + t
            if how != "init":
                mmap.update(mi, W[fi])
                if len(fi) >= 4 and rms < 0.3:
                    new = np.setdiff1d(np.arange(len(F)), fi)
                    if len(new):
                        d = np.linalg.norm(W[new][:, None] - mmap.pos[None], axis=2).min(1)
                        new = new[d > 4.0]
                        if len(new):
                            mmap.add(W[new])
            out = tri.process(L, Rimg, fams[rec.family(i)])
            if len(out["points"]):
                frames.append((i, out["points"], out["strength"]))
            stats.append((i, len(F), len(fi), rms, len(out["points"]), how))
        else:
            have_pose = False
            stats.append((i, len(F), 0, np.nan, 0, how))
        if verbose and (i % 20 == 0 or how in ("const", "init")):
            s = stats[-1]
            print(f"frame {s[0]:4d}: markers {s[1]:2d} matched {s[2]:2d} rms {s[3]:.3f} mm  laser pts {s[4]:5d}  [{s[5]}]  map {len(mmap.pos)}")
    return poses, mmap, frames, stats


def main():
    path = sys.argv[1]
    rec = Recording(path)
    t0 = time.time()
    poses, mmap, frames, stats = track(rec)
    st = np.array([(s[1], s[2], s[3], s[4]) for s in stats], float)
    tracked = np.isfinite(st[:, 2])
    print(f"\ntracked {tracked.sum()} / {len(stats)} frames; map has {len(mmap.pos)} markers; "
          f"pose rms median {np.nanmedian(st[:, 2]):.3f} mm, p95 {np.nanpercentile(st[:, 2], 95):.3f} mm; "
          f"{time.time() - t0:.0f} s")
    pts, val = [], []
    for i, P, s in frames:
        R, t = poses[i]
        pts.append(P @ R.T + t)
        val.append(s)
    pts = np.vstack(pts)
    val = np.concatenate(val)
    print("merged points:", len(pts))
    np.save(path + "/cloud.npy", pts.astype(np.float32))
    np.save(path + "/markers.npy", mmap.pos)
    g = np.clip(val * 2, 40, 255).astype(np.uint8)
    write_ply(path + "/cloud.ply", pts, np.c_[g, g, g])
    np.save(path + "/poses.npy", np.array([np.r_[i, R.ravel(), t] for i, (R, t) in poses.items()]))


if __name__ == "__main__":
    main()
