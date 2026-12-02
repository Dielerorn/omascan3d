"""Minimal binary PLY writer and a software point-cloud renderer for quick looks."""
import numpy as np


def write_ply(path, pts, colors=None, normals=None, faces=None):
    pts = np.asarray(pts, np.float32)
    props = [("x", "f4"), ("y", "f4"), ("z", "f4")]
    cols = [pts[:, 0], pts[:, 1], pts[:, 2]]
    if normals is not None:
        n = np.asarray(normals, np.float32)
        props += [("nx", "f4"), ("ny", "f4"), ("nz", "f4")]
        cols += [n[:, 0], n[:, 1], n[:, 2]]
    if colors is not None:
        c = np.asarray(colors, np.uint8)
        props += [("red", "u1"), ("green", "u1"), ("blue", "u1")]
        cols += [c[:, 0], c[:, 1], c[:, 2]]
    v = np.empty(len(pts), dtype=props)
    for (name, _), col in zip(props, cols):
        v[name] = col
    names = {"f4": "float", "u1": "uchar"}
    with open(path, "wb") as f:
        head = ["ply", "format binary_little_endian 1.0", f"element vertex {len(pts)}"]
        head += [f"property {names[t]} {n}" for n, t in props]
        if faces is not None:
            head += [f"element face {len(faces)}", "property list uchar int vertex_indices"]
        head.append("end_header")
        f.write(("\n".join(head) + "\n").encode())
        f.write(v.tobytes())
        if faces is not None:
            fa = np.empty(len(faces), dtype=[("n", "u1"), ("i", "<i4", 3)])
            fa["n"] = 3
            fa["i"] = np.asarray(faces, np.int32)
            f.write(fa.tobytes())


def render(pts, size=(900, 700), view=None, shade=None, point=1):
    """Orthographic z-buffered render of a point cloud.  Returns a uint8 image.

    ``view`` is a 3x3 rotation applied to the centred points; depth shading by default.
    """
    import cv2
    P = np.asarray(pts, np.float64)
    P = P - np.median(P, axis=0)
    if view is not None:
        P = P @ np.asarray(view).T
    w, h = size
    span = np.percentile(np.abs(P[:, :2]), 99.5, axis=0) * 2.1
    s = min(w / span[0], h / span[1])
    u = np.round(P[:, 0] * s + w / 2).astype(int)
    v = np.round(P[:, 1] * s + h / 2).astype(int)
    ok = (u >= 0) & (u < w) & (v >= 0) & (v < h)
    u, v, z = u[ok], v[ok], P[ok, 2]
    order = np.argsort(-z)                       # far first, near overwrites
    u, v, z = u[order], v[order], z[order]
    zn = (z - np.percentile(z, 1)) / max(1e-6, np.percentile(z, 99) - np.percentile(z, 1))
    val = (255 - np.clip(zn, 0, 1) * 200).astype(np.uint8) if shade is None else shade[ok][order]
    img = np.zeros((h, w), np.uint8)
    img[v, u] = val
    if point > 1:
        img = cv2.dilate(img, np.ones((point, point), np.uint8))
    return img


def rot(ax, deg):
    a = np.radians(deg)
    c, s = np.cos(a), np.sin(a)
    if ax == "x":
        return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    if ax == "y":
        return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
