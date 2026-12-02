"""Factory calibration stored in the scanner's flash.

Flash layout (address, max size) comes from the vendor SDK's section table;
every section starts with a 48-byte header:

    u32 type | u32 crc | u32 payload size | u32 address | u32 version | u32 unix time | 24 bytes reserved

and the payload starts with ``u32 tag | u32 entry count | u32 entry size``.
"""
from __future__ import annotations

import json
import struct
from dataclasses import dataclass, field

import numpy as np

SECTION_LINE_LASER = (0x46447311, 0x200000)
SECTION_LIGHT_PLANE = (0x46447314, 0x211000)
SECTION_RECTIFY_KK = (0x46447308, 0x0B0000)
SECTION_D2D = (0x4644730A, 0x0B4000)
HEADER = 48


def read_section(dev, section):
    typ, addr = section
    h = dev.read_flash(addr, HEADER)
    t, _crc, size, a, _ver, ts = struct.unpack_from("<6I", h)
    if t != typ or a != addr or not 0 < size < 0x100000:
        raise IOError(f"flash section {typ:#x} missing or blank")
    return ts, dev.read_flash(addr + HEADER, size)


def _cam(e, off):
    fx, fy, cx, cy, w, h = struct.unpack_from("<4f2H", e, off)
    k1, k2, k3, k4, k5, k6, p1, p2 = struct.unpack_from("<8f", e, off + 20)
    K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]], np.float64)
    D = np.array([k1, k2, p1, p2, k3, k4, k5, k6], np.float64)  # OpenCV order
    return K, D, (w, h)


@dataclass
class StereoCalib:
    name: str
    size: tuple
    Kl: np.ndarray
    Dl: np.ndarray
    Kr: np.ndarray
    Dr: np.ndarray
    Kc: np.ndarray
    Dc: np.ndarray
    color_size: tuple
    R: np.ndarray      # X_right = R @ X_left + T   (mm)
    T: np.ndarray
    Rc: np.ndarray     # X_color = Rc @ X_left + Tc (mm)
    Tc: np.ndarray


@dataclass
class Calibration:
    timestamp: int = 0
    stereo: list = field(default_factory=list)   # StereoCalib entries
    planes: np.ndarray = None    # (7, 4)  parallel-line planes
    cones: np.ndarray = None     # (22, 7) apex xyz, axis xyz, half-angle deg

    def find(self, name, width):
        for s in self.stereo:
            if s.name == name and s.size[0] == width:
                return s
        raise KeyError((name, width))


def parse_line_laser(payload):
    _tag, count, esize = struct.unpack_from("<III", payload)
    out = []
    for k in range(count):
        e = payload[12 + k * esize: 12 + (k + 1) * esize]
        raw = e[16:32]
        name = "CROSS_LAS_L_SCAN" if raw.startswith(b"CROSS") else "LAS_L_SCAN"
        Kl, Dl, size = _cam(e, 44)
        Kr, Dr, _ = _cam(e, 96)
        Kc, Dc, csize = _cam(e, 148)
        R = np.array(struct.unpack_from("<9f", e, 200), np.float64).reshape(3, 3)
        T = np.array(struct.unpack_from("<3f", e, 236), np.float64)
        Rc = np.array(struct.unpack_from("<9f", e, 248), np.float64).reshape(3, 3)
        Tc = np.array(struct.unpack_from("<3f", e, 284), np.float64)
        out.append(StereoCalib(name, size, Kl, Dl, Kr, Dr, Kc, Dc, csize, R, T, Rc, Tc))
    return out


def parse_light_planes(payload):
    _tag, _count, esize = struct.unpack_from("<III", payload)
    e = payload[12:12 + esize]
    rows = np.frombuffer(e[: (len(e) // 40) * 40], "<f4").reshape(-1, 10).astype(np.float64)
    planes, cones = [], []
    for r in rows:
        if not r.any():
            continue
        if r[4:].any():          # apex(3) axis(3) angle 0 0 rms
            cones.append(r[:7])
        else:                    # 4 plane coefficients
            planes.append(r[:4])
    return np.array(planes), np.array(cones)


def load_from_device(dev):
    c = Calibration()
    c.timestamp, p = read_section(dev, SECTION_LINE_LASER)
    c.stereo = parse_line_laser(p)
    _, p = read_section(dev, SECTION_LIGHT_PLANE)
    c.planes, c.cones = parse_light_planes(p)
    return c


def save(c, path):
    def a(x):
        return np.asarray(x).tolist()
    json.dump({
        "timestamp": c.timestamp,
        "stereo": [{k: (a(v) if isinstance(v, np.ndarray) else v) for k, v in s.__dict__.items()}
                   for s in c.stereo],
        "planes": a(c.planes), "cones": a(c.cones)}, open(path, "w"), indent=1)


def load(path):
    j = json.load(open(path))
    c = Calibration(timestamp=j["timestamp"])
    for s in j["stereo"]:
        kw = {k: (np.array(v, np.float64) if isinstance(v, list) and k not in ("size", "color_size") else v)
              for k, v in s.items()}
        kw["size"], kw["color_size"] = tuple(s["size"]), tuple(s["color_size"])
        c.stereo.append(StereoCalib(**kw))
    c.planes = np.array(j["planes"], np.float64)
    c.cones = np.array(j["cones"], np.float64)
    return c
