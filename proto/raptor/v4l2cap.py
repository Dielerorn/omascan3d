"""Small V4L2 mmap capture with kernel timestamps (no external deps)."""
from __future__ import annotations

import fcntl
import mmap
import os
import select
import struct

import numpy as np

VIDIOC_S_FMT = 0xC0D05605
VIDIOC_G_FMT = 0xC0D05604
VIDIOC_REQBUFS = 0xC0145608
VIDIOC_QUERYBUF = 0xC0585609
VIDIOC_QBUF = 0xC058560F
VIDIOC_DQBUF = 0xC0585611
VIDIOC_STREAMON = 0x40045612
VIDIOC_STREAMOFF = 0x40045613
VIDIOC_S_PARM = 0xC0CC5616
VIDIOC_G_CTRL = 0xC008561B
VIDIOC_S_CTRL = 0xC008561C

BUF_CAPTURE = 1
MEM_MMAP = 1

CID_GAIN = 0x00980913
CID_EXPOSURE_AUTO = 0x009A0901
CID_EXPOSURE_ABS = 0x009A0902


def fourcc(s):
    return struct.unpack("<I", s.encode())[0]


class Capture:
    def __init__(self, dev, width, height, fmt="GREY", fps=30, nbuf=6):
        self.dev = dev
        self.fd = os.open(dev, os.O_RDWR | os.O_NONBLOCK)
        self.maps = []
        self.streaming = False
        f = bytearray(208)
        struct.pack_into("<I4xIIII", f, 0, BUF_CAPTURE, width, height, fourcc(fmt), 1)
        fcntl.ioctl(self.fd, VIDIOC_S_FMT, f)
        _, self.width, self.height, self.pixfmt, _, self.stride, self.size = \
            struct.unpack_from("<I4xIIIIII", f, 0)
        if (self.width, self.height) != (width, height) or self.pixfmt != fourcc(fmt):
            raise IOError(f"{dev}: got {self.width}x{self.height} {self.pixfmt:#x}")
        p = bytearray(204)
        struct.pack_into("<IIIII", p, 0, BUF_CAPTURE, 0, 0, 1, fps)
        fcntl.ioctl(self.fd, VIDIOC_S_PARM, p)
        self.fps = struct.unpack_from("<I", p, 16)[0] / max(1, struct.unpack_from("<I", p, 12)[0])
        r = bytearray(20)
        struct.pack_into("<III", r, 0, nbuf, BUF_CAPTURE, MEM_MMAP)
        fcntl.ioctl(self.fd, VIDIOC_REQBUFS, r)
        n = struct.unpack_from("<I", r, 0)[0]
        for i in range(n):
            b = bytearray(88)
            struct.pack_into("<II", b, 0, i, BUF_CAPTURE)
            struct.pack_into("<I", b, 60, MEM_MMAP)
            fcntl.ioctl(self.fd, VIDIOC_QUERYBUF, b)
            off = struct.unpack_from("<I", b, 64)[0]
            length = struct.unpack_from("<I", b, 72)[0]
            self.maps.append(mmap.mmap(self.fd, length, mmap.MAP_SHARED,
                                       mmap.PROT_READ | mmap.PROT_WRITE, offset=off))
            fcntl.ioctl(self.fd, VIDIOC_QBUF, b)

    def set_ctrl(self, cid, value):
        fcntl.ioctl(self.fd, VIDIOC_S_CTRL, struct.pack("<Ii", cid, value))

    def get_ctrl(self, cid):
        b = bytearray(struct.pack("<Ii", cid, 0))
        fcntl.ioctl(self.fd, VIDIOC_G_CTRL, b)
        return struct.unpack_from("<i", b, 4)[0]

    def start(self):
        fcntl.ioctl(self.fd, VIDIOC_STREAMON, struct.pack("<I", BUF_CAPTURE))
        self.streaming = True

    def stop(self):
        if self.streaming:
            fcntl.ioctl(self.fd, VIDIOC_STREAMOFF, struct.pack("<I", BUF_CAPTURE))
            self.streaming = False

    def read(self, timeout=2.0):
        """Return (timestamp seconds, sequence, data bytes) or None on timeout."""
        r, _, _ = select.select([self.fd], [], [], timeout)
        if not r:
            return None
        return self.read_nowait()

    def read_nowait(self):
        b = bytearray(88)
        struct.pack_into("<II", b, 0, 0, BUF_CAPTURE)
        struct.pack_into("<I", b, 60, MEM_MMAP)
        try:
            fcntl.ioctl(self.fd, VIDIOC_DQBUF, b)
        except BlockingIOError:
            return None
        idx, _, used = struct.unpack_from("<III", b, 0)
        sec, usec = struct.unpack_from("<qq", b, 24)
        seq = struct.unpack_from("<I", b, 56)[0]
        data = bytes(self.maps[idx][:used])
        fcntl.ioctl(self.fd, VIDIOC_QBUF, b)
        return sec + usec * 1e-6, seq, data

    def read_gray(self, timeout=2.0):
        fr = self.read(timeout)
        if fr is None or len(fr[2]) < self.width * self.height:
            return None
        ts, seq, data = fr
        return ts, seq, np.frombuffer(data, np.uint8, self.width * self.height).reshape(self.height, self.width)

    def close(self):
        try:
            self.stop()
        except OSError:
            pass
        for m in self.maps:
            m.close()
        self.maps = []
        if self.fd >= 0:
            os.close(self.fd)
            self.fd = -1


class StereoCapture:
    """Left + right mono cameras, paired by kernel timestamp."""

    def __init__(self, left_dev, right_dev, width=1920, height=1200, fps=30):
        self.left = Capture(left_dev, width, height, "GREY", fps)
        self.right = Capture(right_dev, width, height, "GREY", fps)
        self.period = 1.0 / fps
        self._ql, self._qr = [], []

    def start(self):
        self.left.start()
        self.right.start()

    def read_pair(self, timeout=2.0):
        """Return (ts, left image, right image, dt) for the next matched pair."""
        import time
        end = time.time() + timeout
        while time.time() < end:
            r, _, _ = select.select([self.left.fd, self.right.fd], [], [], 0.2)
            for cap, q in ((self.left, self._ql), (self.right, self._qr)):
                if cap.fd in r:
                    fr = cap.read_nowait()
                    if fr and len(fr[2]) >= cap.width * cap.height:
                        q.append(fr)
            while self._ql and self._qr:
                dt = self._ql[0][0] - self._qr[0][0]
                if abs(dt) < self.period * 0.4:
                    l, rr = self._ql.pop(0), self._qr.pop(0)
                    shape = (self.left.height, self.left.width)
                    n = shape[0] * shape[1]
                    return (l[0], np.frombuffer(l[2], np.uint8, n).reshape(shape),
                            np.frombuffer(rr[2], np.uint8, n).reshape(shape), dt)
                (self._ql if dt < 0 else self._qr).pop(0)
        return None

    def close(self):
        self.left.close()
        self.right.close()
