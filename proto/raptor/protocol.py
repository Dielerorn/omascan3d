"""Orbbec vendor command channel for the Creality Raptor Pro.

The scanner's first UVC function carries an extension unit (GUID
a55751a1-f3c5-4a5e-8d5a-6854b8fa2716, unit id 4) with three controls of
64, 512 and 1024 bytes.  A request is written with SET_CUR and the reply is
read back with GET_CUR.  The framing is Orbbec's "host protocol" (the same
one the MIT-licensed OrbbecSDK_v2 documents in src/device/protocol).

    request : magic 0x4D47 | payload half-words | opcode | request id | payload
    response: magic 0x4252 | payload half-words | opcode | request id | error | data
"""
from __future__ import annotations

import ctypes
import errno
import fcntl
import glob
import os
import struct
import time

UVCIOC_CTRL_QUERY = 0xC0107521
UVC_SET_CUR, UVC_GET_CUR, UVC_GET_LEN = 0x01, 0x81, 0x85

REQ_MAGIC, RESP_MAGIC = 0x4D47, 0x4252

OP_GET_PROPERTY = 1
OP_SET_PROPERTY = 2
OP_GET_STRUCT = 3
OP_SET_STRUCT = 4
OP_HEARTBEAT = 5
OP_READ_FLASH = 25
OP_SET_STRUCT_V11 = 28
OP_INIT_READ_LIST, OP_READ_LIST, OP_FINISH_READ_LIST = 29, 30, 31
OP_PROTOCOL_VERSION = 0xFE

ERRORS = {1: "invalid request", 2: "unsupported", 3: "busy", 4: "forbidden",
          5: "command failed", 6: "not found", 0xFFFF: "unknown"}

VID, PID = 0x2BC5, 0x0C03


class DeviceError(IOError):
    def __init__(self, code, what=""):
        self.code = code
        super().__init__(f"{what}: device error {code} ({ERRORS.get(code, '?')})")


def find_nodes(vid=VID, pid=PID):
    """Map USB interface number -> /dev/videoN capture node for the scanner."""
    nodes = {}
    for path in sorted(glob.glob("/sys/class/video4linux/video*")):
        try:
            if open(path + "/index").read().strip() != "0":
                continue
            intf = os.path.realpath(path + "/device")
            usb = os.path.dirname(intf)
            if (int(open(usb + "/idVendor").read(), 16) != vid or
                    int(open(usb + "/idProduct").read(), 16) != pid):
                continue
            num = int(open(intf + "/bInterfaceNumber").read(), 16)
            nodes[num] = "/dev/" + os.path.basename(path)
        except (OSError, ValueError):
            continue
    return nodes


class Raptor:
    """Command channel to the scanner (no streaming here)."""

    UNIT = 4
    SELECTORS = ((2, 64), (1, 512), (3, 1024))

    def __init__(self, dev=None):
        if dev is None:
            nodes = find_nodes()
            if 0 not in nodes:
                raise FileNotFoundError("Raptor Pro not found")
            dev = nodes[0]
        self.dev = dev
        self.fd = os.open(dev, os.O_RDWR)
        self._rid = 0

    def close(self):
        if self.fd >= 0:
            os.close(self.fd)
            self.fd = -1

    def __enter__(self):
        return self

    def __exit__(self, *a):
        self.close()

    # -- transport ---------------------------------------------------------
    def _xu(self, selector, query, size, data=b""):
        buf = ctypes.create_string_buffer(bytes(data).ljust(size, b"\0"), size)
        arg = struct.pack("<BBBxH2xQ", self.UNIT, selector, query, size,
                          ctypes.addressof(buf))
        for attempt in range(8):
            try:
                fcntl.ioctl(self.fd, UVCIOC_CTRL_QUERY, arg)
                return buf.raw
            except OSError as e:
                if e.errno in (errno.EAGAIN, errno.EBUSY, errno.EPIPE) and attempt < 7:
                    time.sleep(0.01 * (attempt + 1))
                    continue
                raise

    @classmethod
    def _pick(cls, n):
        for sel, size in cls.SELECTORS:
            if n <= size:
                return sel, size
        raise ValueError(f"{n} bytes does not fit any control")

    def cmd(self, opcode, payload=b"", reply_len=64):
        """Send one request, return (error code, response data)."""
        self._rid = (self._rid + 1) & 0xFFFF
        if len(payload) & 1:
            payload += b"\0"
        req = struct.pack("<HHHH", REQ_MAGIC, len(payload) // 2, opcode, self._rid) + payload
        sel, size = self._pick(len(req))
        self._xu(sel, UVC_SET_CUR, size, req)
        sel, size = self._pick(reply_len)
        for _ in range(50):
            rep = self._xu(sel, UVC_GET_CUR, size)
            magic, half, op, rid, err = struct.unpack_from("<HHHHH", rep, 0)
            if magic != RESP_MAGIC:
                raise IOError(f"opcode {opcode}: no response (magic {magic:#06x})")
            if err == 3:
                time.sleep(0.02)
                continue
            return err, rep[10:10 + max(half * 2 - 2, 0)]
        return 3, b""

    # -- properties --------------------------------------------------------
    def get_range(self, pid):
        """(cur, max, min, default, step) as raw int32 values."""
        err, data = self.cmd(OP_GET_PROPERTY, struct.pack("<I", pid))
        if err:
            raise DeviceError(err, f"get property {pid}")
        return struct.unpack_from("<5i", data.ljust(20, b"\0"))

    def get(self, pid):
        return self.get_range(pid)[0]

    def get_float(self, pid):
        return struct.unpack("<f", struct.pack("<i", self.get(pid)))[0]

    def set(self, pid, value):
        err, _ = self.cmd(OP_SET_PROPERTY, struct.pack("<Ii", pid, int(value)))
        if err:
            raise DeviceError(err, f"set property {pid}={value}")

    def set_float(self, pid, value):
        self.set(pid, struct.unpack("<i", struct.pack("<f", float(value)))[0])

    # -- structures / lists --------------------------------------------------
    def get_struct(self, pid, reply_len=1024):
        err, data = self.cmd(OP_GET_STRUCT, struct.pack("<I", pid), reply_len)
        if err:
            raise DeviceError(err, f"get struct {pid}")
        return data

    def read_list(self, pid, chunk=252):
        err, data = self.cmd(OP_INIT_READ_LIST, struct.pack("<I", pid))
        if err:
            raise DeviceError(err, f"list {pid}")
        _ver, size = struct.unpack_from("<HI", data)
        out = b""
        try:
            while len(out) < size:
                n = min(chunk, size - len(out))
                err, d = self.cmd(OP_READ_LIST, struct.pack("<III", pid, len(out), n), 1024)
                if err:
                    raise DeviceError(err, f"list {pid} read")
                if len(d) < n:
                    raise IOError(f"list {pid}: short reply ({len(d)} of {n} bytes)")
                out += d[:n]
        finally:
            self.cmd(OP_FINISH_READ_LIST, struct.pack("<I", pid))
        return out

    def read_flash(self, addr, n, chunk=512):
        out = b""
        while len(out) < n:
            k = min(chunk, n - len(out))
            k += k & 1
            err, d = self.cmd(OP_READ_FLASH, struct.pack("<IH", addr + len(out), k // 2), 1024)
            if err:
                raise DeviceError(err, f"read flash {addr + len(out):#x}")
            if len(d) < k:
                raise IOError(f"flash {addr + len(out):#x}: short reply ({len(d)} of {k} bytes)")
            out += d[:k]
        return out[:n]

    # -- conveniences --------------------------------------------------------
    def version(self):
        d = self.get_struct(1000)
        f = struct.unpack_from("<16s16s16s16s16s16si16s16s", d)
        s = lambda b: b.split(b"\0")[0].decode(errors="replace")
        return {"firmware": s(f[0]), "hardware": s(f[1]), "chip": s(f[3]),
                "serial": s(f[5]), "name": (s(f[7]) + s(f[8])).strip()}

    def temperatures(self):
        d = self.get_struct(1003)
        return struct.unpack_from(f"<{len(d) // 4}f", d)

    def modes(self):
        """Depth/scan modes offered by the firmware: list of (name, raw 52-byte entry)."""
        d = self.read_list(4034)
        return [(d[i + 16:i + 48].split(b"\0")[0].decode(), d[i:i + 52])
                for i in range(0, len(d), 52)]

    def current_mode(self):
        d = self.get_struct(1043)
        return d[16:48].split(b"\0")[0].decode()

    def set_mode(self, name):
        """Switch scan mode.  No stream may be running."""
        for n, entry in self.modes():
            if n == name:
                err, _ = self.cmd(OP_SET_STRUCT_V11, struct.pack("<IH", 1043, 0) + entry)
                if err:
                    raise DeviceError(err, f"set mode {name}")
                return
        raise KeyError(name)
