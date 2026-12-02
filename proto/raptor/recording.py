"""Read sequences written by record.py."""
import csv
import json
import os

import numpy as np

from . import calib


class Recording:
    def __init__(self, path):
        self.path = path
        self.meta = json.load(open(os.path.join(path, "meta.json")))
        self.calib = calib.load(os.path.join(path, "calibration.json"))
        self.w, self.h = self.meta["width"], self.meta["height"]
        self.index = list(csv.DictReader(open(os.path.join(path, "index.csv"))))
        self._f = open(os.path.join(path, "frames.bin"), "rb")
        self.n = min(len(self.index), os.path.getsize(os.path.join(path, "frames.bin")) // (2 * self.w * self.h))

    def __len__(self):
        return self.n

    def pair(self, i):
        size = self.w * self.h
        self._f.seek(2 * size * i)
        buf = self._f.read(2 * size)
        left = np.frombuffer(buf, np.uint8, size).reshape(self.h, self.w)
        right = np.frombuffer(buf, np.uint8, size, size).reshape(self.h, self.w)
        return left, right

    def ts(self, i):
        return float(self.index[i]["ts"])

    def family(self, i):
        """Which laser family lit frame i, from the line slant."""
        if self.meta["kind"] == "parallel":
            return "parallel"
        row = self.index[i]
        return "cross_a" if int(row["slant_dr"]) > int(row["slant_dl"]) else "cross_b"
