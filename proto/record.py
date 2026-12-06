#!/usr/bin/env python3
"""Record a raw stereo sequence from the Raptor Pro for offline development.

    record.py nir     out_dir [--seconds 30]
    record.py cross   out_dir
    record.py parallel out_dir

Writes frames.bin (left then right image per pair, already un-mirrored),
index.csv (timestamp, family hint) and meta.json (mode, sizes, calibration).
"""
import argparse
import json
import os
import struct
import subprocess
import sys
import time

import numpy as np

from raptor import calib, props as P
from raptor.laser import slant
from raptor.protocol import Raptor, find_nodes, DeviceError
from raptor.v4l2cap import StereoCapture, CID_GAIN

MODES = {
    "nir": ("Sensor Crop Speckle Scan", 1280, 800),
    "nirbin": ("Sensor Binned Speckle Scan", 960, 600),
    "cross": ("Laser Lines Scan", 1920, 1200),
    "parallel": ("Laser Lines Scan", 1920, 1200),
}


def notify(title, body="", urgency="normal"):
    try:
        subprocess.run(["notify-send", "-u", urgency, "-t", "4000", "-a", "omascan3d", title, body],
                       timeout=3, check=False)
    except Exception:
        pass


def distance_mm(kind, left, right, cal, depth):
    """Rough median distance of what the scanner is looking at."""
    try:
        if kind.startswith("nir"):
            import cv2
            l = cv2.resize(left, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA)
            r = cv2.resize(right, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA)
            half = 176
            l = cv2.copyMakeBorder(l, 0, 0, half, 0, cv2.BORDER_CONSTANT, value=0)
            r = cv2.copyMakeBorder(r, 0, 0, half, 0, cv2.BORDER_CONSTANT, value=0)
            sg = cv2.StereoSGBM.create(minDisparity=-half, numDisparities=2 * half, blockSize=7,
                                       P1=8 * 49, P2=32 * 49, uniquenessRatio=15,
                                       speckleWindowSize=100, speckleRange=2)
            d = sg.compute(l, r).astype(np.float32)[:, half:] / 16.0 * 2
            v = d[d > -2 * half + 2]
            if v.size < 5000:
                return None
            return float(np.median(depth["focal"] * depth["baseline"] / (v + depth["disp_offset"])))
        from raptor.laser import LaserTriangulator, families
        name = "CROSS_LAS_L_SCAN" if kind == "cross" else "LAS_L_SCAN"
        tri = LaserTriangulator(cal.find(name, left.shape[1]))
        fams = families(cal)
        best = None
        for fn in (("cross_a", "cross_b") if kind == "cross" else ("parallel",)):
            out = tri.process(left, right, fams[fn], refine=False)
            if len(out["points"]) > 300:
                best = float(np.median(out["points"][:, 2]))
        return best
    except Exception:
        return None


def lasers_off(dev):
    for pid in (P.LASER_LINE, P.LASER_2, P.LASER_3, P.LIGHT_IR_BLUE):
        try:
            dev.set(pid, 0)
        except DeviceError:
            pass


def setup(dev, kind, args):
    mode, w, h = MODES[kind]
    if dev.current_mode() != mode:
        dev.set_mode(mode)
        time.sleep(0.5)
    if kind in ("cross", "parallel"):
        dev.set(P.IR_EXPOSURE, args.exposure)
        dev.set(P.LASER_PULSE_WIDTH, args.exposure)
        if kind == "cross":
            dev.set(P.LINE_LASER_MODE_SWITCH, 1)
            dev.set(P.LASER, 0)
            dev.set_float(P.LASER_2_CURRENT, args.current)
            dev.set_float(P.LASER_3_CURRENT, args.current)
            dev.set(P.LASER_2, 1)
            dev.set(P.LASER_3, 1)
        else:
            dev.set(P.LINE_LASER_MODE_SWITCH, 0)
            dev.set(P.LASER_2, 0)
            dev.set(P.LASER_3, 0)
            dev.set(P.LASER, 1)
        if args.markers:
            dev.set(P.LIGHT_IR_BLUE_LEVEL, args.markers)
            dev.set(P.LIGHT_IR_BLUE, 1)
        dev.set(P.LASER_LINE, 1)
    return mode, w, h


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("kind", choices=MODES)
    ap.add_argument("out")
    ap.add_argument("--seconds", type=float, default=30)
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--exposure", type=int, default=1000)
    ap.add_argument("--current", type=float, default=400000)
    ap.add_argument("--gain", type=int, default=1000)
    ap.add_argument("--markers", type=int, default=0, help="blue LED level 0-100 for marker dots")
    ap.add_argument("--countdown", type=int, default=5)
    ap.add_argument("--quiet", action="store_true")
    args = ap.parse_args()

    os.makedirs(args.out, exist_ok=True)
    nodes = find_nodes()
    dev = Raptor(nodes[0])
    cap = None
    restore = {}
    try:
        cal = calib.load_from_device(dev)
        calib.save(cal, os.path.join(args.out, "calibration.json"))
        for pid in (P.IR_EXPOSURE, P.LASER_PULSE_WIDTH, P.LINE_LASER_MODE_SWITCH, P.LASER):
            restore[pid] = dev.get(pid)
        cur = (dev.get_float(P.LASER_2_CURRENT), dev.get_float(P.LASER_3_CURRENT))
        mode, w, h = setup(dev, args.kind, args)
        depth = None
        if args.kind.startswith("nir"):
            d = dev.read_list(4026)
            _, baseline, _, focal, _, off, _ = struct.unpack_from("<I5fi", d)
            a = dev.read_list(4027)
            intr = [struct.unpack_from("<4f2h", a, i) for i in range(0, len(a), 152)]
            depth = {"baseline": baseline, "focal": focal, "disp_offset": off,
                     "align_intrinsics": intr}
        meta = {"kind": args.kind, "mode": mode, "width": w, "height": h, "fps": args.fps,
                "exposure": args.exposure, "current": args.current, "gain": args.gain,
                "markers": args.markers, "depth": depth, "version": dev.version(),
                "temperature": list(dev.temperatures()[:4])}
        cap = StereoCapture(nodes[0], nodes[2], w, h, args.fps)
        for c in (cap.left, cap.right):
            c.set_ctrl(CID_GAIN, args.gain)
        cap.start()
        for _ in range(10):
            cap.read_pair()
        if not args.quiet:
            for s in range(args.countdown, 0, -1):
                if s == args.countdown or s <= 3:
                    pr = cap.read_pair(1.0)
                    dist = None
                    if pr is not None:
                        dist = distance_mm(args.kind, np.ascontiguousarray(pr[2][:, ::-1]),
                                           np.ascontiguousarray(pr[1][:, ::-1]), cal, depth)
                    where = f"distance {dist / 10:.0f} cm (aim for 25-35)" if dist else "nothing in range yet"
                    meta.setdefault("distance_mm", []).append(dist)
                    notify(f"omascan3d: recording in {s}", f"{args.kind} sweep, {args.seconds:.0f} s - {where}")
                t_end = time.time() + 1
                while time.time() < t_end:
                    cap.read_pair(0.2)
            notify("omascan3d: RECORDING", "move the scanner slowly", "critical")
        n = 0
        dropped = 0
        last = None
        t0 = time.time()
        with open(os.path.join(args.out, "frames.bin"), "wb", buffering=0) as fb, \
                open(os.path.join(args.out, "index.csv"), "w") as fi:
            fi.write("ts,dt_lr,slant_dr,slant_dl,max\n")
            while time.time() - t0 < args.seconds:
                pair = cap.read_pair(1.0)
                if pair is None:
                    continue
                ts, a, b, dt = pair                 # a: interface 0 (right), b: interface 2 (left)
                left = np.ascontiguousarray(b[:, ::-1])
                right = np.ascontiguousarray(a[:, ::-1])
                fb.write(left.tobytes())
                fb.write(right.tobytes())
                if last is not None and ts - last > 1.5 / args.fps:
                    dropped += int(round((ts - last) * args.fps)) - 1
                last = ts
                dr, dl, _ = slant(left) if args.kind in ("cross", "parallel") else (0, 0, 0)
                fi.write(f"{ts:.6f},{dt:.6f},{dr},{dl},{int(left.max())}\n")
                n += 1
        meta.update(frames=n, dropped=dropped, seconds=time.time() - t0)
        json.dump(meta, open(os.path.join(args.out, "meta.json"), "w"), indent=1)
        print(json.dumps({"frames": n, "dropped": dropped, "fps": round(n / (time.time() - t0), 2),
                          "out": args.out}))
        if not args.quiet:
            notify("omascan3d: done", f"{n} frames recorded")
    finally:
        try:
            lasers_off(dev)
            if cap:
                cap.close()
            for pid, v in restore.items():
                try:
                    dev.set(pid, v)
                except DeviceError:
                    pass
            dev.set_float(P.LASER_2_CURRENT, 800000)
            dev.set_float(P.LASER_3_CURRENT, 800000)
            if dev.current_mode() != "Laser Lines Scan":
                dev.set_mode("Laser Lines Scan")
        except Exception as e:                      # device may already be re-enumerating
            print("cleanup:", e, file=sys.stderr)
        dev.close()


def wait_for_device(timeout=20):
    end = time.time() + timeout
    while time.time() < end:
        n = find_nodes()
        if 0 in n and 2 in n:
            time.sleep(1.0)
            return True
        time.sleep(0.5)
    return False


if __name__ == "__main__":
    for attempt in range(3):
        try:
            if not wait_for_device():
                sys.exit("scanner not found")
            main()
            break
        except OSError as e:
            if attempt == 2:
                raise
            print(f"device dropped ({e}); waiting for it to come back", file=sys.stderr)
            time.sleep(4)
