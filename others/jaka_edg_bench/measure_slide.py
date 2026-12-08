#!/usr/bin/env python3
"""Measure the actual stop slide: final joint-5 position (fresh read-only login)
minus the position at kill (last row of the sender's fb.csv).

Run AFTER the kill test, once the controller's EDG session has closed (~1.5 s
after SIGKILL). Requires the sender's fb.csv (flushed at 125 Hz) for the
at-kill position.

Usage:
    python3 measure_slide.py --left 192.168.71.37 --right 192.168.71.36 \
        --drift-deg-s 1.0 [--bin ./edg_dual_test] [--here .]
"""
import argparse
import csv
import glob
import os
import subprocess
import sys


def last_j5(csv_path):
    rows = list(csv.DictReader(open(csv_path)))
    return float(rows[-1]["j5"])


def read_final(bin_, ip, here):
    out = os.path.join("/tmp", f"final_{ip.replace('.', '_')}.csv")
    subprocess.run([bin_, "observe", "--ip", ip, "--rate", "5",
                    "--duration", "1", "--out", out],
                   cwd=here, capture_output=True, timeout=20)
    return last_j5(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--left", default="192.168.71.37")
    ap.add_argument("--right", default="192.168.71.36")
    ap.add_argument("--drift-deg-s", type=float, default=1.0)
    ap.add_argument("--bin", default="./edg_dual_test")
    ap.add_argument("--here", default=".")
    args = ap.parse_args()

    fb = sorted(glob.glob(os.path.join(args.here, "edg_dual_*_fb.csv")),
                key=os.path.getmtime)[-1]
    rows = list(csv.DictReader(open(fb)))
    at_kill = (float(rows[-1]["jL5"]), float(rows[-1]["jR5"]))

    L = read_final(args.bin, args.left, args.here)
    R = read_final(args.bin, args.right, args.here)

    degL = (L - at_kill[0]) * 57.2958
    degR = (R - at_kill[1]) * 57.2958
    msL = degL / args.drift_deg_s * 1000.0
    msR = degR / args.drift_deg_s * 1000.0

    print(f"at-kill j5 : left {at_kill[0]:.5f} rad   right {at_kill[1]:.5f} rad")
    print(f"final  j5  : left {L:.5f} rad   right {R:.5f} rad")
    print(f"slide      : left {degL:+.3f} deg (~{msL:+.0f} ms @ {args.drift_deg_s} deg/s)")
    print(f"             right {degR:+.3f} deg (~{msR:+.0f} ms @ {args.drift_deg_s} deg/s)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
