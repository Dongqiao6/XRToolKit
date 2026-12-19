#!/usr/bin/env python3
"""Analyze the observe_*.csv written by `edg_dual_test observe`.

Purpose: for the abnormal-stop (kill) test, measure (a) whether the read-only
second login kept returning joint positions during EDG, and (b) how long the
arm slid and how far, using the joint angles it logged.

Usage:
    python3 analyze_stop.py observe_<ts>.csv [--kill-time T]

If --kill-time is omitted, we infer the stop by looking for the last sample
where joint speed is still above threshold; the "kill" reference is the last
high-speed sample. Pass the exact SIGKILL timestamp (seconds, same clock as the
CSV's t_s) to get a precise stop delay.
"""
import argparse
import csv
import math
import sys


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv_path")
    ap.add_argument("--kill-time", type=float, default=None,
                    help="SIGKILL time in seconds (same clock as CSV t_s)")
    ap.add_argument("--stop-threshold-deg-s", type=float, default=0.5,
                    help="joint speed below which a joint counts as stopped")
    ap.add_argument("--hold-window", type=int, default=5,
                    help="consecutive samples below threshold to declare stopped")
    args = ap.parse_args()

    rows = []
    codes_pos = {}
    codes_ts = {}
    with open(args.csv_path) as f:
        rd = csv.DictReader(f)
        for r in rd:
            rows.append(r)
            codes_pos[r["ret_pos"]] = codes_pos.get(r["ret_pos"], 0) + 1
            codes_ts[r["ret_ts"]] = codes_ts.get(r["ret_ts"], 0) + 1

    if not rows:
        print("no rows")
        return 1

    print("rows:", len(rows))
    print("get_actual_joint_position return codes:", codes_pos)
    print("get_torque_sensor_data   return codes:", codes_ts)

    t = [float(r["t_s"]) for r in rows]
    j = [[float(r[f"j{k}"]) for k in range(6)] for r in rows]
    n = len(rows)
    thr = math.radians(args.stop_threshold_deg_s)

    # Joint speed = |delta angle| / delta time, in rad/s.
    speed = [[0.0] * 6 for _ in range(n)]
    for i in range(1, n):
        dt = t[i] - t[i - 1]
        if dt <= 0:
            continue
        for k in range(6):
            speed[i][k] = abs(j[i][k] - j[i - 1][k]) / dt
    max_speed = [max(speed[i]) for i in range(n)]

    # Declare a sample "stopped" when all joints are below threshold.
    stopped = [max_speed[i] < thr for i in range(n)]

    # Find the first index where stopped holds for `hold_window` consecutive samples.
    stop_idx = None
    run = 0
    for i in range(n):
        run = run + 1 if stopped[i] else 0
        if run >= args.hold_window:
            stop_idx = i - run + 1
            break

    # Reference "moving ended" = last index above threshold.
    last_moving = max((i for i in range(n) if max_speed[i] >= thr), default=None)

    if stop_idx is None:
        print("arm never stopped (speed above threshold for whole log)")
        return 0

    if args.kill_time is not None:
        kill_t = args.kill_time
        # first sample at/after kill time
        ref_idx = next((i for i in range(n) if t[i] >= kill_t - 1e-9), 0)
        delay = t[stop_idx] - kill_t
        print(f"kill_time={kill_t:.4f} s  stop_time={t[stop_idx]:.4f} s  "
              f"stop_delay={delay*1000:.1f} ms")
    else:
        ref_idx = last_moving if last_moving is not None else 0
        delay = t[stop_idx] - (t[ref_idx] if ref_idx is not None else t[0])
        print(f"(no --kill-time) last_moving_sample={t[last_moving]:.4f} s "
              f"stop_time={t[stop_idx]:.4f} s  gap={delay*1000:.1f} ms")

    # Angular travel (rad) after the reference point until stop.
    if last_moving is not None and stop_idx > last_moving:
        travel_rad = 0.0
        for i in range(last_moving, min(stop_idx + 1, n)):
            for k in range(6):
                if i + 1 < n:
                    travel_rad += abs(j[i + 1][k] - j[i][k])
        print(f"angular travel after moving ended: {travel_rad:.5f} rad "
              f"({math.degrees(travel_rad):.3f} deg total across 6 joints)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
