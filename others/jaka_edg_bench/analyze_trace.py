#!/usr/bin/env python3
"""Analyze a tcpdump `-tt` text trace of the EDG UDP stream to measure stop time.

The EDG sender is killed at --kill-time (epoch seconds, same clock as `date`).
The controller keeps pushing EDG feedback frames to the client port (10010/10011)
for its local watchdog window after the sender dies; the timestamp of the LAST
frame after the kill is our estimate of when the EDG session stopped.

Usage:
    sudo tcpdump -i eno1 -nn -tt -l 'udp and (dst port 10010 or dst port 10011)' > edg_trace.txt
    python3 analyze_trace.py edg_trace.txt --kill-time 1796716322.3294
"""
import argparse
import sys


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("trace")
    ap.add_argument("--kill-time", type=float, required=True)
    args = ap.parse_args()

    # Parse lines like: "1796716322.329362 IP 192.168.71.37.10000 > 192.168.71.51.10010: UDP, length 656"
    frames = []  # (ts, dst_port)
    with open(args.trace, errors="ignore") as f:
        for line in f:
            toks = line.split()
            if len(toks) < 4 or not toks[0][:1].isdigit():
                continue
            try:
                ts = float(toks[0])
            except ValueError:
                continue
            # destination token is the one after ">", like "192.168.71.51.10011:"
            dst = None
            for i, t in enumerate(toks):
                if t == ">" and i + 1 < len(toks):
                    dsttok = toks[i + 1].rstrip(":,")
                    parts = dsttok.split(".")
                    if parts and parts[-1].isdigit():
                        dst = int(parts[-1])
                    break
            if dst in (10010, 10011):
                frames.append((ts, dst))

    if not frames:
        print("no EDG UDP frames found in trace (wrong interface or filter?)")
        return 1

    after = [f for f in frames if f[0] >= args.kill_time - 1e-9]
    before = [f for f in frames if f[0] < args.kill_time - 1e-9]
    print(f"frames total={len(frames)} before_kill={len(before)} after_kill={len(after)}")

    for port in (10010, 10011):
        pf = [f for f in after if f[1] == port]
        if pf:
            last = max(t for t, _ in pf)
            first = min(t for t, _ in pf)
            n = len(pf)
            print(f"  port {port}: {n} frames after kill, "
                  f"last at +{(last - args.kill_time)*1000:.1f} ms, "
                  f"span {(last - first)*1000:.1f} ms")
        else:
            print(f"  port {port}: 0 frames after kill (stream stopped at/before kill)")

    # Estimate when the EDG UDP stream stopped (the EDG session close).
    last_all = max(t for t, _ in after) if after else None
    if last_all is not None:
        print(f"EDG stream stopped ~{(last_all - args.kill_time)*1000:.1f} ms after SIGKILL")
        print("NOTE: this is when the controller stopped pushing EDG feedback, i.e. the")
        print("      EDG SESSION close, NOT the physical stop. The arm can de-power earlier")
        print("      (vendor watchdog ~200-300 ms). Measure the true slide from the joint")
        print("      positions (fb.csv at kill vs a post-kill read), not from this stream.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
