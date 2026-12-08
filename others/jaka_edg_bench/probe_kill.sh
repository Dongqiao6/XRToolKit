#!/usr/bin/env bash
# Abnormal-stop (kill) test for the EDG dual-arm sender.
#
# SAFETY: run no-load, low speed, hardware e-stop reachable, human supervising.
# This deliberately SIGKILLs the process that sends servo commands, so the arm
# coasts briefly before the controller's watchdog stops it.
#
# Measurement: the controller only allows ONE SDK login per arm, so a second
# read-only `observe` login gets kicked (ret -3) and its normal-SDK login even
# collides with the EDG receiver port ("bind: Address already in use"). We
# therefore measure stop time from the EDG UDP stream with tcpdump (passive, no
# login, no kick). If tcpdump is unavailable we fall back to a manual run and
# tell you to measure physically.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BIN="$HERE/edg_dual_test"

LEFT="${LEFT:-192.168.71.37}"
RIGHT="${RIGHT:-192.168.71.36}"
CLIENT="${CLIENT:-192.168.71.51}"
KILL_AFTER="${KILL_AFTER:-5}"
TOTAL="${TOTAL:-15}"
DRIFT="${DRIFT:-1.0}"
IFACE="${IFACE:-eno1}"

cd "$HERE"
echo "== abnormal-stop (kill) test =="
echo "left=$LEFT right=$RIGHT client=$CLIENT drift=$DRIFT deg/s kill_after=${KILL_AFTER}s"

TRACE="edg_trace.txt"
rm -f "$TRACE"

if command -v tcpdump >/dev/null 2>&1; then
  # tcpdump needs root. Authenticate sudo ONCE (cached ~15 min) so the
  # background capture below can run without re-prompting.
  if ! sudo -n true >/dev/null 2>&1; then
    echo "tcpdump needs sudo. Enter your password once (caches ~15 min):"
    if ! sudo -v; then
      echo "sudo auth failed -> skip precise stop timing (fall back to physical)."
      HAVE_TCPDUMP=0
    else
      HAVE_TCPDUMP=1
    fi
  else
    HAVE_TCPDUMP=1
  fi
  if [ "${HAVE_TCPDUMP:-0}" = "1" ]; then
    echo "== tcpdump: capturing EDG UDP on $IFACE (ports 10010/10011) -> $TRACE =="
    sudo -n tcpdump -i "$IFACE" -nn -tt -l \
      "udp and (dst port 10010 or dst port 10011)" > "$TRACE" 2>/dev/null &
    TCPID=$!
  fi
else
  echo "NOTE: tcpdump not installed; measure slide physically."
fi

echo "== starting dual-arm EDG sender (drift $DRIFT deg/s on joint 6) =="
"$BIN" dual --left "$LEFT" --right "$RIGHT" --client "$CLIENT" \
  --left-port 10010 --right-port 10011 \
  --rate 125 --duration "$TOTAL" --vel-deg-s "$DRIFT" --joint 5 \
  --fb-hz 125 \
  > dual.log 2>&1 &
DPID=$!

sleep "$KILL_AFTER"
KILL_TS="$(date +%s.%N)"
echo "== SIGKILL sender pid=$DPID at t=$KILL_TS =="
kill -9 "$DPID" 2>/dev/null || { echo "sender already exited (check dual.log)"; }

# give the controller's watchdog window (~300 ms) + margin, then stop capture
sleep 1
if [ -n "${TCPID:-}" ]; then
  sudo -n kill -INT "$TCPID" 2>/dev/null || true
  sleep 0.3
fi
wait "$DPID" 2>/dev/null || true

echo "== sender log tail =="
tail -n 16 dual.log || true

# The sender flushed its EDG feedback (joint positions) every cycle at 125 Hz,
# so the newest fb.csv holds the arm's position right up to ~8 ms before the kill.
echo "== state at death (from sender's flushed EDG feedback) =="
python3 - "$HERE" <<'PY'
import csv, glob, os, sys
here = sys.argv[1]
cands = sorted(glob.glob(os.path.join(here, "edg_dual_*_fb.csv")), key=os.path.getmtime)
if not cands:
    print("no fb.csv found"); sys.exit(0)
fb = cands[-1]
rows = list(csv.DictReader(open(fb)))
if not rows:
    print(f"{os.path.basename(fb)}: empty (no feedback flushed)"); sys.exit(0)
r = rows[-1]
print(f"file={os.path.basename(fb)}  rows={len(rows)}")
print(f"last jL5={float(r['jL5']):.5f} rad  jR5={float(r['jR5']):.5f} rad")
# velocity from last few samples (deg/s)
def vel(col):
    xs = [float(x[col]) for x in rows[-6:]]
    ts = [float(x['t_s']) for x in rows[-6:]]
    if len(xs) > 1 and ts[-1] > ts[0]:
        return (xs[-1] - xs[0]) / (ts[-1] - ts[0]) * 57.2958
    return 0.0
vl, vr = vel('jL5'), vel('jR5')
print(f"velocity at death: left {vl:+.2f} deg/s, right {vr:+.2f} deg/s")
print(f"estimated coast @300ms watchdog: left {abs(vl)*0.3:.2f} deg, right {abs(vr)*0.3:.2f} deg (upper bound)")
PY

if [ -s "$TRACE" ]; then
  echo "== EDG UDP stop analysis =="
  python3 "$HERE/analyze_trace.py" "$TRACE" --kill-time "$KILL_TS"
else
  echo "== no tcpdump trace captured =="
  echo "   (fb.csv above gives velocity at death; true slide needs the trace.)"
  echo "   If tcpdump ran but $TRACE is empty, the filter may be wrong."
  echo "   Debug: run a broad capture during a short dual test:"
  echo "     sudo tcpdump -i $IFACE -nn udp"
  echo "   and check which ports the EDG frames actually use."
fi
echo "done"
