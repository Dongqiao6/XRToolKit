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

if command -v tcpdump >/dev/null 2>&1 && sudo -n true >/dev/null 2>&1; then
  echo "== tcpdump: capturing EDG UDP on $IFACE (ports 10010/10011) =="
  sudo tcpdump -i "$IFACE" -nn -tt -l \
    "udp and (dst port 10010 or dst port 10011)" > "$TRACE" 2>/dev/null &
  TCPID=$!
else
  echo "NOTE: tcpdump (with passwordless sudo) not available -> no precise stop timing."
  echo "      Install once: sudo apt-get install -y tcpdump  (then run with sudo)"
  echo "      Falling back to manual observation; measure slide physically."
fi

echo "== starting dual-arm EDG sender (drift $DRIFT deg/s on joint 6) =="
"$BIN" dual --left "$LEFT" --right "$RIGHT" --client "$CLIENT" \
  --left-port 10010 --right-port 10011 \
  --rate 125 --duration "$TOTAL" --vel-deg-s "$DRIFT" --joint 5 \
  > dual.log 2>&1 &
DPID=$!

sleep "$KILL_AFTER"
KILL_TS="$(date +%s.%N)"
echo "== SIGKILL sender pid=$DPID at t=$KILL_TS =="
kill -9 "$DPID" 2>/dev/null || { echo "sender already exited (check dual.log)"; }

# give the controller's watchdog window (~300 ms) + margin, then stop capture
sleep 1
if [ -n "${TCPID:-}" ]; then
  sudo kill -INT "$TCPID" 2>/dev/null || true
  sleep 0.3
fi
wait "$DPID" 2>/dev/null || true

echo "== sender log tail =="
tail -n 16 dual.log || true

if [ -s "$TRACE" ]; then
  echo "== EDG UDP stop analysis =="
  python3 "$HERE/analyze_trace.py" "$TRACE" --kill-time "$KILL_TS"
else
  echo "== no tcpdump trace; measure stop physically =="
  echo "   expected watchdog window: ~200-300 ms at ${DRIFT} deg/s ="
  echo "   ~$(python3 -c "print(round($DRIFT*0.3/1.0,2))") deg of coast (upper bound)."
fi
echo "done"
