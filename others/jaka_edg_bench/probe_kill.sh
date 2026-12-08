#!/usr/bin/env bash
# Abnormal-stop (kill) test: run the EDG sender on both arms, then SIGKILL it
# and measure, via independent read-only observer logins, how long/far each arm
# slides before the controller's watchdog stops it.
#
# SAFETY: run no-load, at low speed, with the hardware e-stop reachable and a
# human supervising. This deliberately kills the process that is sending servo
# commands, so the robot will coast briefly before the watchdog stops it.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BIN="$HERE/edg_dual_test"

LEFT="${LEFT:-192.168.71.37}"
RIGHT="${RIGHT:-192.168.71.36}"
CLIENT="${CLIENT:-192.168.71.51}"
OBS_RATE="${OBS_RATE:-200}"        # observer poll rate (Hz)
KILL_AFTER="${KILL_AFTER:-5}"      # seconds of motion before SIGKILL
TOTAL="${TOTAL:-15}"               # total run length (s), observers run this long
DRIFT="${DRIFT:-1.0}"              # deg/s slow drift so there is motion to measure

cd "$HERE"

echo "== abnormal-stop test =="
echo "left=$LEFT right=$RIGHT client=$CLIENT drift=$DRIFT deg/s kill_after=${KILL_AFTER}s total=${TOTAL}s"

echo "== starting read-only observers (independent logins) =="
"$BIN" observe --ip "$LEFT"  --rate "$OBS_RATE" --duration "$TOTAL" --out obs_left.csv  > obs_left.log  2>&1 &
OPID_L=$!
"$BIN" observe --ip "$RIGHT" --rate "$OBS_RATE" --duration "$TOTAL" --out obs_right.csv > obs_right.log 2>&1 &
OPID_R=$!

sleep 2

echo "== starting dual-arm EDG sender (drift $DRIFT deg/s on joint 6) =="
"$BIN" dual --left "$LEFT" --right "$RIGHT" --client "$CLIENT" \
  --left-port 10010 --right-port 10011 \
  --rate 125 --duration "$TOTAL" --vel-deg-s "$DRIFT" --joint 5 \
  > dual.log 2>&1 &
DPID=$!

sleep "$KILL_AFTER"
KILL_TS="$(date +%s.%N)"
echo "== SIGKILL sender pid=$DPID at t=$KILL_TS =="
kill -9 "$DPID" || true

echo "== waiting for observers to finish =="
wait "$OPID_L" "$OPID_R" || true

echo "== analysis =="
for f in obs_left.csv obs_right.csv; do
  echo "----- $f -----"
  python3 "$HERE/analyze_stop.py" "$f" --kill-time "$KILL_TS" || true
done

echo "== sender log tail =="
tail -n 20 dual.log || true
echo "done"
