#!/usr/bin/env bash
# Starts the WebXR input/camera service and ROS bridge; does not start robot drivers.
set -euo pipefail
cd "$(dirname "$0")"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
PYTHON="${S5_PYTHON:-/usr/bin/python3}"
CAMERA="${S5_CAMERA:-}"
set +u
source "${ROS_SETUP:-/opt/ros/humble/setup.bash}"
set -u
if [[ -z "$CAMERA" ]]; then echo 'Set S5_CAMERA to a local camera device, index, or authorized MJPEG URL.' >&2; exit 2; fi
"$PYTHON" -c 'import rclpy, cv2; from sensor_msgs.msg import Joy; from std_msgs.msg import String' || { echo 'Missing Python/ROS dependencies.' >&2; exit 2; }
if [[ "${1:-}" != '--no-adb' ]]; then
  command -v adb >/dev/null || { echo 'adb is required (or use --no-adb for local inspection).' >&2; exit 2; }
  [[ "$(adb get-state 2>/dev/null)" == device ]] || { echo 'Connect exactly one authorized Quest over USB.' >&2; exit 2; }
  existing="$(adb reverse --list)"
  if grep -Eq '(^| )tcp:8730 tcp:8730$' <<<"$existing"; then :
  elif grep -Eq '(^| )tcp:8730 ' <<<"$existing"; then echo 'Quest port 8730 is already mapped elsewhere.' >&2; exit 2
  else adb reverse --no-rebind tcp:8730 tcp:8730; fi
fi
export S5_BRIDGE_TOKEN="$("$PYTHON" -c 'import secrets; print(secrets.token_hex(32))')"
"$PYTHON" -u -m real_web.server --camera "$CAMERA" & web=$!
"$PYTHON" -u -m real_bridge.ros_bridge & bridge=$!
cleanup() { kill "$web" "$bridge" 2>/dev/null || true; wait "$web" "$bridge" 2>/dev/null || true; }
trap cleanup EXIT INT TERM
printf '%s\n' 'Quest: http://127.0.0.1:8730/ （本入口不启动机器人驱动）' 'Ctrl+C 结束。'
wait -n "$web" "$bridge"
