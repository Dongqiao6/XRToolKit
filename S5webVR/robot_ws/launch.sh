#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
[[ -f install/setup.bash ]] || { echo 'Build robot_ws first' >&2; exit 2; }
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
set +u
source "${ROS_SETUP:-/opt/ros/humble/setup.bash}"
source install/setup.bash
set -u
exec /usr/bin/python3 -B supervisor.py "$@"
