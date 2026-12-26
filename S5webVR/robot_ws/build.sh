#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
export JAKA_EDG_SDK_ROOT="${JAKA_EDG_SDK_ROOT:-/home/admin/edg_readonly_test/third_party/sdk_v232/SDK V2.3.2/SDK V2.3.2/Linux/x86_64-aarch64-linux-gnu/Linux/c&c++}"
local_build=OFF
if [[ "${1:-}" == --local-check ]]; then
  local_build=ON
  shift
fi
if (( $# )); then echo 'Usage: ./build.sh [--local-check]' >&2; exit 2; fi
# ROS setup scripts may access unset variables.
set +u
source "${ROS_SETUP:-/opt/ros/humble/setup.bash}"
set -u
opts=()
if [[ "$local_build" == ON ]]; then
  opts=(--build-base build-local --install-base install-local)
fi
colcon build "${opts[@]}" --packages-select jaka_driver --cmake-args \
  "-DJAKA_EDG_SDK_ROOT=$JAKA_EDG_SDK_ROOT" "-DS5_LOCAL_BUILD=$local_build" \
  "-DPython3_EXECUTABLE=${ROS_PYTHON_EXECUTABLE:-/usr/bin/python3}"
