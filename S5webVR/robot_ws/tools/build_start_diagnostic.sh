#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
: "${JAKA_EDG_SDK_ROOT:?Set JAKA_EDG_SDK_ROOT to the platform-specific vendor SDK directory}"
mkdir -p build/tools
"${CXX:-c++}" -std=c++17 -O2 -ffunction-sections -fdata-sections -Wl,--gc-sections -DSDK_FULL='"diagnostic-no-sdk-loaded"' \
  -I "$JAKA_EDG_SDK_ROOT/include/cpp" -I ../edg/jaka_force_edg_continuous/src \
  tools/site_start_diagnostic.cpp -o build/tools/site_start_diagnostic
