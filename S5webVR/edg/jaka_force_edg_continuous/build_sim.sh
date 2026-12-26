#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
mkdir -p build
"${CXX:-c++}" -Isrc -std=c++17 -O2 -fno-fast-math -ffp-contract=off -Wall -Wextra -Werror examples/simulate.cpp -o build/simulate
