#!/usr/bin/env bash
set -euo pipefail

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
compiler="${CXX:-g++}"
output="${1:-$root/libgeometry.so}"
"$compiler" -O3 "-march=${GEOMETRY_ARCH:-native}" -DNDEBUG -std=c++17 \
  -Wall -Wextra -Wpedantic -Werror=return-type -fPIC -shared -Wl,--no-undefined \
  "$root/geometry.cpp" "$root/geometry_batch.cpp" "$root/fast_geometry.cpp" "$root/wholebody.cpp" -o "$output"
printf 'Built %s\n' "$output"
if command -v file >/dev/null; then
  file -- "$output"
fi
