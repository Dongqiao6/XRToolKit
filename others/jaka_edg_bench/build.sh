#!/usr/bin/env bash
# Build edg_dual_test against the NEW V2.3.2dev AArch64 libjakaAPI.so and
# refuse to ship a binary that resolves to the old V2.2.7stable library.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SDK="$HERE/../jaka_edg_aarch64_min"
INC="$SDK/linux-aarch64/include/cpp"
LIBDIR="$SDK/linux-aarch64/lib"
LIB="$LIBDIR/libjakaAPI.so"
OUT="$HERE/edg_dual_test"

if [ ! -f "$LIB" ]; then
  echo "error: $LIB not found" >&2
  exit 1
fi

# Re-verify the library we are about to link against.
( cd "$SDK" && sha256sum -c SHA256SUMS.txt >/dev/null )

echo "== building $OUT =="
g++ -std=c++17 -O2 -Wall -Wextra \
  -I"$INC" \
  "$HERE/edg_dual_test.cpp" \
  -L"$LIBDIR" -ljakaAPI \
  -Wl,-rpath,"$LIBDIR" \
  -pthread -o "$OUT"

echo "== ldd resolution check =="
ldd "$OUT" | grep -E 'libjakaAPI|not found' || true
LOADED="$(ldd "$OUT" | sed -n 's/^[[:space:]]*libjakaAPI[.]so => //p' | sed 's/ (0x[[:xdigit:]]*)$//')"
echo "resolved -> $LOADED"
if [ -z "$LOADED" ] || [ ! -f "$LOADED" ]; then
  echo "error: ldd did not resolve libjakaAPI.so to a real file" >&2
  exit 1
fi
REAL="$(readlink -f "$LOADED")"
echo "realpath  -> $REAL"
echo "expected  -> $(readlink -f "$LIB")"
if [ "$REAL" != "$(readlink -f "$LIB")" ]; then
  echo "ERROR: binary links to the WRONG libjakaAPI.so (old V2.2.7?). Aborting." >&2
  exit 1
fi
echo "sha256    -> $(sha256sum "$REAL" | cut -d' ' -f1)"
VER="$(strings -a "$REAL" | grep -oE 'V2\.[0-9.]+(dev|stable)?_linux' | sort -u | tr '\n' ' ')"
echo "version   -> $VER"
if [[ "$VER" != *"2.3.2dev"* ]]; then
  echo "ERROR: linked library is not V2.3.2dev_linux. Aborting." >&2
  exit 1
fi

echo "== OK: $OUT linked against V2.3.2dev_linux =="
"$OUT" check
