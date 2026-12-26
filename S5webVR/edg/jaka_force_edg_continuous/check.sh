#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
dest="$(mktemp -d "${TMPDIR:-/tmp}/force-check.XXXXXX")"
trap 'rm -rf "$dest"' EXIT
cxx="${CXX:-c++}"
args=(-Isrc -std=c++17 -O2 -fno-fast-math -ffp-contract=off -Wall -Wextra -Werror)
for test in numerics limits controller_test continuous dual;do
    "$cxx" "${args[@]}" tests/"$test".cpp -o "$dest/$test"
    "$dest/$test"
done
for build in observe execute;do
    opt=(-DCONTRACT_TEST -Itests/stub '-DSDK_FULL="contract-only"')
    if [[ $build = execute ]];then opt+=(-DENABLE_SERVO_OUTPUT);fi
    "$cxx" "${args[@]}" "${opt[@]}" -fsyntax-only src/field.cpp
    "$cxx" "${args[@]}" "${opt[@]}" tests/site_test.cpp -o "$dest/$build"
    "$dest/$build" "$dest"
done

"$cxx" "${args[@]}" examples/trace.cpp -o "$dest/simulate"
"$dest/simulate" "$dest/demo"
python3 -B tools/report.py "$dest/demo"

mkdir "$dest/build"
"$cxx" "${args[@]}" examples/simulate.cpp -o "$dest/build/simulate"
python3 -B tests/test_client.py "$dest"
