#!/bin/bash
# Build only. Does not create SDK objects or contact a controller.
set -euo pipefail
umask 077
cd "$(dirname "$0")"
test "$(pwd -P)" = /home/admin/edg_gate_test/jaka_force_edg_continuous
test "$(hostname)" = helios-desktop
test "$(uname -m)" = aarch64
grep -qx 'VERSION_ID="22.04"' /etc/os-release
if [[ ${1:-} != clean ]];then
    exec env -i HOME=/home/admin LC_ALL=C PATH=/usr/bin:/bin /bin/bash ./build_jetson.sh clean
fi
test ! -L build
test ! -L data
mkdir -p build data
export TMPDIR="$PWD/build"
sdk='/home/admin/edg_readonly_test/third_party/sdk_v232/SDK V2.3.2/SDK V2.3.2/Linux/x86_64-aarch64-linux-gnu/Linux/c&c++'
inc="$sdk/inc_of_c++"
lib="$sdk/aarch64-linux-gnu/shared"
# Record the actual build inputs on every compile, including local edits.
sha256sum src/* build_jetson.sh >build/compiled_sources.sha256
cat >build/vendor.sha256 <<VENDOR
53d9c31fa2ec9c9d2ece01dc82cd156c000ada876c531000c3eb5990372dffc6  $inc/JAKAZuRobot.h
792b3750f59a0610703a6213c52e1b4accaa5c9d613c6a3d6142794b176699b2  $inc/jktypes.h
abb91107f41ef952cadfb19b083d70ed41ea8a67a3cadb1da2a7e437bad1a7bd  $inc/jkerr.h
2c470fa2f15ca92a7fc0d84d2f6fe51cc03fbf6e2be6d07696b1eb84d749c8ac  $lib/libjakaAPI.so
VENDOR
sha256sum -c build/vendor.sha256
CXX=g++ bash build_sim.sh
CXX=g++ bash check.sh | tee build/check.log
opts=(-Isrc -std=c++17 -O2 -fno-fast-math -ffp-contract=off -Wall -Wextra -Werror -pthread)
stage="$(mktemp -d build/check.XXXXXX)"
for bin in observe execute;do
    flags=()
    if [[ $bin = execute ]];then flags+=(-DENABLE_SERVO_OUTPUT);fi
    g++ "${opts[@]}" "${flags[@]}" -isystem "$inc" "-DSDK_FULL=\"$lib/libjakaAPI.so\"" src/field.cpp \
        -L"$lib" -Wl,--enable-new-dtags,-rpath,"$lib",-z,now -ljakaAPI -o "$stage/$bin"
    readelf -d "$stage/$bin" > "$stage/$bin.dynamic"
    grep -F '(RUNPATH)' "$stage/$bin.dynamic" | grep -F "[$lib]"
    ldd -r "$stage/$bin" > "$stage/$bin.ldd" 2>&1
    grep -F "libjakaAPI.so => $lib/libjakaAPI.so (" "$stage/$bin.ldd"
    if grep -E '/opt/ros|not found|undefined symbol' "$stage/$bin.ldd";then exit 1;fi
    nm -uC "$stage/$bin" | grep 'JAKAZuRobot::' > "$stage/$bin.imports"
    if grep -E '::(power_on|power_off|enable_robot|disable_robot|zero_end_sensor|clear_error|set_|enable_tool_drive|motion_abort|joint_move|linear_move|servo_j\(|servo_p\(|edg_servo_p)' "$stage/$bin.imports";then exit 1;fi
done
if grep -E '::(servo_move_|edg_servo_)' "$stage/observe.imports";then exit 1;fi
for sym in servo_move_enable servo_move_use_none_filter edg_servo_j;do
    grep -F "::$sym(" "$stage/execute.imports"
done
mv "$stage"/* build/
rmdir "$stage"
sha256sum build/observe build/execute | tee build/BIN_SHA256
echo 'BUILD_OK. No controller session opened.'
