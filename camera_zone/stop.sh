#!/usr/bin/env bash
# 关：先停检测（相机会正常关流），再关 rerun 窗口。打印耗时。
# 用法：~/camera_zone/stop.sh            检测和窗口都关
#       ~/camera_zone/stop.sh keep-view  只停检测，窗口留着看回放
#
# 停检测发 SIGTERM：程序把它当 Ctrl+C 处理，会走清理把相机关掉。
# 不发 SIGINT——后台启动的程序被 bash 设成忽略 SIGINT，发了等于没发。
# 千万别用 kill -9：相机 SDK 来不及关流，固件会卡成「能打开不出帧」。
PIDF=/tmp/camera_zone.pid
t0=$(date +%s.%N)

pid=$(pgrep -f "[z]one_rerun\.py" | head -1)
if [ -z "$pid" ]; then
    echo "检测没在跑"
else
    kill -TERM "$pid"
    for i in $(seq 1 250); do kill -0 "$pid" 2>/dev/null || break; sleep 0.1; done
    if kill -0 "$pid" 2>/dev/null; then
        echo "✗ 检测进程 $pid 25 秒没退出，没敢硬杀（会卡死相机）。看 /tmp/camera_zone.log"
        exit 1
    fi
    t1=$(date +%s.%N)
    printf "✓ 检测已停（PID %s），耗时 %.1f 秒，相机已释放\n" "$pid" "$(echo "$t1 - $t0" | bc)"
fi
rm -f "$PIDF"

if [ "$1" != "keep-view" ]; then
    v=$(pgrep -f "[r]erun_cli/rerun" | head -1)
    if [ -n "$v" ]; then
        kill -TERM "$v"
        for i in $(seq 1 50); do kill -0 "$v" 2>/dev/null || break; sleep 0.1; done
        t2=$(date +%s.%N)
        printf "✓ rerun 窗口已关，总耗时 %.1f 秒\n" "$(echo "$t2 - $t0" | bc)"
    fi
fi
