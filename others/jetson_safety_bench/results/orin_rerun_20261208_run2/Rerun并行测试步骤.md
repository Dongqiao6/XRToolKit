# Orin：Rerun 三维窗口与安全基准同时运行

与不带窗口的 ROS 相机测试不同，本测试包含 Rerun 桌面查看器负载。

## 一条命令复测

SSH 登录 Orin 后，在远程主机执行。先退出已有的真实相机检测或 Rerun 查看器（同一相机不可同时打开）；原有模拟发布器不用停止。

```bash
cd /home/admin/Documents/dj_main/XRToolKit/others/jetson_safety_bench
./.venv/bin/python -u run_with_rerun.py --display :1 --warmup-seconds 30
```

脚本在目标相机目录执行原命令，不添加无界面选项：

```bash
cd /home/admin/Documents/dj_main/XRToolKit/camera_zone
DISPLAY=:1 ./.venv/bin/python -u zone_rerun.py --backend orbbec --robot --zone-mode reach
```

它先确认有实时出帧、查看器已连接且远程桌面窗口可见，再预热 30 秒，依次执行 upgrade 和 wholebody。每条路径回放计时 4,096 帧。结束时仅关闭本次启动的进程。

默认结果位于基准目录下的 `results/orin_rerun_日期_时间/`，终端会显示完整路径。基准 JSON 给出单帧 p50/p95/p99/最大值和 8、16 ms 超期计数；同时保存逐秒温度负载、查看器检查和出帧日志。

## 注意事项

- 普通 SSH 不会把窗口传到本机；请用远程桌面或 Orin 的显示器查看 `:1`。测试期间不要最小化、暂停或关闭 Rerun。
- 可视化只加载静态模型，不连真机关节、不发运动指令；测试不切换功耗模式或锁频。
- 相机与查看器是同机竞争负载，不计入基准的单帧计算耗时。基准不是端到端控制延迟；约 1 Hz 遥测不能代表瞬时峰值，也不能替代长时间热稳态测试。
