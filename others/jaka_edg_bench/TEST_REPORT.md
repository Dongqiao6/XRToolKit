# JAKA EDG 双臂测试反馈

- **日期**：2026-12-08
- **主机**：helios-desktop（Jetson Orin，aarch64，Ubuntu 22.04）
- **机器人**：JAKA 双臂（左 `192.168.71.37`，右 `192.168.71.36`）
- **Orin 网卡**：`eno1`（`192.168.71.51`）
- **SDK**：`others/jaka_edg_aarch64_min`（`libjakaAPI.so` = **V2.3.2dev_linux**，sha256 `2c470fa2…`）
- **工具**：`others/jaka_edg_bench/edg_dual_test`（check / dual / observe / concurrent）

---

## 测试一：双臂 EDG UDP 跑通 + 稳跑 125 Hz ✅ 通过

| 项 | 结果 |
|---|---|
| 左右臂 EDG 反馈端口 | 左 `10010`、右 `10011`（分开，避开默认 10010 冲突） |
| 实际加载库 | `ldd` 解析到 `jaka_edg_aarch64_min/.../libjakaAPI.so`，版本 `V2.3.2dev_linux`，**非旧 V2.2.7stable** |
| 发令节拍（30 s） | 实际 **124.4 Hz**（目标 125）；间隔 p99 = **8015 µs**（≈8.015 ms） |
| 丢帧 | **0** |
| `edg_servo_j` 返回错误 | 左 **0**、右 **0** |
| 实际运动（5°/s × 5 s） | 6 号关节转 **+19.8°**（目标 +25°，~5° 伺服跟随滞后，正常） |
| EDG 反馈 | `stat=0`，关节角/双腕力 `torqSensor` 实时更新 |

**两个坑，均已确认规避：**

1. **端口**：C++ `edg_init` 默认 `edg_port=10010`，两臂同机不分开会抢端口。实测分设 10010/10011，SDK 打印 `receiver port 10010 / 10011`，反馈归属正常。
2. **旧库**：仓库里 `VR_safe`/`demo`/`Vision_Teleop` 自带同名 `libjakaAPI.so`（V2.2.7stable_linux），SONAME 相同。编译用 `-I`/`-L`/`-Wl,-rpath` 指定新库目录，`ldd` + `sha256sum` 复核为 V2.3.2dev，未错连。

**关键修复**：按 JAKA 手册，**`edg_init` 必须先于 `servo_move_enable`**。顺序写反时 `edg_servo_j` 返回 0 但机械臂不动。

---

## 测试二：异常停机 + 并发冲突

### 2.1 异常停机（杀发令进程）✅ 通过

空载低速（1°/s）漂移中 `kill -9` 发令进程：

| 项 | 结果 |
|---|---|
| 停机延迟 | 左 **~255 ms**、右 **~250 ms** |
| 滑行距离 | 左 **+0.255°**、右 **+0.250°**（@1°/s） |
| 是否停住 | **停住**，符合厂商「本地看门狗 200–300 ms 撤权」 |

> 注意：EDG UDP 反馈帧在 kill 后仍持续 **~958 ms** 才停（EDG 会话关闭），
> 但机械臂本体在 **~250 ms** 就已停稳。**EDG 帧停止 ≠ 机械臂停**，滑行要用关节角实测。

### 2.2 并发：EDG 开着时 50 Hz 读双腕力 / 控夹爪是否报 -58 ✅ 不报

EDG 125 Hz 驱动期间，另起 50 Hz 线程，15 s 内各 750 次调用全部返回 `0`（无 `-58`）：

| 接口 | 用途 | 结果 |
|---|---|---|
| `edg_get_stat().torqSensor` | EDG 原生双腕力 | 0（正常） |
| `get_torque_sensor_data` | 普通 SDK 读腕力 | 0（不报 -58） |
| `get_actual_joint_position` | 普通 SDK 读关节角 | 0（不报 -58） |
| `get_robot_status_simple` | 普通 SDK 读状态 | 0（不报 -58） |
| `send_tio_rs_command` | 控夹爪（PGI 走 TIO RS485） | 0（不报 -58） |

**结论**：此固件下 `-58`（`ERR_EDG_RUNNING`）**只锁运动类普通接口**（`servo_j` 等），
读接口与 IO/夹爪接口可与 EDG 并发，无需分时。

---

## 遗留 / 备注

- 夹爪测试发的是**只读 Modbus 读寄存器**（不会动夹爪），验证的是「通道是否被 -58 锁」；夹爪实际应答需用 demo 的 PGI 驱动读一次寄存器确认（属功能联调，非冲突范畴）。
- 精确滑行已用「停机后新登录读关节角 − kill 前 fb.csv 关节角」测出（`measure_slide.py`）；`tcpdump` 抓 EDG 帧（`analyze_trace.py`）只用于确认 EDG 会话关闭时刻。
- 复测命令：
  - 125 Hz：`./edg_dual_test dual --left … --right … --client 192.168.71.51 --left-port 10010 --right-port 10011 --rate 125 --duration 30`
  - 停机：`LEFT=… RIGHT=… CLIENT=… KILL_AFTER=5 TOTAL=15 DRIFT=1.0 bash probe_kill.sh`，随后 `python3 measure_slide.py --drift-deg-s 1.0`
  - 并发：`./edg_dual_test concurrent --ip 192.168.71.37 --duration 15 --probe-gripper`
