# Quest 3 遥操作 JAKA 双臂与 AMR

本仓库把 Quest 3 / XRoboToolkit 的位姿与按键数据转换为 ROS 2 控制话题，
驱动 JAKA 双臂、PGI 夹爪和 AMR 底盘。默认支持 XYZ + RPY 六维遥操作。

项目同时记录伺服黑匣子：每次 `servo_p` 都保存发出的增量、目标位置、实际
TCP、六个关节角、控制器错误码和 SDK 返回值。停止运行后可直接生成诊断报告。

## 快速开始

### 1. 环境

目标环境为 JAKA 主机上的 Ubuntu 22.04、ROS 2 Humble 和 ARM64。主机架构必须是
`aarch64`，JAKA SDK 不能链接到普通的 x86_64 机器上运行。

安装 XRoboToolkit PC-service 的 ARM64 包：

```zsh
sudo apt-get update
sudo apt-get install -y build-essential
sudo dpkg -i XRoboToolkit-PC-Service_1.0.0.0_arm64.deb
sudo apt-get -f install
```

发行包从
<https://github.com/XR-Robotics/XRoboToolkit-PC-Service/releases>
下载。然后安装 Python SDK、AMR SDK 和项目虚拟环境：

```zsh
cd /path/to/XRToolKit/demo
./install_xrt_sdk.zsh
```

### 2. 编译

```zsh
cd /path/to/XRToolKit/demo
./clean.zsh
./build.zsh
source ./setup.zsh
ros2 pkg prefix jaka_driver
```

最后一条命令必须输出当前工作区中 `jaka_driver` 的安装路径。没有输出时不要启动
机械臂。

### 3. 启动 PC-service

终端 1：

```zsh
cd /opt/apps/roboticsservice
./runService.sh
```

保持该终端运行。

### 4. 启动 Quest、双臂和可选 AMR

终端 2：

不启动 AMR：

```zsh
cd /path/to/XRToolKit/demo
./run_teleop.zsh \
  robot_left_ip:=192.168.71.37 \
  robot_right_ip:=192.168.71.36 \
  gripper_rs485_channel:=1 \
  gripper_force:=20 \
  gripper_speed:=40 \
  gripper_configure_tio:=false \
  use_rpy_ctrl:=false \
  start_amr:=false
```

同时启动 AMR：

```zsh
cd /path/to/XRToolKit/demo
./run_teleop.zsh \
  robot_left_ip:=192.168.71.37 \
  robot_right_ip:=192.168.71.36 \
  connect_ip:=192.168.71.50 \
  gripper_rs485_channel:=1 \
  gripper_force:=20 \
  gripper_speed:=40 \
  gripper_configure_tio:=false \
  use_rpy_ctrl:=false \
  start_amr:=true
```

脚本会启动 Quest 中的 XRoboToolkit，并确认 APK 进程和无线 adb 均正常。
如果 JAKA 主机与 Quest 之间仍有 USB 数据线，脚本会提示拔线，等待 USB 断开并
复检无线连接后才启动遥操作；拔线后按 Enter 继续。无线或 APK 状态异常时，
机械臂不会启动。

`start_amr` 默认为 `false`，只启动双臂；设为 `true` 时同时启动 AMR。
README 的启动命令默认设置 `use_rpy_ctrl:=false`，只控制位置；需要六维姿态时改为 `true`。
启动 AMR 后，先按一次**左手柄 Y** 开启底盘遥控，再推**左手柄摇杆**：
上下控制前进/后退，左右控制转向。**左手柄 X** 是软件急停。

首次自动连接建议插一次 USB。若无线 adb 不可用，可显式指定 Quest IP：

```zsh
QUEST_IP=192.168.1.100 ./run_teleop.zsh
```

启动前必须给左右 JAKA 控制器上电。出现
`ERR_INVALID_HANDLER` 时，先检查控制器电源和网络，再重新启动。

## 操作方式

| Quest 输入 | 功能 |
| --- | --- |
| 左/右 Grip | 按住控制对应手臂，松开后保持最后目标 |
| 左/右 Trigger | 控制对应 PGI 夹爪 |
| 右手柄 B | 切换双臂协同控制：开启后右手柄同时驱动双臂，再按一次退出 |
| 左手柄摇杆 | AMR 启动后：上下前进/后退，左右转向 |
| 左手柄 X / Y | AMR 软件急停 / 解除急停并开启遥控 |

按住 Grip 后，手柄的相对平移和旋转会映射到机械臂末端。首次测试应空载、低速，
并先分别验证左右臂。

按一次**右手柄 B** 进入双臂协同控制：此后按住**右手柄 Grip**，左右两条手臂会
跟随右手柄做相同的相对位移（例如同时上升、同时向左移动），松开 Grip 后双臂
一起保持最后目标。此模式下左手柄 Trigger 仍单独控制左夹爪。再按一次
**右手柄 B** 退出协同，恢复左右手柄各自控制对应手臂。

启用六维姿态控制：

```zsh
./run_teleop.zsh use_rpy_ctrl:=true
```

降低首次旋转测试的比例和速度：

```zsh
./run_teleop.zsh \
  rotation_scale:=0.3 \
  rotation_gain:=0.3 \
  rotation_max_step_rad:=0.001
```

常用参数：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `use_rpy_ctrl` | `false` | README 示例默认只控制 XYZ；设为 `true` 启用 RPY |
| `rotation_scale` | `0.5` | 手柄旋转到机械臂旋转的比例 |
| `rotation_gain` | `0.5` | 每个周期执行剩余旋转的比例 |
| `rotation_max_step_rad` | `0.0015` | 每周期最大旋转量 |
| `grip_press_threshold` | `0.6` | Grip 按下阈值 |
| `grip_release_threshold` | `0.4` | Grip 释放阈值 |
| `enable_y_limit` | `true` | 限制双臂越过中线的 Y 方向运动 |
| `servo_max_tran_step_mm` | `2.0` | 每周期平移上限（250 mm/s）；快甩时手柄超出部分不再下发 |
| `servo_trans_accel_mm_s2` | `1500.0` | 相邻两次发送的增量变化上限；`0` 关闭 |
| `servo_singularity_slowdown` | `true` | 腕部奇异附近自动缩小平移/姿态步长 |
| `servo_timer_driven` | `false` | `true` 时由 8 ms 定时器驱动 `servo_p`，消息只更新最新目标 |
| `servo_min_period_ms` | `8.5` | 消息驱动下两次 `servo_p` 的最小间隔 |
| `headset_yaw_offset_deg` | `0.0` | 手柄跟踪坐标系相对机器人 z 轴的额外偏航角；方向反了时用 `180` |
| `start_amr` | `false` | `true` 时同时启动移动底盘 |
| `connect_ip` | `192.168.71.50` | AMR 控制器地址 |

## 伺服守卫

底层控制节点 `rc_ctrl_node` 已移植 `origin/fix/servo-governors` 的伺服守卫。按键映射、
夹爪锁、Grip 迟滞和 y 限位都不变，变化只在“手柄位移如何变成伺服增量”：

| 机制 | 行为 | 关闭/调整 |
| --- | --- | --- |
| 平移限速 | 每 8 ms 周期最多 2.0 mm（250 mm/s），快甩时超出的部分丢弃 | `servo_max_tran_step_mm`（0.1–5.0） |
| 加速度限制 | 相邻两次发送的增量变化受 1500 mm/s² 约束，避免速度阶跃 | `servo_trans_accel_mm_s2:=0` |
| 最小发送间隔 | 消息驱动下两条 `servo_p` 至少间隔 8.5 ms，窗口内第二条折叠到下一次 | `servo_min_period_ms`（≥8） |
| 软绳 | 手柄相对握持原点的位移限制在 600 mm 球内 | `servo_leash_radius_mm`（设 `0` 关闭） |
| 腕部奇异降速 | J5 距 0°/180° 15° 内时，步长最小缩到 35% | `servo_singularity_slowdown:=false` |
| 姿态锥 | 默认 180°（不限制）；设小角度可冻结姿态、只跟位置 | `servo_max_rotation_deg` |
| 跟踪门 | 默认 0（关闭）；开启后在机械臂落后命令点超过阈值时保持并丢弃积压 | `servo_max_track_error_mm` |
| 定时驱动 | 默认关闭；`true` 时由 8 ms 定时器发命令 | `servo_timer_driven:=true` |

表中的参数可以 `ros2 param set /rc_ctrl_left <name> <value>` 在线调整；
`servo_max_tran_step_mm`、`servo_trans_accel_mm_s2`、`servo_singularity_slowdown`、
`servo_timer_driven`、`servo_min_period_ms` 也已暴露为 launch 参数。
`servo_track_deadman_s`、`servo_feedback_enabled`、`servo_feedback_budget_us`
只在启动时读取，不能在线改。需要临时退回接近 master 的手感时（不重新编译）：

```zsh
./run_teleop.zsh \
  servo_max_tran_step_mm:=5.0 \
  servo_trans_accel_mm_s2:=0.0 \
  servo_singularity_slowdown:=false \
  servo_min_period_ms:=8.0
```

软绳仍是 600 mm（master 没有这一项）；需要时用
`ros2 param set /rc_ctrl_left servo_leash_radius_mm 0` 关闭，它没有暴露成 launch 参数。

**注意**：0.5 mm 死区和“发送成功后才推进参考”的机制保持不变，慢速运动仍可能出现
0.5 mm 台阶。是否改死区由下面的 `deadband` 诊断数据决定，不要凭手感直接改。

**控制器侧滤波（2026-12 修改）**：两臂 `[SERVOMOVE]` 均为 `FILTER_TYPE=4`（MMF），
`MAX_BUF=10, KP=0.5`。左臂 `KA 0.6→0.2`（消除静止时 y 向抖动）、`KV=0.2`；
右臂 `KA=0.2, KV=0.4`。恢复：退出伺服模式后调
`servo_move_use_joint_MMF(10, 0.5, 0.2, 0.6)`。

### 死区诊断行

握住 Grip 且发生死区跳过时，CSV 约每秒多写一行 `kind=deadband`（表头不变）：

| 列 | 含义 |
| --- | --- |
| `incr_x/y/z` | 当前未下发的增量（mm） |
| `off_x/y/z` | 手柄相对握持原点的偏移（mm） |
| `ret` | 本秒内被死区跳过的周期数 |

`teleop_report.py` 只分析 `kind=="servo"`，报告不受影响。单独统计死区：

```zsh
awk -F, '$2=="deadband" {n++; s+=$24; d=sqrt($4*$4+$5*$5+$6*$6); if (d>m) m=d} \
  END {printf "rows=%d skips=%d max_pending=%.2f mm\n", n, s, m}' demo/log/teleop/left_*.csv
```

### 上机验收

1. 按钮回归：B 双臂切换、X/A 夹爪锁（锁定期间 Trigger 无效、解锁后首次变化立即生效）、
   Trigger 线性、Grip 迟滞、y 限位、AMR 左手柄 Y/X。
2. 动作段：① 5 mm/s 慢移往返 5 次 ② 快速 200 mm 移动 ③ 静止 30 s
   ④ `use_rpy_ctrl:=true` 慢速转动 30 s ⑤ 顶 y 限位 ⑥ 松手/重握。
3. 每段 `Ctrl-C` 后运行 `python3 demo/tools/teleop_report.py demo/log/teleop`，保存 CSV 和输出。
4. 通过标准：`ALARM none`、`SEND overlap≈0`、J4/J6 无角速度尖峰、无 5 mm 级猛抽，
   且按钮回归全部正常。

## 伺服记录与一页报告

记录默认开启，不需要额外命令。每次启动会在当前运行目录下创建：

```text
log/teleop/left_<epoch-ms>.csv
log/teleop/right_<epoch-ms>.csv
```

从 `demo/` 启动时，完整路径就是 `demo/log/teleop/`。CSV 同时包含：

- 每个伺服周期的指令增量、目标 TCP 和实际 TCP
- 六个关节角及反馈是否有效
- 控制器 `errcode`、`servo_p` 返回值和采集耗时
- 控制器报警产生/清除的独立事件行

测试结束后按 `Ctrl-C`，生成全部报告：

```zsh
cd /path/to/XRToolKit
python3 demo/tools/teleop_report.py demo/log/teleop
```

也可以只分析一个文件：

```zsh
python3 demo/tools/teleop_report.py demo/log/teleop/right_1761888123456.csv
```

报告只使用 Python 标准库，不需要 ROS、机械臂或重新编译。每只手臂依次输出：

| 项目 | 含义 |
| --- | --- |
| `ALARM` | 报警时间和控制器错误码 |
| `SEND` | 伺服发送间隔、漏发和重叠窗口 |
| `LAG` | 指令目标与实际 TCP 偏差较大的时间段 |
| `STALL` | 有运动指令但 TCP 几乎不动的时间段 |
| `FB` / `JRATE` | 关节反馈刷新周期和各关节峰值角速度 |

报警发生后不要立刻删除 CSV；报告会把报警前后的伺服轨迹放在同一会话中分析。

## 固定设备地址

| 设备 | 默认地址 |
| --- | --- |
| 左 JAKA | `192.168.71.37` |
| 右 JAKA | `192.168.71.36` |
| AMR 底盘 | `192.168.71.50` |
| Quest 3 MAC | `50:99:03:0a:38:78` |

Quest 3 使用 PC-service 自动发现，不需要每天配置 MAC。

## 目录与数据流

```text
Quest 3 -> XRoboToolkit PC-service -> xrt_teleop
                                      |-- /rc_ctrl/{left,right}_target
                                      `-- /rc_ctrl/button
                                             |-- jaka_driver -> JAKA + PGI
                                             `-- sr_amr_control -> AMR
```

```text
demo/
├── src/
│   ├── xrt_teleop/          # Quest SDK -> ROS 2 桥
│   ├── jaka_driver/         # JAKA 双臂、夹爪和伺服记录
│   ├── robot_bringup/       # 双臂 + AMR 整体启动
│   └── ...
├── tools/teleop_report.py   # CSV 黑匣子离线报告
├── build.zsh
├── clean.zsh
├── setup.zsh
├── install_xrt_sdk.zsh
├── launch_quest.zsh
└── run_teleop.zsh
```

编译产物固定在 `demo/build`、`demo/install` 和 `demo/log`。Python 依赖固定在
`demo/.venv`，不会写入用户的全局 Python 环境。

## 常见问题

**`Package 'jaka_driver' not found`**

工作区未编译，或当前终端没有加载它：

```zsh
cd /path/to/XRToolKit/demo
./build.zsh
source ./setup.zsh
ros2 pkg prefix jaka_driver
```

**`No module named xrobotoolkit_sdk`**

重新执行 `./install_xrt_sdk.zsh`，并确认运行节点使用的是 `demo/.venv`。

**有 Joy 数据但没有手臂位姿**

确认 Quest 中的 Controller Tracking 和 Send 已打开，手柄已被识别，且头显与
JAKA 主机网络互通。

**机械臂不动**

检查对应 Grip 是否按住、目标话题是否有数据、JAKA 登录和使能日志是否正常，以及
`enable_y_limit` 是否挡住了当前运动方向。

**机械臂方向反了（前后、左右相反）**

机械臂代码和手柄映射没有变：`headset_to_robot` 仍是官方 XRoboToolkit 约定
（头显 -Z 前 → 机器人 +X）。但 Quest 的跟踪坐标系是在 **XRoboToolkit 会话启动
那一刻** 以头显的朝向为基准建立的；如果启动时头显朝向与上次相差约 180°，手柄的
前后、左右就会同时反过来，而上下方向仍然正确。这不是代码回归，是跟踪原点变了。

两种修正方式：

1. 不重启，直接把补偿角设成 180°（桥接节点每周期读取该参数）：

   ```zsh
   ros2 param set /xrt_teleop_bridge headset_yaw_offset_deg 180
   ```

   先小幅度推手柄确认方向，再正常操作；如果只是偏了 90°，改成 `90` 或 `-90`。
   也可以在启动时直接带上：`./run_teleop.zsh headset_yaw_offset_deg:=180`。
   调整补偿角前请先松开 Grip（避免机械臂跟随补偿角跳变），确认方向正确后再
   按住 Grip 操作。

2. 重新对齐跟踪原点：戴好头显、面朝希望作为"前方"的方向（与上次正常时一致），
   长按 Meta/Home 键或打开通用菜单执行 **Reset View** 重定位；或者在这个姿态下
   重新启动 XRoboToolkit（必要时先
   `adb shell am force-stop com.xrobotoolkit.client.quest`）后再开始遥操作。
   对齐后 `headset_yaw_offset_deg` 保持 0。

每次重新启动 XRoboToolkit 后跟踪原点都可能变化，所以换场次后先小幅度验证一次
方向，再恢复正常操作速度。

无论用哪种方式，都先用小幅度、低速动作验证左右臂方向。

**夹爪不动**

核对 `gripper_rs485_channel`、PGI 站号、波特率和 JAKA App 中的 TIO 配置。

**底盘不动**

先确认 `start_amr:=true`，再按一次**左手柄 Y** 开启底盘遥控，然后推左手柄摇杆。
正常日志应出现：

```text
AMR is not in emergency stop; enabling remote control directly
Remote control state transitioned to True successfully.
```

旧版本在底盘没有急停时按 Y 会调用 `cancelEmergencyState`，底盘返回
`30001`（没有可解除的急停），旧逻辑把该错误当作失败并提前返回，导致手动控制
永远打不开、摇杆完全没有速度输出。修复后无急停时会跳过解除急停、直接开启手动
控制；只有急停确实未解除（如急停按钮仍被按下）才会中止。

若日志出现 `70002` / `70003`，分别检查物理急停与抱闸开关。还可以用 SDK 读取
`operation_state`：`OPERATION_MANUAL` 表示摇杆速度才会被底盘接受，
`OPERATION_AUTO` 表示手动控制尚未打开。节点退出时会自动关闭手动控制，使底盘
回到 AUTO，不必手动恢复。

## 安全

- 首次运行前清空双臂运动范围，确认急停可用，人员不要进入工作空间。
- 先分别测试左右臂，确认方向和零点正确后再同时操作。
- 首次测试 6D 姿态时保持空载，并降低旋转比例和最大步长。
- `gripper_initialize:=true` 会使夹爪执行初始化动作，接线或维修后先确认安全。
- AMR 急停逻辑上线前必须按现场安全流程单独验证。

## 遥操作输入保护与第一阶段验收

`rc_ctrl_node` 分别用本机单调时钟记录有效手柄位姿和按键消息的接收时间。
`input_timeout_s` 默认为 0.25 秒（节点启动参数，必须为正数）。任一路超时、
位姿无效或 Grip 轴无效时，节点撤销运动许可；若 SDK 仍可用，会沿用现有的
连续零增量 hold。输入恢复后必须先收到 Grip 松开，再重新按下以采集新参考位姿。
驱动无法在执行器或 SDK 阻塞期间保证超时立即执行，hold 也不是独立安全功能。
桥接节点按 `publish_rate` 周期发送 Joy，即使按键保持不变也作为输入心跳；
节点停止发布时仍由驱动超时保护处理。

按 Grip 时，如果控制器已退出伺服模式，节点会沿用原来的恢复流程：检测碰撞、
尝试 `collision_recover` 和 `clear_error`，然后按需上电、使能并重新进入伺服。
若控制器仍报告处于伺服模式，原有逻辑直接返回，不会主动清错。恢复是否成功
取决于控制器状态及厂商接口返回值；硬急停和其他不可自动恢复状态仍需按设备
规程处理。连续五次 hold 失败后停止 hold 流，伺服错误和报警仍会记录日志。
输入超时后仍需先松开 Grip，重新按下才会触发恢复和重新锚定。

每约 5 秒日志输出 `servo 5s`：调用次数、错误次数、超过 12 ms 的调用间隔
数、最大调用间隔和最大 SDK 调用耗时。统计覆盖运动和 hold；调用暂停后重新
开始的间隔也会计入，不能直接当作纯调度抖动或机器人停机时间。原黑匣子 CSV
格式保持不变。

### 测试流程

1. **不接机械臂的编译和单元测试**（在已配置 ROS 2 Humble 的 ARM64 主机）：
   ```bash
   cd /home/admin/Documents/dj_main/XRToolKit/demo
   source /opt/ros/humble/setup.bash
   colcon build --packages-select jaka_msgs jaka_driver --cmake-args -DBUILD_TESTING=ON
   colcon test --packages-select jaka_driver --event-handlers console_direct+
   colcon test-result --verbose
   PYTHONPATH="src/xrt_teleop:$PYTHONPATH" python3 -m pytest -q src/xrt_teleop/test
   ```
   `servo_guard_test` 检查位姿和按键分别过期、时间倒退和无效时间；这不覆盖
   ROS 回调、SDK 阻塞或机械臂实际停机。
2. **现场准备**：仅由现场人员在硬急停可用、工作区清空、空载低速条件下执行。
   首先记录两臂、固件、SDK、负载和测试日期；确认日志目录可写，启动后确认
   两路输入正常，先松 Grip，再按下并小幅移动，观察日志和实际运动。
3. **分别中断输入**：在现场人员监护下，分别停止位姿、按键输入或停止上游
   节点，确认约一个超时窗口后出现 `input stale`，运动许可被撤销，且机器人
   实际停稳；记录中断到停稳的时间和距离。恢复数据但保持 Grip 按下，确认
   不会自动恢复；松开再按下，确认重新锚定且没有跳动。左右臂各测一次。
4. **故障及恢复**：由现场人员在安全条件下按厂商流程触发可恢复的碰撞或报警，
   确认控制器退出伺服后，按 Grip 会尝试清除并恢复；检查 `collision_recover`、
   `clear_error` 和重新使能的日志及设备实际状态。恢复期间若松开 Grip 或输入
   超时，不应进入跟随；恢复输入后须重新松开再按下。急停、掉电、网络断开和
   SDK 阻塞需单独验证；不得用软件 hold 或日志替代硬件急停及实际停稳测量。
5. **节拍基线**：分别记录空闲、双臂遥操作、夹爪操作和相机负载下的 `servo 5s`
   统计及黑匣子，检查错误、最大间隔和最大调用耗时。比较两臂数据，保留原始
   日志；如出现长阻塞或失联后未能及时停稳，应停止后续运动并排查。

第一次真机测试应从 hold 和极低速小位移开始；未完成现场验证前，不应将本次
改动视为经过验证的安全控制功能。

## EDG 笛卡尔接口实验（不替换默认遥操作）

仅供现场有人监护、硬急停可用时的空载测试。`rc_ctrl_edg_node` 是独立实验节点，
采用 `V2.3.2dev_linux` 的 `edg_servo_p(INCR)`；原 `rc_ctrl_node` 和默认启动脚本
仍使用原来的 SDK。两套 SDK 的结构体布局不同，不能混用头文件和库。

2026-12-19 在该主机的测试：左右臂分别执行 5 秒零增量保持，各 625 次发送、
0 次返回错误；左臂另做 +X 方向 1 mm 增量测试，反馈变化约 +1.004 mm。
左臂 EDG ROS 节点单独保持后 SIGINT 测试退出码为 0。以上不代表双臂并发、遥操作
输入丢失、网络断开、夹爪或实际停机距离已经验证。

```bash
cd /home/admin/Documents/dj_main/XRToolKit/demo
source /opt/ros/humble/setup.bash
colcon build --packages-select jaka_driver --cmake-args -DXRT_BUILD_EDG_TELEOP=ON
source install/setup.bash
ldd install/jaka_driver/lib/jaka_driver/rc_ctrl_edg_node | grep libjakaAPI
```

运行前必须确认实际加载 `jaka_edg_aarch64_min` 的 V2.3.2dev 库或其相同哈希的
`install/jaka_driver/lib/jaka_driver/edg/libjakaAPI.so`；不要让 `LD_LIBRARY_PATH`
覆盖为旧版同名库。现场确认手柄/工作区/急停，必须关闭旧遥操作及其他 SDK 会话。
节点要求控制器已上电、已使能、无报警且不在伺服模式，不主动上电或更改碰撞、
滤波设置。实验节点默认禁用夹爪、禁用姿态控制，并将平移增量硬限制在每周期
0.1 mm；输入与 EDG 反馈都有效后才允许松开再按 Grip 进入跟随。反馈时间戳的
字段含义及断网行为还需要厂商确认和断网实测，不能当作经认证的安全功能。

仅在已完成现场风险确认且上游 Quest bridge 已运行后，使用以下命令进行**左臂**
低速测试；同一根臂不能同时启动其他 SDK 节点。停止时松开 Grip，再 Ctrl-C：

```bash
ros2 run jaka_driver rc_ctrl_edg_node --ros-args \
  -p arm_name:=left -p edg_client_ip:=192.168.71.51 -p edg_port:=10010 \
  -p edg_enable_gripper:=false -p use_rpy_ctrl:=false \
  -p servo_max_tran_step_mm:=0.1
```

右臂单独测试时将 `arm_name` 改为 `right`、端口改为 `10011`。先逐臂验证，
未经双臂并发与失联测试不要带载。实验节点目前仅依靠 EDG 反馈实现基本反馈
有效性检查，控制器报警轮询、夹爪并发和异常停机仍需进一步验证；保留现场
黑匣子与终端日志。异常时立即停止测试并由现场人员检查设备状态。
