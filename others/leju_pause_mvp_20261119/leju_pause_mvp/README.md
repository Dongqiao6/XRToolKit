# 乐聚两工位搬箱 · 全程安全暂停版

机器人机载第一人称画面贯穿全程。操作者按住 Grip 驾驶底盘，手动确认工位。底盘停稳后才能共同遥操作双臂。夹取按实测腕力闭环进行，短抬后保持夹持位置并监测双侧夹力。到工位二后由操作者遥操作落位，确认台面承重，再发一次独立的松箱指令。

这是基于原 `worktrees/integration/demo` 的 ROS 2 Humble 源码包，含任务程序、监控、查看器和三个驱动覆盖层。部署需要原机器人工作区、厂商 SDK、Quest 服务与相机。当前通过离线测试，目标机 ROS 编译、相机与真实负载尚待验收。示例配置默认禁动。应用暂停使用普通相机和软件链路，现场独立急停、OBA、防护与隔离区必须可用。

## 1. 离线核验

在 ZIP 解压后的目录运行。Python 3.10，测试需要 NumPy 和 pytest。

```bash
python3 -B -m pytest -p no:cacheprovider -q tests
python3 -B -m unittest discover -s driver_overlay/sr_amr_control/test -q
g++ -std=c++17 -Wall -Wextra -I driver_overlay/jaka_driver/include tests/test_arm_guard.cpp -o /tmp/leju_arm_guard_test
/tmp/leju_arm_guard_test
```

测试覆盖模拟两工位整程、每阶段暂停、载箱侵入与复位、图像和输入失效、停稳反馈重复、夹持故障、放箱超时、跨进程未清载荷、命令重放和多个写入者。离线假设备的停稳结果只用于核验代码。

## 2. 部署与观察

1. 使用原工作区的**独立副本**。覆盖程序会检查目标源码指纹。存在其他现场改动时，先核对并在副本中合并。运行时统一 ROS 域与 RMW，保持 ROS 网络隔离。跨主机运行查看器时先测时钟差和网络时延。

   ```bash
   export LEJU_PKG=/absolute/path/to/leju_pause_mvp
   export DEMO=/absolute/path/to/robot_worktree/demo
   python3 "$LEJU_PKG/install_overlay.py" --workspace "$DEMO"
   python3 "$LEJU_PKG/install_overlay.py" --workspace "$DEMO" --apply

   source /opt/ros/humble/setup.bash
   cd "$DEMO"
   colcon build --symlink-install --packages-up-to jaka_driver sr_amr_control xrt_teleop leju_vision
   source "$DEMO/install/setup.bash"
   export XRT_VENV="$DEMO/.venv"
   ```

2. 启动时沿用现场确认的 IP、工具、力传感器和 Quest PC 服务参数。每个终端加载同一套 ROS 环境。关闭其他遥操、旧演示和可能写底盘或双臂的进程。两个 JAKA 控制器分别只保留一个 SDK 会话。滑台、夹爪位置和固定抓取姿态在空载、隔离条件下按现场流程预备，任务内不调用阻塞式关节换姿。

   ```bash
   ros2 launch jaka_driver RC_ctrl.launch.py leju_mvp_guarded_mode:=true
   # 另一终端，沿用现场底盘连接参数
   "$DEMO/tools/start_chassis.sh" leju_mvp_guarded_mode:=true
   # 另一终端，Quest PC 服务已运行
   ros2 launch xrt_teleop xrt_bridge.launch.py guarded_joy_stream:=true \
     legacy_dual_arm_toggle:=false left_target_topic:=/xrt/left_target \
     right_target_topic:=/xrt/right_target button_topic:=/xrt/button \
     source_timeout_ms:=180.0 source_timestamp_getter:=get_motion_timestamp_ns
   # 另一终端，参数须与现场配置一致
   ros2 run leju_vision leju_vision_node --source realsense --role head \
     --serial "$LEJU_CAMERA_SERIAL" --product "$LEJU_CAMERA_PRODUCT" \
     --width 848 --height 480 --fps 30 --align-depth
   ```

   Quest 参数 `source_timestamp_getter` 必须在现场证实只随真实输入包推进。旧运行记录中 SDK getter 曾返回 0。需在正常持握、静止和断连条件下分别检查源时间戳、Joy 帧率和延迟。若现有 getter 或硬件达不到时效要求，保留禁动并解决输入链。不要用系统定时器或缓存刷新来代替来源证据。

3. 从 `config/site.example.json` 复制出 `config/site.json`。运行环境需要 NumPy、带窗口功能的 OpenCV 和 MediaPipe Tasks。准备带 `person` 类别元数据的兼容 TFLite 模型，按 `model_path` 放入，路径相对于配置文件。ZIP 不附模型。可从 [MediaPipe Object Detector 模型说明](https://developers.google.com/edge/mediapipe/solutions/vision/object_detector#models) 获取兼容模型。

   ```bash
   cd "$LEJU_PKG"
   python3 -m leju_pause_mvp.vision --config config/site.json
   # 另一终端，使用操作员实际看的桌面窗口
   python3 -m leju_pause_mvp.viewer --config config/site.json
   # 另一终端，只读观察，无运动发布者
   python3 -m leju_pause_mvp.run --config config/site.json --mode observe
   ```

   视觉只接受同一次真实采集的彩色、对齐深度和元数据。摄像头序列号、分辨率、安装朝向、深度比例、检测区域和可用量程都要实测。用录像或静止机器人验证站姿、蹲姿、局部手臂、多人、深度缺损、近距遮挡和箱体遮挡，再启用 `vision.commissioned` 供观察。安装位置变化后重新标定。只允许经验证可覆盖的路线与姿态。侧后方等盲区需要现场隔离或独立感知防护。D405 的历史半身漏检结果不能作为本次覆盖依据。

4. 真机前核实两臂 `status_json` 的 `mvp_guarded` 为真、底盘持续发布 `/sr_amr_control/leju_mvp_guard_status`、相机与 Quest 都提供真实新样本。按现场流程在空载及隔离状态下准备双臂使能和底盘遥控模式。底盘服务保留 OBA，若不能平移，先排查现场防撞和底盘设置。ROS 图有旁路写入、反馈失效或任一覆盖层未启用时，运动会被拒绝。底盘接口细节见 [底盘覆盖层说明](driver_overlay/sr_amr_control/README.md)。

## 3. 真机流程

现场实测后再将 `control.commissioned` 设为 `true`，在 `evidence` 填写装配、力方向与零点、作业范围及工位、载荷保持、停车距离、视觉覆盖和输入时效的记录位置。示例里的力、间距、TCP 包络和工位二 Z 值均为示例。**沿用同箱、同侧装工具、同姿态和同软件版本重新校验**，特别复核已知方向接触时两侧的法向力正号，以及工位二真实台面承托高度。

关闭观察进程后启动任务。查看器和检测进程持续运行。

```bash
python3 -m leju_pause_mvp.run --config config/site.json --mode robot
```

| 阶段 | 操作 |
| --- | --- |
| 确认空载 | 查看器中按 **S**。左右 Grip 均松开、底盘摇杆居中。 |
| 到工位一 | 左 Grip 按住，左摇杆低速前后与转向。松开 Grip，核对实体工位标识和停稳后按 **A**。 |
| 对位并夹取 | 右 Grip 控制双臂共同 XYZ。箱与两爪无接触、双臂停稳时按 **T** 采力基线。对好后松 Grip，按 **G** 夹取。双侧夹力达到设定并稳定后短抬，实测高度和夹持状态通过后进入运输。 |
| 到工位二 | 再用左 Grip 与左摇杆驾驶。到位停稳后按 **A**。此时双臂维持夹持位置，任务持续检查力和间距。 |
| 放下 | 右 Grip 精准对齐并下降。松 Grip，目视确认箱底充分受托、双臂停稳、落位高度有效后按 **C**。随后独立按 **O**。双侧夹力、间距和停稳均通过后，界面显示 `DONE`。 |
| 全程暂停 | 查看器焦点内按 **空格**，也可按 Quest **X**。人体或近区占用、相机/画面/反馈失效也会触发。异常需要实体急停时，按现场应急流程操作。 |

## 4. 暂停、恢复和现场验收

- **停稳与载荷分开看。** `STOPPING` 表示正在等待。只有双臂与底盘都反馈多帧新数据且满足停稳时间窗才显示 `STOP_VERIFIED`。超时显示 `STOP_UNVERIFIED`，保持隔离区并走现场应急流程。悬空时程序命令零位移并持续观察夹力、间距和伺服。 `GRIP_FEEDBACK_IN_RANGE` 只说明这些反馈在设定范围。丢力或伺服异常显示 `LOAD_HOLD_UNVERIFIED`。侧装机械臂曾在碰撞保护断伺服后下沉，现场需能承托和保持隔离。
- **恢复使用新指令。** 清场、画面和检测连续有效、停稳确认、松开双方 Grip 并回中后按 **R**。手动阶段可重新接管。夹紧、短抬、释放过程中暂停会锁在现场恢复流程，不能用 R 继续该动作。暂停清除前后的旧指令、会话和握持参考都会失效。网络、ROS 控制周期或任一驱动失联时还由驱动各自限制命令寿命和撤销旧会话。
- **无法确认载荷时，保留系统与现场防护。** 程序记录夹箱未完状态到运行账户的 `~/.local/state/leju_pause_mvp/load_pending.json`。进程中断后，重启控制仍会禁动。现场把箱子稳妥承托并确认机器人空载、结束旧控制进程后，可用 `python3 -m leju_pause_mvp.run --config config/site.json --mode confirm-empty` 清除记录。该命令只清记录。箱子悬空或载荷状态不明时避免关闭两臂驱动、主动下使能、重启伺服或发夹爪服务。恢复时按现场的承托和厂商流程处理。
- **按次序验收。** 先只读对信号，再空载复现两次到站和各段人工暂停。用回放验证人员判定，用软靶做受控停车测试。之后用有承托或防坠措施的低位夹抱测试起步、转向、制动、断流与故障保箱，再跑完整两工位。测停止时间、实际位移、两侧夹力和箱体位移，覆盖允许的最大载荷和速度。现场执行旧脚本会绕开本程序的状态流程。

任务记录写入 `runs/*.jsonl`，含阶段、反馈时效、暂停原因和指令。源码审阅基线是 `worktrees/integration` 的当前文件，覆盖层里的指纹用于核对实际源版本。真机编译、固件反馈和停止距离应使用现场实测记录闭环。
