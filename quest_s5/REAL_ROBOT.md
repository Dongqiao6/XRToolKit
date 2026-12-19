# Quest S5：EDG 实机模式（待现场验证）

实机控制和监控代码是本工程独立的一部分，使用此目录中的 ROS 2 驱动和 ARM64 EDG SDK，不依赖 `demo` 或 XRoboToolkit APK。目标为 Ubuntu 22.04 / ARM64 / ROS 2 Humble。此接入尚未经过目标主机编译、相机兼容性或实机停机验证。

## 启动

1. 在目标主机安装 ROS 2 Humble、colcon、本工程的 Python 依赖和 ADB。`quest_s5_lab` Python 环境需能导入 ROS 2 的 `rclpy`、`geometry_msgs`、`sensor_msgs` 和 `std_msgs`。图形环境需支持 MuJoCo 渲染。
2. 配置并核对左右臂控制器地址、主机连接控制器的网卡地址和两个不同的 EDG 反馈端口。以下地址是 `demo` 的示例，不能假定现场仍一致。
3. 编译并启动独立驱动。**驱动启动会尝试给机械臂上电和使能，不等待网页勾选。**

```bash
source /opt/ros/humble/setup.bash
cd quest_s5/robot_ws
colcon build --packages-up-to jaka_driver --cmake-args -DPYTHON_EXECUTABLE=/usr/bin/python3
source install/setup.bash
ros2 launch jaka_driver quest_s5_edg.launch.py \
  robot_left_ip:=192.168.71.37 robot_right_ip:=192.168.71.36 \
  edg_client_ip:=192.168.71.51 edg_left_port:=10010 edg_right_port:=10011 \
  edg_enable_gripper:=true
```

夹爪默认关闭，只有在确认 PGI、RS485、供电及配置正确后才设置 `edg_enable_gripper:=true`。`gripper_initialize` 默认关闭；如设备需要归零，先核对厂商说明和现场状态，再显式启用。初始化指令可能使夹爪动作。本工程不主动在启动或退出时命令夹爪张开，但断电等情况下能否保持负载取决于实际夹爪。六维姿态控制在此启动文件中启用。`demo` 的独立摇杆底盘功能未接入本项目。驱动保留 EDG 限步、反馈和输入超时逻辑，实机位置限制、方向与工作空间仍需逐项核对。

4. 在新终端先 source ROS 2 和本工程编译后的消息，再从 `quest_s5` 目录启动 Quest USB 服务。把以下路径替换成明确核对过的三个不同彩色视频设备；建议使用稳定的 `/dev/v4l/by-id/` 路径。

```bash
source /opt/ros/humble/setup.bash
source robot_ws/install/setup.bash
python -B -m quest_s5_lab.connect_usb --real \
  --camera-head /dev/v4l/by-id/HEAD_VIDEO \
  --camera-left /dev/v4l/by-id/LEFT_VIDEO \
  --camera-right /dev/v4l/by-id/RIGHT_VIDEO
```

这只是 V4L2 彩色流适配器。具体 RealSense 和奥比中光型号及其驱动尚未确定，不能保证它们会暴露兼容的 V4L2 画面；若没有，需通过 `real_cameras.CameraFrames.put` 接入对应 SDK 的 JPEG 帧。不可用、损坏或从采集线程收到后超过 450 ms 的任一路画面会使实机模式撤权；该计时不包含设备内部可能存在的缓冲延迟。数据来源、左右对应关系和画面延迟必须现场核对。

5. 在 Quest 浏览器打开 `http://127.0.0.1:8717/`，勾选实机遥操作再进入 3D。先松开双侧 Grip，之后各侧 Grip 控制该侧；对应扳机控制夹爪。丢跟踪、断流、驱动反馈或相机不新鲜时撤权，恢复后需双侧松开再握。实机不运行原有仿真任务。
6. 在主机浏览器打开 `http://127.0.0.1:8717/monitor` 查看左右手柄、驱动反馈、相机状态及 Quest 虚拟左眼画面。镜像只在监控页打开时按约 2 帧/秒尽力发送，不包括 Quest 系统界面和透视背景，不应作为低延迟操作依据。

左右控制器 Grip、姿态与夹爪属于一条 ROS 消息，驱动在同一回调内处理，以避免分话题乱序。真实反馈与相机都正常并不代表现场安全。UI 撤权、ROS 停发和驱动超时都不是硬件急停；首次现场验收应在硬急停可用、空载、低速、有人监护的条件下逐臂检查方向、行程、夹爪和物理停机时间。不要同时运行其他可向机械臂发令的控制进程。

EDG 指令、夹爪指令或重新接管时读取 TCP 失败会锁存驱动故障并撤权；重新握 Grip 不能清除该故障。确认并排除故障后需要重启相应驱动，再按双侧松开 Grip 的流程重新接管。驱动不会自动解除碰撞保护。
