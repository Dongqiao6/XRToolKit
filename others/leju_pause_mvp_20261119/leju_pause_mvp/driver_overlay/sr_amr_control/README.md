# 底盘驱动覆盖文件

本目录随整包部署。现场在隔离区内、机器人停稳且箱子已受托后，在独立的 ROS 2 Humble 工作树中核对源版本。将以下四份覆盖文件复制到 `demo/src/sr_amr_control/` 的同名相对路径，重编 `sr_amr_control`，并让启动终端加载对应安装目录。保留现场原文件和实际运行版本记录。

| 文件 | 原始源码 SHA-256 |
| --- | --- |
| `sr_amr_control/remote_control.py` | `dd40b3cd3976eacb4519473af4308482c0478e8007a63324acbc5e8e686a3336` |
| `sr_amr_control/main.py` | `99922c5a856b7bd472005febb72331ca5a804f91d251f1d6758d18204892832e` |
| `sr_amr_control/state_publisher.py` | `309fce31be3e408fd0b7386d8c67d18bc3480c75d9222737462a162324e27ba1` |
| `launch/amr_control.launch.py` | `69381daf00fa00665765f564e066ef4b27638a06e823f548bc1fb3db15e84dd7` |

这些哈希来自审阅的 `worktrees/integration/demo/src/sr_amr_control/` 文件，按 LF 换行计算。现场文件差异需要在独立工作树里先核对，再合并对应改动。旧底盘进程停止后，沿用原底盘连接配置和 Python 环境，额外传 `leju_mvp_guarded_mode:=true`。使用原 `tools/start_chassis.sh` 时，该脚本会把此启动参数传给 ROS 2。守护标记 `/sr_amr_control/leju_mvp_guard_status` 需由实际驱动持续发布。

受限模式只接收 `/sr_amr_control/leju_mvp_cmd_vel` 的 `geometry_msgs/TwistStamped`。要求唯一命令节点为 `/leju_mvp_control`，消息使用本机当前系统时间和 `base_link`，横移为零。限幅为纵向 ±0.10 m/s、角速度 ±0.30 rad/s，命令采集时间最多落后 200 ms，时钟最多超前 10 ms。底盘使能、来源变化、失联后，司机程序需要先送新的显式零速，驱动确认 vendor 零速调用和新鲜物理状态后才会再次接受非零命令。反馈确认实际停车由上层独立完成。

这一启动方式停用旧 Joy 和普通 Twist 接口，并省略自主导航、充电、定位动作入口。OBA 由现场维持开启，底盘反馈必须检查其实际值。守护模式只在厂商遥控模式、OBA 开、急停状态明确为 `STATE_EMERGENCY_NONE`，且底盘 SDK 状态刚刷新时允许非零速度。若 OBA 导致平移受阻，现场处理安装、标定或驾驶方式。保留物理急停和独立防护。ROS 图检查用于避免集成时误启旧写入节点，机器人 ROS 网络仍需保持隔离。现场需测最坏负载下停止距离、SDK 卡顿及网络掉线时的停车行为。

在整包根目录执行离线底盘测试。

```bash
python3 -B -m unittest discover -s driver_overlay/sr_amr_control/test -q
```

本版 39 项假底盘测试通过，覆盖旧速度重放、超时、零速先行、重复或陈旧命令、多发布者、厂商反馈停更、速度字段缺失和 OBA 失效。底盘的反馈时间戳是驱动收到厂商响应时的时间，需实测它与实际运动测量的延迟。ROS 2 启动、真实反馈频率和真机制动仍需现场验证。
