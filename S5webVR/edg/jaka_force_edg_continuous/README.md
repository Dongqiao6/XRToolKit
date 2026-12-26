# JAKA S5 双臂 XYZ 连续导纳 · C++17 + Python

支持 `left`、`right`、`both`，默认 XYZ 三轴平移，工具姿态保持。**正常运行没有时长上限。按 Ctrl+C 或由 Python 设置停止事件结束。** 两侧各自响应本侧腕力。**持续推就持续走，松手时保持上一个目标，不回原点。** 详见[控制伪代码和推拉示例](CONTROL.md)。双臂模式同步发令、联动停发，未实现协同搬运、两臂相对位姿约束或碰撞规划。

已在 macOS 上运行 C++ 控制器、Python 客户端、双进程离线模拟和原始数据回放。原包不含厂商 SDK，未完成原 Jetson 的厂商库编译链接及实机联调。详见[验证记录](VERIFICATION.md)。

## 1　先跑离线双臂模拟

在本工程根目录执行，需要 C++17 编译器、Bash、Python 3.9+，无第三方 Python 依赖。模拟器不包含机器人 SDK。

```bash
bash build_sim.sh
python3 run.py simulate --arm both
```

按 **Ctrl+C** 退出。将 `both` 换成 `left` 或 `right` 可单独运行。模拟器在初始一秒后，循环模拟推 3 秒、松手 1 秒、反推 3 秒、松手 1 秒。左、右的 X 方向相反，反馈采用 8 个周期的模拟延迟。模拟时间不代表实机性能。

```bash
python3 examples/app.py
bash check.sh
python3 tools/replay.py "/原文件路径/JAKA_S5_开发交付_20261224.zip"
```

[应用示例](examples/app.py) 演示按回车结束、两臂不同阻尼及独立线程显示。自动测试只运行离线程序。回放脚本直接读取用户原始 ZIP 的指定数据文件。

## 2　哪些地方改 Python

|要做的事|文件|是否编译|
|---|---|---|
|分侧调质量、阻尼、死区、速度和显示刷新率|[settings.py](settings.py)|不用。改后重启 Python 并重新观察。|
|改界面、按钮、停止条件、日志转发或业务流程|[run.py](run.py)、[examples/app.py](examples/app.py)|不用。|
|集成其他 Python 应用|[python/jaka_edg.py](python/jaka_edg.py) 的 plan、review、run、on_feedback、stop_event|不用。|
|改导纳公式、坐标变换、逆解、硬限幅、双臂联锁或 SDK 调用|[src/xyz.hpp](src/xyz.hpp)、[src/controller.hpp](src/controller.hpp)、[src/kinematics.hpp](src/kinematics.hpp)、[src/field.cpp](src/field.cpp)、[src/bridge.hpp](src/bridge.hpp)|修改后测试并重新编译。|

保留原包 `jaka_edg_driver` 的分工和本机通信方式。Python 启动 C++、接收反馈、发送心跳及停止请求。原来的分段距离计划被导纳参数代替，原 `on_request` 分段和 `on_target` 逐帧回调不再生成目标。本工程有独立目录，不覆盖原驱动。

### Python 最小例子

```python
from threading import Event
from python import jaka_edg as edg

stop = Event()
latest = {}
p = edg.plan("both", right=edg.Tuning(damping_Nsm=2000))

def on_feedback(frame):
    latest[frame.side] = frame

# 界面线程或业务线程可调用 stop.set()。主线程也可使用 Ctrl+C。
result = edg.run(p, mode="simulate", on_feedback=on_feedback, stop_event=stop)
```

`run` 为同步调用。界面中可放在工作线程，并让按钮调用同一个 Event 的 `set()`。每次会话使用新 Event。反馈有 `side`、`slot`、`mono_ns`、`q`、`ft`、`force_N`、`offset_mm`、`measured_mm`、`speed_mm_s`、`age_us` 和 `holding`。空载采样阶段也保持目标。采样后 `holding=True` 表示当前帧保持上一次已接受的目标，不能据此断定实际速度已为零。回调应快速返回，耗时操作放在别的线程，使用定长队列或只保留最新值。阻塞 Python 会影响心跳。

只读观察可调用 `ticket = edg.review(p, on_feedback=on_feedback)`，成功手动结束后得到编号。真实执行使用 `edg.run(p, ticket, mode="execute", on_feedback=on_feedback)`，仍须现场交互确认。Python 端没有任意关节发令接口。

### 启动参数

`settings.py` 保留两份独立 Tuning。参数在启动时传给 C++ 并再次校验。已运行的控制器不热切换参数。

|参数|默认值|本工程允许范围|
|---|---:|---:|
|mass_kg 虚拟质量|41 kg|41–100|
|damping_Nsm 阻尼|1,640 N·s/m|1,640–4,000|
|deadband_N 合力软死区|2 N|2–6|
|speed_mm_s 模型合速度|3 mm/s|0.1–3|

**没有相对起点的累计位移限制。** 旧版 4.5 mm 模型球、5 mm TCP 半径及运行期间相对起始关节的 ±2° 限制均已移除。运动仍受可达性、关节行程、单步、速度、力、姿态、跟随和通信检查约束。松手时立即冻结指令，实机可能因跟随延迟继续移动一小段。程序没有回中项，结束也不下发回程指令。

升级时移除旧配置中的 `radius_mm`。本版 C++ 和 Python 要一起更新，重新编译并重新观察。旧观察编号不通用。

## 3　现场构建与运行

### 设备绑定

|项目|左臂|右臂|
|---|---|---|
|柜体、IP|S5160282，192.168.71.37|S5160297，192.168.71.36|
|本地 EDG 端口|10011|10010|
|工具 ID、偏航|2，45°|1，135°|
|用户系 1 的 RPY|π、π、0|0、0、0|
|逆解分支|J3 正、J5 负|J3 负、J5 正|

两侧工具偏移均为 (0,0,180) mm，用户系平移 (0,95,0) mm。机器人和传感器负载配置均为 2 kg、质心 (0,0,50) mm。每柜使用独立 SDK 实例，robot_id 均为 0。现场主机 `helios-desktop`，Ubuntu 22.04 aarch64，`eno1` 地址 192.168.71.51。沿用项目锁、网卡、MAC 和厂商 SDK 哈希校验。起点检查允许各自伸收起点附近或左手力记录、右 pose_check/right2 附近，逐关节 ±2°。历史姿态只用来拒绝异常起点，程序不负责移动到起点。**±2° 起始检查只在接管前生效。** 拖远后如果退出程序，当前位置可能不再满足下次接管要求，程序会拒绝启动。同一会话内松手再推不触发接管检查。

### 构建

将整个工程作为新目录放到原 Jetson，保留原来的上级锁目录和 SDK。构建只编译、测试和检查链接，不连接控制柜。

```bash
cd /home/admin/edg_gate_test/jaka_force_edg_continuous
bash build_jetson.sh
```

要求原始 `V2.3.2dev_linux` 的 C++ 头文件和 `libjakaAPI.so`。路径见 [build_jetson.sh](build_jetson.sh)。确认输出 `BUILD_OK`，并检查观察程序无伺服发送符号。原始交付文件可用 `sha256sum -c SOURCE_SHA256` 校验。构建时另外保存本次 C++ 源码及二进制摘要。

### 先观察

```bash
python3 run.py observe --arm both
```

这是 EDG 模式 1，首个 125 帧窗口保持空载。通过后会显示两侧用户系力与候选位移，观察程序不含发令函数。用已知方向的可控载荷核对每侧 X、Y、Z 正反方向。按 Ctrl+C 结束，查看输出的 `OBSERVATION_ID`。如果初始采样尚未完成、任一侧异常或退出回读失败，不生成有效编号。

```bash
python3 tools/report.py data/观察编号
```

### 真实执行

**以下调用可使机器人运动。** 先确认现场风险评估、独立急停和防护停止测试、柜端断联行为、工具、载荷、两臂扫掠和线缆净空。SDK 实机模式查询可能返回 2，需在控制柜确认实际模式。人员避开危险区，先用测试工装。节卡硬件手册列有改动后的安全检查要求。[使用前评估 §2.8](https://www.jaka.com/profile/upload/2026/01/29/20260129142108A007.pdf#page=15)

去掉起点半径后，必须按整个预定行程核实独立工作空间防护、实体停止措施、双臂间距和失联停止。程序不做障碍物检测或双臂避碰。持续偏置超过死区会被解释成持续推力。现场须实测松手后的剩余移动距离。

建议先逐臂 `--axes hold` 原位保持，再逐臂核验 XYZ，最后双臂。每次都用相同的臂侧、轴模式和调参做对应观察。原样保留 `--axes z` 作为可选的单轴诊断模式。未传 `--axes` 即为 XYZ。即使 hold 也会真实发令。

```bash
python3 run.py execute --arm both --ticket 观察编号
```

编号仅在同一次系统启动、同侧或同一双臂组合、相同模式和参数、起点及力基准复核通过时有效。300 秒有效期只约束开始接管。现场输入提示要求的确认串后，编号只能用一次。启动阶段须持续空载，正常运行至 Ctrl+C、Python 主动停止或保护触发。程序不自动上电、使能本体、清错、传感器校零、开启恒力或原厂拖拽。执行版沿用原包的无滤波伺服设置，退出后复核柜端配置。

## 4　实时控制与停止

- 在创建 SDK 对象前分进程。每臂单独建基准、计算模型和逆解。双臂在发令前交换同槽就绪状态，发令后核对时刻，相差超过 1 ms 判故障。任一侧出错即断开联锁并退出，不会让另一臂独立继续。两柜不是原子执行，已经交给 SDK 的指令不能撤回。
- 每槽读取同帧关节、角速度和腕部六维量。扣除工具系静止中位数，按实测姿态转至用户系。三维力经过径向软死区后，积分 `M dv/dt + B v = F_eff`。力矩用于监测。速度按三轴合速度限幅。进入死区的同一帧清零模型速度，直接重复上一成功关节目标。运动时按累计位移做固定姿态逆解。启动前用厂商 FK/IK 对局部探测点交叉检查，4 mm 探测距离仅用于这一步，未验证整个行程。首槽为两次稳定读取的现场参考关节，实测与参考差须在 0.005° 内。
- 目标通过独立检查后，以 `edg_servo_j(ABS, step_num=1, robot_id=0)` 在 8 ms 周期发送。参考[节卡 SDK 手册 EDG 关节伺服](https://www.jaka.com/docs/documents/SDK172/zh/_downloads/JAKA-SDK-Developer-Manual-V1.7.2-ZH.pdf#page=139)。控制循环不做磁盘写入、阻塞式 Python 应答或运动学 RPC。
- Python 每约 100 ms 发心跳。超过 500 ms 无新心跳、应用断连、读取失败、控制器跳帧、过期、逆解失败、跟随异常或发令失败均会触发停发。重复或跨帧只在当前槽期限内重读，最晚发令时刻为计划时刻后 2 ms。
- 保留 5 mm/s 实测 TCP 合速度和 0.04 mm 单步独立检查。每关节单步上限 0.016°，反馈角速度上限 3°/s。按所附 URDF 的关节行程向内预留 2°，同时排除 J5 与 180° 的任一整数倍相距不超过 20° 的姿态。此软件余量未经制动距离认证。跟随误差检查要求同一历史目标的关节和 TCP 偏差分别在 0.10° 和 0.25 mm 内，最多回看 8 个周期。
- 开始时绝对合力 ≤2 N，合力矩 ≤0.35 N·m。运行时原始补偿读数或扣基准后的合力超过 15 N、合力矩超过 2.5 N·m 即停发。超过死区且六分量连续 32 次完全不变也退出。长时漂移不会自动重新归零。
- 手动停止会阻止后续发令并尝试退出伺服、关闭 EDG 和登出。**Ctrl+C 是软件停止，不能代替硬件急停。** 完整状态在会话前后检查，循环内只用已知 EDG 字段。SDK 阻塞、进程挂起或断网时，程序无法保证实际停机时间。

## 5　记录

观察目录为 `data/编号/{left,right}/`，真实执行在 `data/编号/run/{left,right}/`。用 `python3 tools/report.py data/编号/run` 查看。每臂 `summary.txt` 有全程计数、峰值、停止原因和退出码。正常结束预期 `result=stopped`、`reason=manual_stop`、`postcheck=1`、`uncertain=0`。观察版 committed 仅表示候选通过。SDK 返回 0 也不能单独证明机械跟随完成。

`frames.csv` 只保存最后 4,096 个槽，约 32.8 秒，含时标、读取码、腕力、目标关节、实测关节、用户系力、模型与实测偏移、`holding` 和速度限幅标记。汇总字段 `holding_frames` 只统计空载采样之后的保持帧。手动停止时可能有最后一行未提交记录。需要全程记录时可从 Python 回调转给独立写盘线程，注意反馈为尽力传递，可能丢包。
