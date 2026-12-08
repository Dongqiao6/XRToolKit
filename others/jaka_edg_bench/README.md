# EDG 双臂测试 · Orin 上机手册

本目录是节卡 **EDG（external data guider，外部数据引导）** 双臂 UDP 的实测工具，
配套 `../jaka_edg_aarch64_min`（新库 **V2.3.2dev_linux**，AArch64）。
用途：在单台 Orin 上核对双臂 125 Hz EDG 会话、异常停机、以及“EDG 开着时 50 Hz 读腕力 / 控夹爪”的冲突。

> 本目录源码 + 这些说明与 `edg_dual_test` 一起进库；`.so`、`.npz` 等二进制已随
> `jaka_edg_aarch64_min` / `jetson_safety_bench` 一并入库。

---

## 0. 前置：现场网络与两臂 IP

| 项 | 值 |
|---|---|
| 左臂控制器 | `192.168.71.37` |
| 右臂控制器 | `192.168.71.36` |
| Orin 连控制柜的网卡 | `192.168.71.51`（`eno1`） |
| 左臂 EDG 反馈端口 | `10010` |
| 右臂 EDG 反馈端口 | `10011` |

记录口径：**控制柜 IP → Orin 客户端 IP:端口**。左臂反馈是
`192.168.71.37 → 192.168.71.51:10010`，右臂是 `192.168.71.36 → 192.168.71.51:10011`。
逐臂确认反馈归属，别把两臂的 UDP 帧混在一起。

> **坑 1（端口）**：C++ 的 `edg_init` 默认 `edg_port=10010`。两臂如果在同一台
> Orin 上都不传端口，两个会话会抢同一个 10010，反馈串包。必须一左一右显式分开
> （10010 / 10011），并把 Orin 实际网卡 IP 当 `edg_stat_ip` 传进去（不是 `0.0.0.0`）。

---

## 1. 在 Orin 上取代码 + 编译 + 校验库版本

在 Orin（`helios-desktop`）上：

```sh
cd /home/admin/Documents/dj_main/XRToolKit
git fetch origin && git checkout feat/servo-governors-port
git pull --ff-only origin feat/servo-governors-port

cd others/jaka_edg_bench
bash build.sh
```

`build.sh` 会做三件事，任何一步失败都会退出，**不要绕过它**：

1. 用新头文件 + 新库目录编译 `edg_dual_test`，并写入 `-Wl,-rpath` 指向
   `others/jaka_edg_aarch64_min/linux-aarch64/lib`。
2. `ldd edg_dual_test`，检查 `libjakaAPI.so =>` 解析到的**绝对路径**。
3. 对该路径 `sha256sum` + 查版本串，必须是 **V2.3.2dev_linux**，否则报错退出。

> **坑 2（旧库）**：`VR_safe` / `demo` / `Vision_Teleop` 里各有一份同名
> `libjakaAPI.so`，SONAME 相同，但版本串是 **V2.2.7stable_linux**。如果只加
> `-L` 不加 `-Wl,-rpath`、或运行环境里有 `LD_LIBRARY_PATH` 指向旧目录，
> 程序会错连旧库。编译完一定看 `ldd` 的解析路径，别只看“能编译通过”。

手动复核（可选，等价于 build.sh 末尾的检查）：

```sh
ldd edg_dual_test | grep jakaAPI
# 期望：libjakaAPI.so => .../others/jaka_edg_aarch64_min/linux-aarch64/lib/libjakaAPI.so
strings -a ../jaka_edg_aarch64_min/linux-aarch64/lib/libjakaAPI.so | grep -oE 'V2\.[0-9.]+(dev|stable)?_linux' | sort -u
# 期望：V2.3.2dev_linux
```

`edg_dual_test check` 会在运行时再打印一次“进程实际映射到的 .so 路径 + 版本串”，
作为加载时二次确认。

---

## 2. 测试一：双臂 EDG UDP 跑 125 Hz

### 2.1 先把两臂上电 + 使能 + 进伺服

用示教器把两臂 **power on → enable**（保留硬急停在手边）。也可以让程序自己来，
但那样就少了“有人在现场”这一步，不推荐首次这样跑：

```sh
# 默认不碰电源/使能，认为你已经用示教器做好。真要程序代做再加 --power。
```

### 2.2 先跑“保持”（hold）模式，纯验证 125 Hz 节拍与反馈

hold 模式把“当前关节角”每 8 ms 原样发回去，**机械臂不动**，最适合先验证节拍和
反馈链路，不冒运动风险：

```sh
cd /home/admin/Documents/dj_main/XRToolKit/others/jaka_edg_bench
./edg_dual_test dual \
  --left 192.168.71.37 --right 192.168.71.36 \
  --client 192.168.71.51 \
  --left-port 10010 --right-port 10011 \
  --rate 125 --duration 30
```

看输出最后一段：

```text
iterations         : 3750          # 30s * 125
achieved rate      : 124.9 Hz      # 实际发令节拍
interval us p50/p95/p99/max : 8000 / 8001 / 8003 / 8120   # 发令间隔
loop us    p50/p95/p99/max : 3 / 5 / 9 / 41               # 单次发送耗时
deadline misses    : 0 (0.00 %)    # 跟不上的周期数
edg_servo_j errors : left 0, right 0
```

判据（125 Hz 单速率）：
- `interval` p99 接近 `8000 us`（= 8 ms），`max` 不要频繁超 `8000 + 抖动预算`；
- `deadline misses` 接近 0；
- `edg_servo_j errors` 左/右都是 0。

同时生成了两个日志：
- `edg_dual_<ts>_loop.csv`：每个周期的实际间隔、发送耗时、左右 `edg_servo_j` 返回值。
- `edg_dual_<ts>_fb.csv`：每秒一行的 EDG 反馈（双腕 `torqSensor.fx/fy/fz`、
  关节速度模长、`edg_stat_details` 时间戳）。

### 2.3 再加“极低速漂移”，确认真的在动、反馈在更新

让 6 号关节以 **1°/s** 极低速连续漂移（无载、低速、可随时急停），确认运动链路
和反馈 `jointVal` 在变：

```sh
./edg_dual_test dual \
  --left 192.168.71.37 --right 192.168.71.36 \
  --client 192.168.71.51 \
  --left-port 10010 --right-port 10011 \
  --rate 125 --duration 20 --vel-deg-s 1.0 --joint 5
```

`--vel-deg-s` 是关节角速度（度/秒），`--joint 5` 是 6 号关节（手腕）。结束后程序
会按顺序 `edg_init(false)` → `servo_move_enable(false)` → `login_out()`。

跑完看 `edg_dual_*_fb.csv` 末尾新增的 `jL0..jL5` / `jR0..jR5` 列：漂移关节（6 号）
的 `jL5`/`jR5` 应该随时间单调变 ~0.0174 rad/s（=1°/s）。**注意**：本固件的
`EDGState.jointVel` 实测恒为 0（不填充），所以别用 `vL`/`vR` 判运动，要用
`jointVal` 的变化量判。`torqSensor` 的 `fx/fy/fz` 非零且每秒在更新，说明 EDG 反馈
链路是通的（这也正是“双腕力”的来源）。

---

## 3. 测试二：异常停机（杀发令进程，量滑行）

原理：发令进程被 `kill -9` 后没有机会执行 `edg_init(false)` 清理，控制器侧的本地
看门狗会在 ~200–300 ms 撤权停住机械臂。用**独立的只读登录**（`observe` 模式）在
另一条连接上持续读关节角，量“撤权后滑了多久、滑了多远”。

> 只读的 `observe` 走的是**普通 SDK 通道**（不是 EDG）。EDG 开着时普通通道可能返回
> `-58`——这本身也是测试 3 要确认的现象；如果 `observe` 的 `ret_pos` 一直是 `-58`，
> 说明普通通道读不了关节角，那就改用控制器 `10000` 端口的被动 JSON 流
> （见 3.3 的替代方案）或物理手段（录像 + 标尺）量滑行。

### 3.1 一键脚本

```sh
cd /home/admin/Documents/dj_main/XRToolKit/others/jaka_edg_bench
LEFT=192.168.71.37 RIGHT=192.168.71.36 CLIENT=192.168.71.51 \
  KILL_AFTER=5 TOTAL=15 DRIFT=1.0 \
  bash probe_kill.sh
```

脚本做的事：起两个 `observe`（左右各一个只读登录，200 Hz）→ 起 `dual`（1°/s 漂移）
→ 5 秒后 `kill -9` 发令进程 → 等 observe 跑完 → 对两份 CSV 跑 `analyze_stop.py`。

### 3.2 读结果

`analyze_stop.py` 会打印两件事：

1. **返回码直方图**：`get_actual_joint_position` 是否一直 `0`（能读），还是 `-58`
   （普通通道被 EDG 占用）。这是判据 A。
2. **停机延迟 / 滑行角**（仅当能读到关节角）：
   ```text
   kill_time=... stop_time=... stop_delay=212.3 ms
   angular travel after moving ended: 0.00349 rad (0.200 deg total across 6 joints)
   ```

   停机延迟 = `stop_time - kill_time`；滑行 = 撤权后累计的关节角位移。
   记录两臂各自的数值，**未经验证 ≤ ~300 ms 之前不要带载**。

### 3.3 若 observe 返回 -58 读不到角（普通通道被占）

这是预期内的一种结果，记下来即可。此时改用控制器 `10000` 端口的被动 JSON 流测滑行
（该流只在控制器侧推，不登录、不发指令、不受 `-58` 影响；缺点是默认约 2 s 一条，
对“滑了多久”只能给上界，量不了精细滑行）：

```sh
python3 - <<'PY'
import socket, json, math, time
s = socket.create_connection(("192.168.71.37", 10000), timeout=3)
buf = ""
dec = json.JSONDecoder()
start = time.time()
while time.time() - start < 20:
    buf += s.recv(65536).decode("utf-8", "ignore")
    while True:
        i = buf.find('{"len"')
        if i < 0: buf = ""; break
        try: obj, end = dec.raw_decode(buf, i)
        except ValueError: buf = buf[i:]; break
        buf = buf[end:]
        j = obj.get("joint_actual_position")
        if isinstance(j, list) and len(j) >= 6:
            print(f"{time.time()-start:6.2f}s", [round(float(x),3) for x in j[:6]])
PY
```

要精细量滑行距离就用物理手段：低速下在 6 号关节贴个指针 + 标尺，全程录像，回看
帧号换算滑行角。

---

## 4. 测试二（并发）：EDG 开着时，50 Hz 读双腕力 / 控夹爪是否报 -58

这是为了回答“EDG 会话期间，另起线程 50 Hz 读腕力、控 PGI-140 夹爪，会不会冲突”。

```sh
cd /home/admin/Documents/dj_main/XRToolKit/others/jaka_edg_bench
./edg_dual_test concurrent --ip 192.168.71.37 --duration 20
# 想顺便在极低速下读力，加：--vel-deg-s 1.0 --joint 5
```

`concurrent` 会：登录 → `servo_move_enable` → 读当前关节角 → `edg_init`，然后起**两个线程**：

- **125 Hz 驱动线程**：持续发 `edg_servo_j`（默认 hold 原地，或 `--vel-deg-s` 低速漂移）。
  **这步必须有**——EDG 状态帧只有控制器收到 EDG 伺服命令后才会推给客户端，不驱动时
  `edg_get_stat` 会一直返回 `-64`（`ERR_EDG_NO_DATA`，还没收到帧）。
- **50 Hz 读线程**：每 20 ms 做四件事并统计各自返回码：
  1. `edg_get_stat(&st)` → `st.torqSensor`（**EDG 原生腕力**，驱动起来后应返回 `0`）；
  2. `get_torque_sensor_data(3, &ts)`（普通 SDK 腕力接口，可能返回 `-58`）；
  3. `get_actual_joint_position(&jv)`（普通 SDK，可能返回 `-58`）；
  4. `get_robot_status_simple(&sts)`（普通 SDK 命令通道探针，可能返回 `-58`）。

判读：

- 如果 2/3/4 都是 `-58` 而 1 一直是 `0`：**EDG 占用期间普通 SDK 通道整体被锁**，
  `send_tio_rs_command`（PGI 夹爪）走同一条普通通道，**也会 `-58`**。结论就是：
  - 腕力改用 `edg_get_stat().torqSensor` 读；
  - 夹爪要在 EDG 之外的时机控制，或走独立于 JAKA SDK 的通道；
  - 不要指望“EDG + 普通接口并发”混用。
- 如果 2/3/4 返回 `0`（普通读接口仍可用）：说明该固件/许可下只锁运动类普通接口，
  读腕力可并行，但**夹爪 `send_tio_rs_command` 是命令接口，仍需单独验证**——此时在
  现场单独发一条夹爪初始化/读寄存器命令，确认是否 `-58`。

`-58` 即 `ERR_EDG_RUNNING`（jkerr.h）：**“EDG running, customer can only use edg interface”**。
这是**预期**行为，不是崩溃；只要按上面分流（力走 EDG、夹爪分时/分通道）就不会踩坑。

---

## 5. 返回码速查（jkerr.h 摘录）

| 码 | 含义 |
|---|---|
| `0` | `ERR_SUCC` |
| `-7` | `ERR_NOT_ENABLED`（未使能） |
| `-8` | `ERR_DISABLE_SERVOMODE`（不在伺服模式） |
| `-20/-21/-22` | 保护性停机 / 急停 / 软限位 |
| `-57` | `ERR_EDG_INIT`（edg_init 失败，查端口/客户端 IP/许可） |
| `-58` | `ERR_EDG_RUNNING`（EDG 占用，只能用 EDG 接口） |
| `-59` | `ERR_EDG_MODE`（edg_mode 不允许 servo_j） |
| `-62` | `ERR_SERVO_FULL`（伺服队列满，发令跟不上） |
| `-63` | `ERR_SERVO_NOT_RUN` |
| `-64` | `ERR_EDG_NO_DATA`（还没收到 EDG 帧，稍候） |

`edg_servo_j` 报 `-62` 连续出现，说明节拍没跟上（看 `deadline misses` 和系统负载，
比如同时跑的腕力线程/PGI/camera_zone 是否把调度挤爆）。

---

## 6. 安全红线

- 真机前确认硬件急停、围栏、监护到位；**先无载、低速**。
- 首次 125 Hz 只跑 **hold**（不动）；确认节拍/反馈/库版本都对，再上 `--vel-deg-s` 低速漂移。
- kill 测试会故意让机械臂短暂滑行，务必低速、无载、有人盯着。
- 撤权窗口按厂商给的是 200–300 ms；实际停机时间/滑行距离必须以实测为准，未验证不进入带载。
