# 节卡 EDG · 单 Orin 双臂接入

何东娇第 1–2 天先在单 Orin 上核对左右臂的独立 EDG 会话和停止响应，再接 50 Hz 腕力线程、PGI-140 与 camera_zone 负载。两臂启动前先核对下面三项。

1. **分配两个客户端反馈端口。** C++ 的默认客户端地址是 0.0.0.0、默认端口是 10010。两臂如果沿用默认值，在同一个 Orin 上会竞争同一反馈端口。本项目左右臂分别使用 JAKAZuRobot 实例，显式传入 Orin 连接控制柜所用网卡的实际 IPv4 地址和两个不同的可用 UDP 端口，例如左 10010、右 10011。现场记录“控制柜 IP → Orin 客户端 IP:端口”，逐臂确认反馈归属。edg_mode=0 允许伺服；使用下方 C++ 成员 edg_init 和 edg_servo_j 指定端口、模式和步数。简化 C 接口 edg_init 没有端口参数，edg_servo_j 没有 step_num 参数。
2. **核实进程实际加载新版库。** XRToolKit/VR_safe 自带的同名 libjakaAPI.so 同样是 AArch64，但内置版本串是 V2.2.7stable_linux；本包选定库的版本串为 V2.3.2dev_linux。两者 SONAME 相同。编译时同时指定新版头文件目录、链接目录和 -ljakaAPI，在 Orin 上对实际节点执行下方的 ldd 并核对解析出的路径与哈希。新版库的 RUNPATH 指向厂商机 /sdk_dev/...。
3. **验证实际停车与复位。** 针对 EDG 没有独立 edg_stop 导出，edg_init 的 en=false 只关闭 EDG 功能。厂商包没有独立 servo_j 测试源码。前两天须在硬急停可用、监护到位的空载低速条件下，分别杀发令进程、拔机械臂控制网线。记录最后发令、撤权、实际关节停稳和人工复位后的状态。200–300 ms 是本地看门狗撤权窗口；实际停车时间与距离须独立测量，未经验证不得继续带载。

## 文件和校验范围

从本说明所在目录定位文件。最小加发 ZIP 的解压目的地为项目的 `external_inputs/jaka_edg_sdk/`，其中 `linux-aarch64/include/cpp/` 有 JAKAZuRobot.h、jktypes.h 和 jkerr.h；`linux-aarch64/include/c/` 有 jakaAPI.h、jktypes.h 和 jkerr.h；`linux-aarch64/lib/libjakaAPI.so` 为所选运行库。ZIP 根包含本说明和本批次的 [SHA256SUMS.txt](SHA256SUMS.txt)，以包内新相对路径校验六个头、一份库和本说明。

完整工作区保留现场原包的原始目录层次。厂商基目录为 `SDK V2.3.2/SDK V2.3.2/Linux/x86_64-aarch64-linux-gnu/Linux/c&c++`，C++ 和 C 头分别位于其 `inc_of_c++/`、`inc_of_c/`，库在 `aarch64-linux-gnu/shared/`。工作区同名 SHA256SUMS.txt 验证全部 77 份厂商原件；工作区与最小包各用随附清单。原 ZIP 保留在交付位置，大小 66,136,204 字节，SHA-256 为 `5d60feb671d4acd82e297be6a5817a30a964eef638f2f5b63bc926274bd94d55`。另含 Windows、i686、x86_64 及 Python 分发，这些仅留完整原件。

本包选定的库为 19,681,720 字节的 ELF64、小端、ET_DYN、e_machine=183（AArch64）。SHA-256 为 `2c470fa2f15ca92a7fc0d84d2f6fe51cc03fbf6e2be6d07696b1eb84d749c8ac`。同级 shared/ 只有该库，动态段 DT_NEEDED 的七项均为目标系统组件。原包 Python 分支中的同架构 API 库与它逐字节相同。校验时使用本包唯一的原生 C/C++ 库。

## 动态符号与头文件

在 Windows 上解析 ELF 文件头，按动态符号表的绑定、可见性和定义节检查导出，并用 GNU readelf 复核 Orin 库。Linux 三种架构的 API 库均定义下列 8 个未修饰 C 导出以及 5 个对应的 C++ EDG 方法，jkrc.so 均未定义这些对外 EDG 入口。以下声明逐行取自本包的 Orin 头文件。

**C++**　`JAKAZuRobot.h` 第 853–904 行。

```cpp
errno_t edg_init(BOOL en = true, const char* edg_stat_ip = "0.0.0.0", int edg_port = 10010, int edg_mode = 0);
errno_t edg_servo_j(const JointValue *joint_pos, MoveMode move_mode, unsigned int step_num = 1, unsigned char robot_id = 0);
errno_t edg_servo_p(const CartesianPose *cartesian_pose, MoveMode move_mode, unsigned int step_num = 1, unsigned char robot_id = 0);
errno_t edg_get_stat(EDGState *edg_state, unsigned char robot_id = 0);
errno_t edg_stat_details(unsigned long int details[3]);
```

**C**　`jakaAPI.h` 第 1512–1588 行。C 符号需要句柄，带端口或步数的版本使用各自的 `_extend` 名称。

```c
DLLEXPORT_API errno_t edg_init(const JKHD *handle, BOOL en, const char* edg_stat_ip);
DLLEXPORT_API errno_t edg_servo_j(const JKHD *handle, const JointValue *joint_pos, MoveMode move_mode);
DLLEXPORT_API errno_t edg_init_extend(const JKHD *handle, BOOL en, const char* edg_stat_ip, int edg_port, int edg_mode);
DLLEXPORT_API errno_t edg_servo_j_extend(const JKHD *handle, const JointValue *joint_pos, MoveMode move_mode, unsigned int step_num, unsigned char robot_id);
DLLEXPORT_API errno_t edg_servo_p(const JKHD *handle, const CartesianPose *cartesian_pose, MoveMode move_mode);
DLLEXPORT_API errno_t edg_servo_p_extend(const JKHD *handle, const CartesianPose *cartesian_pose, MoveMode move_mode, unsigned int step_num, unsigned char robot_id);
DLLEXPORT_API errno_t edg_get_stat(const JKHD *handle, EDGState *edg_state, unsigned char robot_id);
DLLEXPORT_API errno_t edg_stat_details(const JKHD *handle, unsigned long int details[3]);
```

| 参数或数据 | 此版本的约定 |
|---|---|
| en、edg_stat_ip、edg_port、edg_mode | en 为真启用、为假关闭 EDG。IP 和端口属于接收反馈的 SDK 客户端。模式 0 可调用全部 EDG 接口，模式 1 排除 EDG 关节与笛卡尔伺服。双控制柜对应的两个会话必须显式配置客户端 IP 和不同的反馈端口，并现场核对每条反馈的来源。 |
| joint_pos、move_mode | EDG 关节接口要求已处于 servo move 模式。JointValue 含 double jVal[6]，单位 rad。该函数注释指定绝对或增量运动，对应 ABS / INCR。 |
| step_num、robot_id | C++ 及 C 扩展接口的运动周期为 step_num × 8 ms，step_num ≥ 1。1 对应名义 125 Hz，双臂在开启腕力、PGI 和感知后能否维持节拍须实测。C++ 的 robot_id 默认 0，注释建议使用默认值。 |
| EDGState | 包含 jointVal（rad）、jointVel（rad/s）、jointTorq、cartpose、torqSensor、IOState。jointTorq 的厂商注释原文单位为 `N/m`，用于换算前须确认；cartpose 的平移以 mm 表示、rpy 以 rad 表示。torqSensor 的 FTxyz 有 fx/fy/fz/tx/ty/tz，字段没有给出补偿类型、力矩单位或采样率。 |
| edg_stat_details、返回值 | details 为含 3 个 unsigned long int 的数组，注释只描述为反馈发出时的时间戳，三项含义与单位均未注明。errno_t 与 BOOL 均为 int；jkerr.h 定义 ERR_SUCC 为 0。 |

下列 `JAKAZuRobot` 声明及动态符号亦已核对。关闭 EDG 使用 `edg_init` 的关闭开关，库中未找到独立名为 `edg_close` 或 `edg_stop` 的公开符号。退出会话、撤销运动请求或收到成功返回，都需要结合真机反馈验证实际停稳。

```cpp
errno_t servo_move_enable(BOOL enable, BOOL is_block = true, int robot_id = 0);
errno_t motion_abort();
errno_t login_out();
errno_t get_torque_sensor_data(int type, TorqSensorData* data);
```

独立腕力查询的 type 注释为 1 兼容 actTorque、2 原始、3 已去重力和偏置。EDGState.torqSensor 未标注同一口径。何东娇在第 1–2 天记录独立 50 Hz 腕力线程与 PGI 控制并发时的 EDG 发令间隔、反馈归属、漏帧和实际停机；吴曼霞第 3 天接收原始数据、通道类型与设备坐标后校零并核对重力扣除。

## Orin 链接与上机复核

用 C++17 编译节点时加入 `-I"$INC"`，在目标文件后加入 `-L"$LIBDIR" -ljakaAPI`。以下片段在 SDK 目录执行。工作区原始路径含空格和 &，保留引号。为节点配置可解析到选定安装目录的运行路径。对实际节点做 ldd 时应使用与 ROS 启动器一致的运行环境，避免只检查到另一套环境的解析结果。

```sh
sha256sum -c SHA256SUMS.txt
if [ -d linux-aarch64 ]; then
    INC="$PWD/linux-aarch64/include/cpp"
    LIBDIR="$PWD/linux-aarch64/lib"
else
    B="$PWD/SDK V2.3.2/SDK V2.3.2/Linux/x86_64-aarch64-linux-gnu/Linux/c&c++"
    INC="$B/inc_of_c++"
    LIBDIR="$B/aarch64-linux-gnu/shared"
fi
LIB="$LIBDIR/libjakaAPI.so"
readelf -h -d -V "$LIB"
readelf --dyn-syms --wide "$LIB" | c++filt | grep 'edg_'
ldd "$LIB"
# NODE 取自实际 ROS 启动的节点可执行文件的绝对路径。
: "${NODE:?请先设置 NODE 为当前实际节点的绝对路径}"
ldd "$NODE"
LOADED=$(ldd "$NODE" | sed -n 's/^[[:space:]]*libjakaAPI[.]so => //p' | sed 's/ (0x[[:xdigit:]]*)$//')
if [ -f "$LOADED" ]; then
    readlink -f "$LOADED"
    sha256sum "$LOADED"
else
    echo 'ldd 未解析到现存 SDK 文件，请核对加载方式与进程环境。'
fi
```

若由运行时动态加载、ldd 不显示库，则在启动后用 `grep -F libjakaAPI.so /proc/<节点PID>/maps` 读取实际映射路径，再核对 SHA-256。应解析到当前部署的新版文件。需要检查 C++ 修饰名时，两个核心符号分别为 `_ZN11JAKAZuRobot8edg_initEiPKcii` 和 `_ZN11JAKAZuRobot11edg_servo_jEPK10JointValue8MoveModejh`。

DT_NEEDED 列出 libpthread.so.0、libdl.so.2、libstdc++.so.6、libm.so.6、libgcc_s.so.1、libc.so.6、ld-linux-aarch64.so.1。符号版本需求包含 GLIBC_2.29、GLIBCXX_3.4.26、CXXABI_1.3.8。六个厂商头文件已齐备。上机检查 ldd 无 not found，核对固件与许可，再记录双臂反馈间隔、并发读力和夹爪时序、断链停止与复位。
