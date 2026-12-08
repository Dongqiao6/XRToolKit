# JAKA 安全中间层无头回放压测

本包回放 MuJoCo 搬箱交接原型中的控制输入。`task_replay_v2.npz` 与冻结的 `task_replay.npz` 各包含 4,096 帧，选自各自完整的 7,250 帧任务。v2 在时间等距抽样后保留了实际发生的 Tier 2 帧，用该帧替换附近持续 Tier 1 的一个样本。模型使用 15 维位形空间（底盘 $x,y,\mathrm{yaw}$ 与双臂 12 轴），QP 使用 14 维控制输入（差速底盘 $v,\omega$ 与双臂 12 轴）。

## v3 全身运动学同轨对照

`task_replay_v3.npz` 保留 v2 的 4,096 个采样序号、代价函数、QP 限值和持箱状态，增加双臂标定树、15 维关节回读与可重构的闭链行。v2 路径使用已记录的全身 FK，由 NumPy 重算点 Jacobian、碰撞及闭链行。v3 路径从同一关节回读重算 C++ FK、点 Jacobian、相对 Jacobian 与约束行。两路共用原凸包 GJK 和同一严格 QP，记录 8 ms 与 16 ms 超期数。计时覆盖几何量至指令生成，排除控制器 I/O、感知、物理和候选对初筛。

```sh
bash build_linux.sh
python run_bench.py --compare-wholebody --gc off --output wholebody_jetson.json
```

Windows 复现在工作区根目录运行。

```powershell
python tools/windows-gcc.py g++ -O3 -march=native -DNDEBUG -std=c++17 -Wall -Wextra -Wpedantic -Werror=return-type -shared -static jetson_safety_bench/geometry.cpp jetson_safety_bench/geometry_batch.cpp jetson_safety_bench/fast_geometry.cpp jetson_safety_bench/wholebody.cpp -o jetson_safety_bench/geometry_bench.dll
python jetson_safety_bench/run_bench.py --compare-wholebody --output wholebody_windows.json
```

`wholebody_ab.json` 为本机 4,096 帧实测和数值等价报告。`same_pose_same_witness_equivalence` 逐项核查统一输入。整条新路径重算 FK 和 GJK 后的差异另列为 `fresh_fk_then_gjk_row_max_delta`。原 v1/v2 路径及结果保留。Linux aarch64 编译和测时尚待目标机执行。

## Jetson 一键运行

在 Linux aarch64 设备上，将整个目录拷入后执行以下命令。构建需要 Bash 与支持 C++17 的 `g++`，初次安装可从联网环境准备 wheel。回放全程离线。

```sh
cd jetson_safety_bench
python3.10 -m venv .venv
. .venv/bin/activate
python -m pip install numpy==2.2.6 scipy==1.15.3 osqp==1.0.5 daqp==0.11.2
bash build_linux.sh
python run_bench.py --compare-upgrade --gc off --output upgrade_jetson.json
```

新旧链路使用**同一份 v2 输入**，通过 `--compare-upgrade` 执行原凸包 GJK + OSQP，以及原生加速几何 + DAQP 主用 / OSQP 备用 + 三级回退。每帧按同一组候选几何对重新求见证点、更新可核对的距离与雅可比行；持箱闭链和其他非几何边界两边共用。实际记录的上一条命令限定单步加速度和制动，按每帧原始 8 ms 时基。回放不跨越降采样间隔积分。整段物理闭环请参见升级报告。

旧版命令和 `task_replay.npz` 保留。DAQP 和 OSQP 均有 CPython 3.10 的 Linux aarch64 wheel；可选的 ProxSuite 0.6.7 aarch64 wheel 要求 glibc 2.28 或以上。离线准备可在目标同架构环境先 `pip download` 并携带 wheel 目录，安装时使用 `--no-index --find-links`。 [OSQP wheel](https://pypi.org/project/osqp/1.0.5/#files) [DAQP wheel](https://pypi.org/project/daqp/0.11.2/#files) [ProxSuite wheel](https://pypi.org/project/proxsuite/0.6.7/#files)

```sh
python -m pip install daqp==0.11.2 proxsuite==0.6.7
python run_bench.py --solver osqp --gc off --output bench_osqp.json
python run_bench.py --solver osqp,daqp,proxqp --gc off --output bench_solvers.json
python run_bench.py --solver daqp --geometry scalar --jacobian scalar --gc on --output bench_scalar.json
python run_bench.py --solver daqp --geometry batch --jacobian vector --gc off --output bench_daqp.json
```

`--solver osqp_box` 在目标函数 Hessian 为正对角且解析解满足所有约束时直接使用该解，其余周期交给 OSQP。`quadprog` 是可选对照项，本机使用了 0.1.13。该版本的 Jetson CPython 3.10 环境需从源码构建。 [quadprog 发布文件](https://pypi.org/project/quadprog/0.1.13/#files) [quadprog 许可证](https://github.com/quadprog/quadprog)

`geometry.cpp` 来自 `unified_mm/geometry.cpp`，`geometry_batch.cpp` 保留旧凸包批量接口。`fast_geometry.cpp` 提供同一 ABI 下的新增 C++17 加速接口。Linux 脚本默认使用 `-O3 -march=native` 及编译警告检查，在目标机生成 `libgeometry.so`。需要指定可移植架构时可用 `GEOMETRY_ARCH=armv8-a bash build_linux.sh`。Windows 源码验证在工作区根目录运行以下命令。

```powershell
python tools/windows-gcc.py g++ -O3 -march=native -DNDEBUG -std=c++17 -Wall -Wextra -Wpedantic -Werror=return-type -shared -static jetson_safety_bench/geometry.cpp jetson_safety_bench/geometry_batch.cpp jetson_safety_bench/fast_geometry.cpp -o jetson_safety_bench/geometry_bench.dll
python jetson_safety_bench/run_bench.py --compare-upgrade --output upgrade_local.json
```

## 如何读报告

- `total_cycle_ms` 给出 p50、p95、p99 和最大值。总计时从几何变换与同候选对距离查询开始，到候选指令生成结束。`jacobian_ms` 计重新计算的 14 列点雅可比，`assembly_ms` 计约束装填，`validation_ms` 计独立数值校验及相应制动校验。`qp_and_validation_ms` 包含该校验、更新、求解和回退。感知、物理、候选对筛选、机器人 I/O 和调度等待在此离线计时之外。
- `tiers`、`escalation_count`、`acceleration_exceedance_frames` 和 `brake_min_travel_margin` 记录分层、外部停机请求、限加速度核验和制动余量。原路径对照保留旧切零行为供统计，包内执行过程只做 CPU 回放。Tier 3 制动命令仍有超出动态几何可行域的可能，`escalation_tick_ids` 用于定位独立停机链路需求。
- 旧版 `--solver` 对照默认使用录制约束。几何和雅可比实时重算与交叉核验，`--recompute-rows` 可在有可靠见证点时换入重算雅可比。旧版可分别报告后端更新、求解调用及内部求解耗时。
- `mode=qp` 仅比求解。`qp_attempts` 排除保持帧，`ratio_accepted` 以独立复查的原始约束残差 $\le 10^{-5}$ 和求解器成功状态判定。`rejected_tick_ids` 标出失败帧。求解器即使足够快，失败时仍须由真实控制系统进入停机或保持分支。
- 默认门槛为 p99 ≤ 8 ms 且超过 8 ms 的帧 ≤ 1%，对应回放计算支持 125 Hz 单速率。未达到该线时按同样规则检查 16 ms，给出双速率建议。超过 16 ms 门槛时报告预算不足。统计为纯计算，基础执行器 I/O、调度器抢占预算、感知、渲染及磁盘同步需要在机载后续核验。`target_machine_class` 标记运行平台是否为 Linux ARM64。
- `--gc off` 仅在回放热路径内暂停 CPython 循环垃圾收集，退出时恢复。回放时间戳已随轨迹打包，运行无需 Rerun、ROS、JAKA SDK 或 MuJoCo。准备 Jetson 实测时记录 JetPack、功耗模式、温度和后台负载，避免把单次最大值当作调度保证。

`upgrade_ab.json` 是本机 4,096 帧新旧架构结果，记录输入采样包、上游任务回放、几何源码和本次动态库的 SHA-256。冻结的 `bench_report.json`、`solver_ab.json` 和 `optimization_ab.json` 保留上一轮实验。复测可用 `--output` 保存新结果。Windows x86-64 已从源码构建并完成回放，Linux aarch64 编译及机载闭环频率需在 Jetson 核验。

在完整项目目录下可重跑 7,250 帧求解器对照。Jetson 只需本包即可实测随包 4,096 帧。

```sh
python jetson_safety_bench/subset_replay.py sim_safety_demo_v2/results/qp_replay.npz jetson_safety_bench/task_replay_v2.npz --frames 4096 --preserve-tier2
python jetson_safety_bench/run_bench.py --mode qp --solver osqp,daqp,quadprog,osqp_box,proxqp --tape sim_safety_demo_task/results/qp_replay.npz --output solver_ab_new.json
```
