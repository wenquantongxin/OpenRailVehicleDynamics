# macOS Apple silicon 计算评价

## 运行配置

从 ORVD 源码根目录运行。将 `ORVD_APPLE_PREFIX` 设为[同一工具链构建的依赖前缀](../../build_and_install/MACOS.md#完整离线超级构建)。

```sh
cmake --preset release -DCMAKE_CXX_COMPILER="$(xcrun --find clang++)" \
  -DCMAKE_PREFIX_PATH="$ORVD_APPLE_PREFIX"
cmake --build --preset release --target orvd_qualification_runners
```

该目标只编译三个[车辆运行器](../../../tools/dynamics_qualification/README.md#run-a-vehicle)。
在构建树的 `tools/dynamics_qualification/` 下找到对应程序，按下表配置工况，用
`/usr/bin/time -l` 分别运行两次，每次指定独立的输出目录。

Apple M3 Max，16 核（12 个性能核、4 个能效核），48 GiB 统一内存。macOS 27.0.1 arm64，
AppleClang 21.0.0.21000503 与 Homebrew libomp 23.1.2。Release 构建使用 C++23、
`-O3 -DNDEBUG` 和严格浮点运算。

OpenMP 设为 `OMP_NUM_THREADS=8`、`OMP_THREAD_LIMIT=8`、`OMP_DYNAMIC=FALSE`、
`OMP_MAX_ACTIVE_LEVELS=1`。数学库限用单线程。进程不绑定 CPU，由 macOS 分配核心。

| 工况 | 时长 / s | 方法 | 容差 rtol / q / v / z |
|---|---:|---|---|
| GZ18 直线＋AAR6 | 20 | BDF2 | `1e-6 / 1e-7 / 1e-6 / 0.1 N` |
| GZ18 R300＋AAR5 | 16 | BDF2 | `1e-6 / 1e-7 / 1e-6 / 0.1 N` |
| IRW R300＋AAR5，被动 | 50 | BDF5 | `1e-8 / 1e-8 / 1e-7 / 1e-6 N` |
| IRW R300＋AAR5，100 Hz 受控 | 50 | BDF5 | `1e-6 / 1e-6 / 1e-5 / 1e-6 N` |

四个工况均以 60 km/h 起步，采用四通道不平顺（横向、竖向、轨距、侧滚），机械输出周期为 0.5 ms。
GZ18 采用标准 LM 踏面。两个车型均使用 ORVD 默认轮轨接触模型。
直线使用 `straight_level_1100m.json`，曲线使用 `r300_centerline_superelevation_1100m.json`。
IRW 受控工况采用全状态导向控制，转矩保持周期为 10 ms。运行参数见[车辆运行工具](../../../tools/dynamics_qualification/README.md)。

## 计时

每个工况独立运行两次。表中耗时为算术平均值，括号内为最小值和最大值，单位为秒。
推进／控制包含数值推进及受控工况的保持量同步和控制计算。完整进程取 `/usr/bin/time -l` 的 `real`，
包含模型载入、观测及结果写出。[实时系数](../README.md#计时定义)为仿真时长除以对应的平均墙钟时间。

| 工况 | 推进／控制 | 完整进程 | 推进／控制实时系数 | 完整实时系数 |
|---|---:|---:|---:|---:|
| GZ18 直线＋AAR6 | 4.148（4.119–4.178） | 10.600（10.42–10.78） | 4.821× | 1.887× |
| GZ18 R300＋AAR5 | 3.563（3.540–3.586） | 8.785（8.73–8.84） | 4.491× | 1.821× |
| IRW R300＋AAR5，被动 | 53.010（52.646–53.375） | 73.250（72.62–73.88） | 0.943× | 0.683× |
| IRW R300＋AAR5，100 Hz 受控 | 45.992（45.708–46.277） | 65.420（65.21–65.63） | 1.087× | 0.764× |

### 分项计时均值（s）

| 工况 | 后端构造 | 推进 | 同步 | 控制 | 观测 | 写出 |
|---|---:|---:|---:|---:|---:|---:|
| GZ18 直线＋AAR6 | 0.001 | 4.148 | 0 | 0 | 2.250 | 4.163 |
| GZ18 R300＋AAR5 | 0.001 | 3.563 | 0 | 0 | 1.922 | 3.252 |
| IRW R300＋AAR5，被动 | 0.002 | 53.010 | 0 | 0 | 8.173 | 11.985 |
| IRW R300＋AAR5，100 Hz 受控 | 0.002 | 45.750 | 0.196 | 0.047 | 7.807 | 11.546 |

## 积分工作量与内存

同一工况两次运行的积分工作量一致，连续状态、观测、接触斑及受控工况的控制事件表均逐字节一致。
峰值 RSS 为两次运行的驻留内存峰值中的较大值。IRW 被动工况的积分容差更严，比较两项 IRW 耗时时需考虑积分工作量的差异。

| 工况 | 接受内步 | 普通 RHS | 差分 RHS | Jacobian | 峰值 RSS / MiB |
|---|---:|---:|---:|---:|---:|
| GZ18 直线＋AAR6 | 38884 | 42838 | 72703 | 667 | 132.2 |
| GZ18 R300＋AAR5 | 32044 | 35773 | 58642 | 538 | 114.3 |
| IRW R300＋AAR5，被动 | 258967 | 310209 | 726193 | 4297 | 481.9 |
| IRW R300＋AAR5，100 Hz 受控 | 174418 | 231942 | 912093 | 5397 | 312.3 |
