<div align="center">

# OpenRailVehicleDynamics

[English](README.md) · **简体中文**

**首款源码公开的 C++ 轨道车辆动力学计算平台**

[![License: BUSL-1.1](https://img.shields.io/badge/license-BUSL--1.1-blue)](LICENSE) ![C++23](https://img.shields.io/badge/C%2B%2B-23-00599C) ![CMake 3.24+](https://img.shields.io/badge/CMake-3.24%2B-064F8C) ![Linux | Windows | macOS](https://img.shields.io/badge/platform-Linux%20%7C%20Windows%20%7C%20macOS-lightgrey)

<img src="apps/vehicle_modeling_web/screenshots/gz18_three_car_r300_modeling.png" width="900" alt="ORVD 建模界面中的 GZ18 三车编组与半径 300 m 的曲线，左侧为模型树，右侧为首车车体属性">

</div>

**OpenRailVehicleDynamics**（ORVD）将三维线路、轨道不平顺、轮轨接触、车辆多体系统、悬挂与作动、采样控制和时间积分连接为一条透明的计算链。用户以 JSON 定义装配完整车辆，计算车体与轮对运动、逐轮接触斑、三向轮轨力、蠕滑率和控制事件。

ORVD 也支持道路列车的动力学分析，可计算车体运动、轮胎力和铰接反力。用户还可以用刚体、关节、约束和力元建立一般机械系统的模型，包括带闭合回路的机构，分析其运动和受力。

## 核心能力

| 领域 | 能力 |
|---|---|
| 刚体与力元 | 刚体与关节的树形装配、位置／速度运动学、质量矩阵、逆／前向动力学、外力投影与关节反力。平动弹簧阻尼、点对点线性弹簧阻尼、点对点迟滞弹簧、串联弹簧黏性阻尼、点对点串联弹簧双斜率阻尼、饱和分段阻尼、侧滚元、参考架线性衬套、主动转矩力偶、重力及接触力和力矩 |
| 闭链约束 | 坐标系对约束、定距约束和关节坐标的线性耦合，可与轮轨接触或轮胎并用；约束力与加速度一同求出，起动时和每个积分步末把位置与速度修正到约束上；可以容许冗余，并判断哪些反力分量唯一。带输入转角坐标系的模型暂不能使用约束 |
| 预载与起动 | 不带轮胎的系统在给定位姿下的弹簧预载荷与轮载；车辆以给定速度开始运行时各部分的速度与内力，路面上的车辆另求平衡位姿 |
| 线路与不平顺 | 平面曲率、超高、恒坡、抛物线与圆弧竖曲线、Hermite 接缝（曲率三次、纵坡五次、超高七次）及其三维耦合，局部站位投影与边界切线延长；冻结空间点列与可复核的 AAR5／AAR6 空间谱，AAR5／AAR6 横向、竖向、轨距与侧滚不平顺，ERRI low 横／垂向不平顺 |
| 轮轨接触 | 型面按累积弦长重采样、轮轨外形插值、多接触斑几何、EEC 法向力、Kalker 系数、FASTSIM 切向力与逐斑蠕滑率；由目标轮载标定名义钢轨偏移，接触求解器可在装配时替换 |
| 轮胎—路面接触 | 轮胎垂向变形与法向力、纵横向联合滑移、横向力松弛、回正力矩与滚动阻力 |
| 控制与作动 | 全状态轮速导向、纵向巡航控制、转矩整形、模型预测控制、转角与轮端转矩分配。周期控制事件在接受态上原子提交 |
| 时间积分 | CVODE BDF2／BDF5、Radau5、带有界缩步恢复的 Newmark、Zhai；统一强类型配置、目标时刻推进、步内采样与接受态事务 |
| 高效计算 | 各轮轨接触由 OpenMP 并行求值，求解方法与数值条件相同时，结果不随线程数变化；CVODE 稠密差分 Jacobian 按列并行 |
| 集成与展示 | JSON 定义装配、可重定位 CMake 安装、位置无关静态归档、离线依赖源码包。`scene_observation` 采样、`scene_record` 记录与资源、`scene_stream` 编码、`state_stream` UDP 发送。浏览器建模、工程检查、结果曲线与三维回放 |

ORVD 根据当前状态计算各项载荷，由前向动力学求得广义加速度，再通过时间积分更新系统的位形、速度和内变量。计算采用双精度，积分器通过稠密输出给出采样时刻的状态。图中虚线表示可选的控制回路。控制器在事件时刻采样并更新指令，指令在相邻事件之间保持不变。

**轨道车辆的计算流程**

```mermaid
flowchart LR
  T[三维线路与不平顺] --> C[轮轨接触]
  S[当前状态] --> C
  C -->|轮轨力与力矩| D[车辆与悬挂动力学]
  S --> D
  S -.-> U[采样控制与作动]
  U -.->|轮端转矩| D
  D -->|时间积分| N[更新后的状态]
```

线路几何给出车轮所在站位的轨道姿态。结合轮轨型面、不平顺与车轮运动，可以确定各接触斑的位置和受力。线路库覆盖直线、多种半径的圆曲线，以及同时包含平面曲线、超高和竖向剖面的线路。IRW 被动场景覆盖 60–200 km/h 的多个速度等级，可组合 AAR5、AAR6 与 ERRI low 不平顺。

**道路车辆的计算流程**

```mermaid
flowchart LR
  T[轮胎与路面参数] --> C[轮胎—路面接触]
  S[当前状态] --> C
  C -->|轮胎力与力矩| D[车辆与悬挂动力学]
  S --> D
  S -.-> U[采样控制与作动]
  U -.->|转角与轮端转矩| D
  D -->|时间积分| N[更新后的状态]
```

轮胎模型根据车轮相对路面的运动计算轮胎变形与滑移，结合路面摩擦系数求出轮胎力和力矩。横向力作为内变量与车辆运动一同求解，随车轮滚动逐渐趋近稳态值。

**一般机械系统的计算流程**

```mermaid
flowchart LR
  M[刚体、关节、约束与力元] --> K[运动学与载荷计算]
  S[当前状态] --> K
  K --> D[前向动力学与约束力求解]
  D -->|时间积分| N[更新后的状态]
  D --> C[约束反力]
  D -->|逆动力学| R[关节反力与反力矩]
```

刚体通过关节连接成树，弹簧、阻尼器等力元根据两端的相对运动产生载荷。机构有回路时，选取若干处连接切开，使其余部分成为树，再用约束闭合各个切口。约束可以限制两个坐标系的相对位姿、保持两点之间的距离，或规定关节坐标之间的线性关系。约束力与加速度一同求出，每个积分步末再把位置与速度修正到约束上。求关节反力时，将所得的加速度和包括约束力在内的同一组载荷代入逆动力学。

[机构工程](mechanism_library/README.md)收有七个可以直接运行的机构，从双摆到受电弓。约束也可以用在轨道车辆与道路车辆的模型中。

## 整车验证

SIMPACK 承担整车参考。轮轨力按车轮汇总接触斑后，在共同时刻上统计均方根与最大差；GZ18 的共同统计步长为 `0.5 ms`，IRW 为 `10 ms`。组图保留各自原生采样时刻；蓝色实线为 ORVD BDF，橙色虚线为 SIMPACK。IRW 图另以橄榄色点线展示 Radau5 内部参考。

| 车辆 | 机械拓扑 | 对标工况 | 参考求解 |
|---|---|---|---|
| GZ18 | 17 体、四个刚性轮对 | 直线＋AAR6，60 km/h，20 s | SIMPACK 离线积分，最大步长 0.125 ms |
| GZ18 | 17 体、四个刚性轮对 | R300＋AAR5，60 km/h，50 s | SIMPACK 离线积分，最大步长 0.125 ms |
| IRW | 四轴桥、八个独立旋转车轮 | R300＋AAR5，零转矩被动，60 km/h，50 s | SIMPACK 离线积分，最大步长 0.125 ms |
| IRW | 四轴桥、八个独立旋转车轮 | R300＋AAR5，100 Hz 全状态受控，60 km/h，50 s | SIMPACK Realtime FIXBDF，步长 62.5 µs |

### GZ18：刚性轮对车辆

GZ18 的 109 维连续状态覆盖整车、两个构架、四个刚性轮对、悬挂力元和八处轮轨接触。图中展示四个轮对通过直线、入缓和曲线、圆曲线、出缓和曲线及末段直线的横移与摇头响应。

![GZ18 R300 AAR5 50 s 四轮对横移与摇头对比](docs/figures/gz18/gz18_r300_aar5_50s_wheelset_response.png)

<details>
<summary><strong>展开查看 GZ18 直线工况、对标精度总览与全轮三向轮轨力</strong></summary>

**直线＋AAR6**：四个轮对在 AAR6 激励下的横移、摇头幅值和相位由两套求解器共同复现；不平顺退出后，衰减过程也保持同步。

![GZ18 直线 AAR6 20 s 四轮对横移与摇头对比](docs/figures/gz18/gz18_aar6_20s_wheelset_response.png)

**对标精度总览**：表内依次为均方根／最大差；运动学均方根给出四轮对范围。

| 工况 | 横移（µm） | 摇头（µrad） | `N`（kN） | `Tx`（kN） | `Ty`（kN） |
|---|---:|---:|---:|---:|---:|
| 直线＋AAR6 | `0.23–0.27 / 1.38` | `0.09–0.11 / 0.63` | `0.008 / 0.088` | `0.003 / 0.106` | `0.002 / 0.018` |
| R300＋AAR5 | `0.94–2.04 / 13.59` | `0.61–1.44 / 12.56` | `0.094 / 20.148` | `0.018 / 4.041` | `0.023 / 5.045` |

**全轮三向轮轨力**

直线＋AAR6：

![GZ18 直线 AAR6 20 s 全轮三向轮轨力对比](docs/figures/gz18/gz18_aar6_20s_wheel_force_response.png)

R300＋AAR5：

![GZ18 R300 AAR5 50 s 全轮三向轮轨力对比](docs/figures/gz18/gz18_r300_aar5_50s_wheel_force_response.png)

</details>

### IRW：独立旋转车轮车辆

IRW 包含 25 个刚体、169 维连续状态，其中有 14 项串联内力状态。零转矩被动工况为 R300、60 km/h、四通道 AAR5、50 s。BDF5、Radau5 与 SIMPACK 给出的四轮对横移、摇头在幅值和相位上吻合，覆盖曲线进入及退出后的恢复过程。

![IRW R300 AAR5 被动 50 s 四轮对横移与摇头对比](docs/figures/irw/irw_r300_aar5_50s_axlebridge_response.png)

<details>
<summary><strong>展开查看完整对比</strong></summary>

**零转矩被动：轮轨力**

![IRW R300 AAR5 被动 50 s 全轮三向轮轨力对比](docs/figures/irw/irw_r300_aar5_50s_wheel_force_response.png)

**100 Hz 全状态受控**：车辆采用全状态轮速导向与转矩整形。BDF5、Radau5 与 SIMPACK FIXBDF 分别独立闭环，曲线内及末段直线上的横移、摇头响应保持吻合。

![IRW 100 Hz 受控 50 s 四轮对横移与摇头对比](docs/figures/irw/irw_r300_aar5_full_state_controlled_50s_axlebridge_response.png)

![IRW 100 Hz 受控 50 s 全轮三向轮轨力对比](docs/figures/irw/irw_r300_aar5_full_state_controlled_50s_wheel_force_response.png)

**对标精度总览**：表内依次为各工况默认 BDF 与 SIMPACK 在共同 10 ms 时刻上的均方根／最大差。运动学均方根给出四轮对范围，轮轨力均方根合并八轮样本计算；最大差取对应全部通道与时刻。

| 工况 | 横移（mm） | 摇头（mrad） | `N`（kN） | `Tx`（kN） | `Ty`（kN） |
|---|---:|---:|---:|---:|---:|
| 零转矩被动 | `0.0063–0.0111 / 0.0564` | `0.0009–0.0014 / 0.0179` | `0.147 / 7.956` | `0.009 / 0.557` | `0.042 / 2.000` |
| 100 Hz 全状态受控 | `0.010–0.016 / 0.113` | `0.004–0.007 / 0.075` | `0.455 / 48.652` | `0.052 / 3.855` | `0.113 / 12.399` |

</details>

### 验证层级

| 层级 | 验证内容 |
|---|---|
| 解析与物理性质 | 刚体变换、运动学、质量矩阵、逆／前向动力学、轨道几何、接触、控制递推和 CVODE 解析系统 |
| 多体算子参照 | 通过跨进程 Drake 参考程序核对位置、速度、微分运动学、质量矩阵、逆／前向动力学和外力 |
| 机构参照 | 逐个运行机构工程，以独立的计算核对运动，并按各机构的特点核对载荷或反力分量的唯一性 |
| 整车时序参照 | 通过 SIMPACK 核对刚性轮对、独立车轮、被动运行和闭环控制的车辆响应 |

默认测试集合在 Ubuntu 24.04 x86-64（GCC 13；Clang 20＋LLVM libomp）、Windows 10／11 x86-64（MSYS2 UCRT64 GCC；CLANG64 Clang＋LLVM libomp）与 macOS Apple silicon arm64（AppleClang 21＋Homebrew libomp；Homebrew GCC 15）上运行。其中还检查 OpenMP 是否实际使用了多个线程，安装目录搬移之后外部程序能否构建和运行，运行时依赖是否齐全，以及有没有意外引入共享的 Drake 库。

## 计算性能

Linux GCC Release，60 km/h，8 个物理核、8 个 OpenMP 线程，输出周期 0.5 ms；表列两次完整运行均值。GZ18 使用 BDF2，IRW 使用 BDF5。

推进／控制计时包含数值推进，受控运行另计保持量同步与控制计算。完整进程另含模型载入、观测和结果写出。实时系数为仿真时长除以相应墙钟时间。

| 工况 | 仿真时长 | 线程 | 推进／控制 | 推进／控制实时系数 | 完整进程 | 完整进程实时系数 |
|---|---:|---:|---:|---:|---:|---:|
| GZ18 直线＋AAR6 | `20 s` | `8` | `2.161 s` | `9.254×` | `4.811 s` | `4.157×` |
| GZ18 R300＋AAR5 | `16 s` | `8` | `1.803 s` | `8.875×` | `4.071 s` | `3.930×` |
| IRW R300＋AAR5，被动 | `50 s` | `8` | `37.283 s` | `1.341×` | `47.987 s` | `1.042×` |
| IRW R300＋AAR5，100 Hz 受控 | `50 s` | `8` | `33.977 s` | `1.472×` | `44.130 s` | `1.133×` |

硬件、容差与计时范围见 [Linux 计算评价](docs/performance/platform_evaluations/LINUX_X86_64.md)。[macOS 计算评价](docs/performance/platform_evaluations/MACOS_APPLE_SILICON.md)列出 Apple M3 Max 上四个工况的计时、积分工作量和峰值驻留内存。计时定义见[性能说明](docs/performance/README.md)。

## 快速开始

ORVD 依赖 Eigen 3.4.0、fmt 9.1.0、nlohmann/json 3.12.0、OpenMP C++ 运行时和 SUNDIALS 7.7.0。已有依赖前缀时可以直接构建和安装：

```bash
cmake -S . -B build -G Ninja \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH=<dependency-prefix> \
  -DCMAKE_INSTALL_PREFIX=<orvd-prefix> \
  -DBUILD_TESTING=OFF
cmake --build build
cmake --install build
```

外部工程通过标准 CMake 包消费：

```cmake
find_package(OpenRailVehicleDynamics CONFIG REQUIRED)
target_link_libraries(my_vehicle_simulation PRIVATE ORVD::integrators)
```

<details>
<summary><strong>安装包导出的目标</strong></summary>

安装包导出 20 个产品模块目标，使用时添加 `ORVD::` 命名空间。

- **控制与作动** — `control`、`actuation`
- **线路与接触** — `track_geometry`、`track_irregularity`、`wheel_rail_contact`、`tyre_road_contact`
- **动力学与积分** — `multibody_runtime`、`multibody_model`、`multibody_constraints`、`forces`、`system_assembly`、`integrators`
- **工程与仿真** — `configuration`、`equilibrium`、`vehicle_project`、`vehicle_project_editing`、`vehicle_simulation`
- **三维观察** — `scene_observation`（刚体世界状态采样、车轮放置与线路采样）、`scene_record`（场景记录与资源包读写）和 `scene_stream`（可移植 OSTS 编解码）

它们依赖的 vendored 刚体多体树一并安装为位置无关静态归档。

</details>

Linux 另有三个可选组件，默认都不构建：

- **`ORVD::simpack_realtime`** 以机械观测和四轴差动转矩回调驱动本机的 SIMPACK Realtime 模型。默认产品及普通安装消费者不依赖 SIMPACK 或其专有 ABI。完整命令见 [Linux 构建说明](docs/build_and_install/LINUX.md#可选-simpack-realtime-组件)。
- **`ORVD::state_stream`** 把 `scene_stream` 编码的观测以非阻塞 UDP 发送给独立显示器，通过 `-DORVD_BUILD_STATE_STREAM=ON` 构建安装。可移植协议与 Python 接收示例见 [scene_stream](libs/scene_stream/README.md)。
- **CONTACT-rs 轮轨接触求解器**用于非 Hertz 接触计算，由[非 Hertz 接触仿真程序](apps/non_hertzian_contact_simulation/README.md)在求起动状态和推进车辆时使用。构建方法见 [Linux 构建说明](docs/build_and_install/LINUX.md#可选-contact-rs-轮轨接触求解器)。

前两个可以安装，使用时须在 `find_package` 的 `COMPONENTS` 中列出 `simpack_realtime` 或 `state_stream`。CONTACT-rs 求解器与使用它的程序只在构建目录中使用，不随产品安装。

Linux、Windows 与 macOS 的依赖安装、离线构建、测试及消费命令见[分平台构建与安装说明](docs/build_and_install/README.md)；离线源码包的内部结构见[依赖超级构建说明](distribution/dependencies/README.md)。

## 仓库导航

| 类别 | 入口 | 内容 |
|---|---|---|
| 产品库 | [`libs/`](libs/) | 可安装的 C++ 产品模块与公共头 |
| 资产 | [`vehicle_library/`](vehicle_library/)、[`mechanism_library/`](mechanism_library/)、[`track_library/`](track_library/)、[`controller_library/`](controller_library/) | GZ18、IRW 与 VTT 机械模型、起动状态、车轮型面、轮胎参数、作动与参考模型。七个机构工程。线路几何、钢轨型面与轨道不平顺。IRW 全状态导向、巡航控制与转矩整形参数，VTT 直线控制与路径跟踪参数 |
| 应用 | [`apps/`](apps/) | [网页建模](apps/vehicle_modeling_web/README.md)、[场景查看器](apps/scene_viewer_web/README.md)、[虚拟轨道列车的闭环控制](apps/vtt_control/README.md)、[非 Hertz 接触仿真](apps/non_hertzian_contact_simulation/README.md) |
| 工具 | [`tools/`](tools/) | 动力学资格、型面与轮胎参数转换、场景导出、CONTACT-rs 接触求解器、打包、源码边界与 UDP 状态流 |
| 实验 | [`experiments/`](experiments/) | 可复用的实验编排、结果提取与绘图示例 |
| 测试 | [`tests/`](tests/) | 解析、性质、跨实现、安装和平台测试 |
| 第三方与分发 | [`external/`](external/)、[`distribution/`](distribution/) | vendored Drake 多体树子集与 Radau5；离线依赖源码包 |
| 文档 | [`docs/`](docs/) | 构建安装、模型算法、架构决策、工程规则和性能说明 |

## 文档入口

- [分平台构建与安装](docs/build_and_install/README.md)
- [模型与算法](docs/models_and_algorithms/README.md)
- [架构决策](docs/adr/README.md)
- [完整文档索引](docs/README.md)

## 许可

第一方代码以 [Business Source License 1.1](LICENSE) 源码公开。标准条款允许非生产使用；附加使用授权进一步允许非商业的生产使用，包括学术研究、教学与个人评估。商业生产使用需向许可方（wenquantongxin@126.com）另行取得授权。2029-10-19 起，授权作品转为 Apache License 2.0。

vendored Drake 源码遵循其 BSD-3-Clause 与逐文件注明的 Apache-2.0 条款；第三方来源、修改声明和再分发信息见 [`NOTICE`](NOTICE) 与 [vendored 源码说明](external/drake_mbtree/README.md)。
