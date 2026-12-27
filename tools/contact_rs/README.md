# contact_rs

把 CONTACT-rs 接成轮轨接触求解器的可选组件。CONTACT-rs 是 Kalker 的 CONTACT 的 Rust 实现，本组件经它的 C 接口调用。默认不构建，不安装。

它实现 [`wheel_rail_contact`](../../libs/wheel_rail_contact/README.md#接触求解器) 的 `WheelRailContactSolver` 接口，可与缺省求解器互换。本文只说明怎样接入和设置；接触理论与数值方法见 [CONTACT-rs 的文档](https://github.com/wenquantongxin/CONTACT-rs/tree/main/docs)。

## 构建

构建时设置 `-DORVD_BUILD_CONTACT_RS=ON`，并以 `-DORVD_CONTACT_RS_ROOT=<目录>` 指出 CONTACT-rs 的安装根目录，见[构建说明](../../docs/build_and_install/LINUX.md#可选-contact-rs-轮轨接触求解器)。
同一开关另构建[非 Hertz 接触仿真程序](../../apps/non_hertzian_contact_simulation/README.md)及其测试。

## 接口

| 头文件 | 内容 |
|---|---|
| `contact_rs_solver.h` | 设置 `ContactRsSettings` 及其读取 `ReadContactRsSettings`；建立求解器的 `MakeContactRsSolver`；求解记录 `ContactRsRecord` 及建立它的 `MakeContactRsRecord` |
| `contact_rs_field_tables.h` | `ContactRsFieldTables`：把接触斑上的压力与面力分布写成结果表 |

## 求解器

`MakeContactRsSolver` 由 `ContactRsSettings`、车辆的接触设置和线路横断面的钢轨型面建立求解器；其中车轮型面、名义滚动半径、材料与摩擦律的参数与缺省求解器取自同一处。

与缺省求解器的差别：

- 摩擦系数缺省为常数，取静摩擦系数，也可以按设置随每个接触斑的滑动速度下降，见[摩擦律](#摩擦律)；法向力没有阻尼。
- 每个接触斑的力矩关于该斑的参考点给出，可以不为零。
- 有效滚动半径取车轮沿钢轨滚动时钢轨对车轴的力矩为零的半径，按静摩擦系数求；车轮与钢轨不接触时取名义滚动半径。

## 设置

`ReadContactRsSettings` 读取一个 JSON 对象，它只能有下表的成员。除表中注明可以省略的成员外，其余都要给出。

| 成员 | 含义 |
|---|---|
| `longitudinal_step_meters`、`lateral_step_meters` | 接触斑网格沿钢轨与横过钢轨的步长（m） |
| `tolerance` | 法向与切向迭代的相对容差 |
| `inner_iteration_limit` | 法向迭代与切向内层迭代的步数上限 |
| `outer_iteration_limit` | 切向问题外层迭代的轮数上限 |
| `element_limit` | 一个接触斑的网格单元数达到它时，CONTACT-rs 把多于 10 格的方向的步长加倍；不小于 100 时起作用 |
| `grid_capacity` | 一个工作区保留的网格算子种数，为零时保留一种 |
| `normal_solution_capacity` | 全部工作区合用的已收敛法向解个数，为零时不保留 |
| `solves_loads_on_cuda` | 载荷是否在 CUDA 设备上求解；可以省略，省略时为否 |
| `friction_law` | 摩擦系数的取法，`"constant"` 或 `"patch_exponential"`，见[摩擦律](#摩擦律)；可以省略，省略时为 `"constant"` |
| `recorded_calls` | 把哪些求解的输入记进 CONTACT-rs 的[求解记录](https://github.com/wenquantongxin/CONTACT-rs/blob/main/docs/extensions/SOLVE_RECORDS.md)，供 CONTACT-rs 单独重放：`"none"`，`"advance"`（推进期间的每次求解调用，连同它的工作量），或 `"field_samples"`（留下分布的各车轮，只记输入）；可以省略，省略时为 `"none"` |

两项容量只省计算，不改变结果。

## 两种求解方式

**在 CPU 上**（缺省）。一次调用处理一个车轮，各次调用可以并行。

**在 CUDA 设备上**（`solves_loads_on_cuda` 为真）。全部待求车轮的法向与切向问题成批交给设备；设备不接的问题在 CPU 上求解，设备上切向迭代走不下去的问题也交回 CPU。供有限差分使用的工作区仍在 CPU 上求解。两种方式的载荷不保证逐位相同。需使用支持 CUDA 的 CONTACT-rs 库。

## 摩擦律

**常数**（`friction_law` 为 `"constant"`，缺省）。取车辆接触设置中的静摩擦系数。

**随滑动速度下降**（`"patch_exponential"`）。CONTACT-rs 对每个接触斑按其滑动速度取一个摩擦系数，斑内各单元共用。指数公式与缺省求解器的[斑级摩擦律](../../docs/models_and_algorithms/wheel_rail_contact/TANGENTIAL_CONTACT_FASTSIM.md#33-随滑动速度下降的摩擦系数)相同，式中的 $`\mu_0`$、$`A`$、$`B`$ 取车辆接触设置 `FrictionLaw` 的 `static_coefficient`、`limiting_fraction` 与 `decay_per_meter_per_second`；`FrictionLaw` 的参考速度下限属于缺省求解器，不交给 CONTACT-rs。
滑动速度的定义和摩擦系数的下限见 CONTACT-rs 的[由型面标记求解一侧车轮](https://github.com/wenquantongxin/CONTACT-rs/blob/main/docs/extensions/WHEEL_RAIL_MARKERS.md#整斑下降摩擦律)。两个求解器各自确定接触斑和滑动速度，参数相同而摩擦系数不必相同。

有效滚动半径总按静摩擦系数求：轮轨位姿和钢轨偏移相同时，两种摩擦律给出的半径相同。摩擦系数随滑动速度下降时，车轮按这个半径转动，钢轨对车轴的力矩可以不为零。

## 观测量与分布

回放时，求解器随每个承载的接触斑给出自有的观测量，写在[结果目录](../../libs/vehicle_simulation/README.md#结果目录)的 `contact_solver_patches.tsv`。
要求留下求解细节时，`ContactRsFieldTables` 另写出各承载斑网格上的法向压力、切向面力与黏滑状态：`contact_rs_patch_field_grids.tsv` 每斑一行，`contact_rs_patch_fields.tsv` 每个接触单元一行。

## 失败行为

设置文件读不出或内容不合要求时，`ReadContactRsSettings` 抛异常并指明位置。CONTACT-rs 拒绝输入、给不出 CUDA 设备、求解不收敛或求不出有效滚动半径时，抛 `std::runtime_error` 并带原因。
