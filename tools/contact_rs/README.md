# contact_rs

把 CONTACT-rs 接成一个轮轨接触求解器的可选组件，供 ORVD 自己的研究入口使用。CONTACT-rs 是 Kalker 的 CONTACT 的 Rust 实现，本组件经它的 C 接口调用。
默认不构建；不安装、不导出，没有产品目标链接它。

它实现 [`wheel_rail_contact`](../../libs/wheel_rail_contact/README.md#接触求解器) 的 `WheelRailContactSolver` 接口，与缺省求解器处在同一位置：车辆力计划形成同样的接触输入，以同样的方式把载荷传到车轮刚体。
本文只说明怎样接入和设置。接触理论、多个车轮的成批求解与 CUDA 设备上的数值方法属于 CONTACT-rs，见[它的文档](https://github.com/wenquantongxin/CONTACT-rs/tree/main/docs)。

## 构建

构建时设置 `-DORVD_BUILD_CONTACT_RS=ON`，并以 `-DORVD_CONTACT_RS_ROOT=<目录>` 指出 CONTACT-rs 的安装根目录，见[构建说明](../../docs/build_and_install/LINUX.md#可选-contact-rs-轮轨接触求解器)。
同一开关另构建[非 Hertz 接触仿真程序](../../apps/non_hertzian_contact_simulation/README.md)和 `tests/contact_rs/` 下的测试。

## 接口

| 头文件 | 内容 |
|---|---|
| `contact_rs_solver.h` | `ContactRsSettings` 与 `ReadContactRsSettings`：CONTACT-rs 自己的设置；`MakeContactRsSolver`：建立求解器；`ContactRsFields`：求解器应要求留下的压力与面力分布 |
| `contact_rs_field_tables.h` | `ContactRsFieldTables`：把这些分布写成结果目录里的两张表 |

## 求解器

`MakeContactRsSolver` 由三样输入建立求解器：

- `ContactRsSettings`：CONTACT-rs 自己的设置；
- 车辆的接触设置：车轮型面、名义滚动半径、材料与静摩擦系数，与缺省求解器取自同一处；
- 线路的横断面：钢轨型面。

接触输入中，钢轨型面系的位置和姿态、车轴上轮型面基准的位置和不含自转的姿态、这个基准点的速度、车轮含自转的角速度，原样交给 CONTACT-rs，作为它的钢轨型面标记、车轮型面标记和车轮的运动；归约后的位姿标量、前进速率与车轮转动速率不用。
CONTACT-rs 对每个承载的接触斑交回参考点、钢轨对车轮的力与关于参考点的力矩、接触系和蠕滑率。法向力与纵向、横向力取这个力在接触系中的分量，接触系 $z$ 轴指向钢轨内部，法向力以压为正。

与缺省求解器的差别：

- 摩擦系数为常数，取静摩擦系数；法向力没有阻尼。
- 每个接触斑的扳手关于该斑力与力矩的参考点给出，力矩可以不为零。
- 有效滚动半径取车轮沿钢轨滚动时钢轨对车轴的力矩为零的半径：让车轮沿钢轨平动并绕车轴转动，两者分担同一个速度，用 Illinois 修正的试位法求力矩过零时的分担比例，比例的分辨率为 $10^{-9}$。车轮与钢轨不接触时取名义滚动半径。

## 设置

`ReadContactRsSettings` 从一个 JSON 对象读取设置。对象只能有下表的成员，除最后一项外都要给出。

| 成员 | 含义 |
|---|---|
| `longitudinal_step_meters`、`lateral_step_meters` | 接触斑网格沿钢轨与横过钢轨的步长（m） |
| `tolerance` | 法向与切向迭代的相对容差 |
| `inner_iteration_limit` | 法向迭代的步数上限，也是切向问题每一轮内层迭代的步数上限 |
| `outer_iteration_limit` | 切向问题外层迭代的轮数上限 |
| `element_limit` | 一个接触斑的网格单元数达到它时，CONTACT-rs 把多于 10 格的方向的步长加倍；不小于 100 时起作用 |
| `grid_capacity` | 一个 CONTACT-rs 工作区保留多少种网格的算子：最近用过的这么多种，为零时保留一种 |
| `normal_solution_capacity` | 全部工作区合用的已收敛法向解的个数：最近用过的这么多个，为零时不保留 |
| `solves_loads_on_cuda` | 载荷是否在 CUDA 设备上求解；可以省略，省略时为否 |

保留的网格算子与法向解只省计算，不改变结果：一个接触斑的法向问题与保留的某一个逐位相同时沿用它的法向解，切向问题总是重新求解。

## 两种求解方式

**在主机上**（缺省）。一次调用处理一个车轮，各次调用可以并行；每个调用有自己的工作区，各工作区合用法向解。有限差分与求载荷用同一种方法。同一输入在任何工作区给出逐位相同的载荷。

**在 CUDA 设备上**（`solves_loads_on_cuda` 为真）。一次调用取得全部待求的车轮，各接触斑的法向与切向问题成批交给设备；设备不接的问题仍在主机上求解，设备上切向迭代走不下去的问题也交回主机：沿用该斑已有的法向压力和接触集，用 SteadyGS 从零面力求解切向问题。供有限差分使用的工作区照旧在主机上逐轮求解，用的是不带设备时的方法。
两种方式的数值方法不同，载荷相近而不逐位相同，差别的大小见 CONTACT-rs 的验收记录；在差分工作区里取的差分两端都由主机求解，这由[求解器接口](../../libs/wheel_rail_contact/README.md#接触求解器)的约定保证。
这种方式要求 CONTACT-rs 的安装带 CUDA 设备。带设备的工作区由建立它的线程使用和销毁，其间该线程当前的 CUDA 设备与上下文保持不变。

## 观测量与分布

回放时，求解器随每个承载的接触斑给出七个自有的量。它们由进行回放的一方写出，在[结果目录](../../libs/vehicle_simulation/README.md#结果目录)里是 `contact_solver_patches.tsv` 的各列：

| 列 | 含义 |
|---|---|
| `grid_step_longitudinal_meters`、`grid_step_lateral_meters` | 这个斑求解时实际所用的网格步长（m） |
| `peak_normal_pressure_pascals` | 法向压力的峰值（Pa） |
| `pressure_region_count` | 承压区的个数：压力为正的单元按边或角相邻连成的块数 |
| `contact_element_count` | 接触单元的个数 |
| `slip_element_count` | 其中滑动的单元个数 |
| `spin_creepage_per_meter` | 自旋蠕滑率（1/m） |

三种计数互不相同：一个车轮可以有几个接触斑，一个接触斑可以有几个承压区，一个承压区由若干单元组成。

回放还可以要求留下求解细节，这时求解器为每个车轮留下 `ContactRsFields`：各承载斑在其求解网格上的法向压力、钢轨对车轮的纵向与横向切向面力、每个单元处于接触区外、黏着还是滑动，以及网格的单元数、首个单元中心、步长和接触系各轴的方向。
接触系原点在该斑的接触点，$x$ 沿钢轨，$z$ 指向钢轨内部。单元 $(i_x,i_y)$ 的下标是 $i_x+n_x i_y$，中心距首个单元中心 $i_x$、$i_y$ 个步长。钢轨在一个单元上对车轮的作用是（纵向面力，横向面力，$-$法向压力）乘单元面积。

`ContactRsFieldTables` 把这些分布写成结果目录里的两张表。两张表都以 `sample_index`、`interface_name`、`patch_ordinal` 指明接触斑，与 `contact_patches.tsv` 相同；浮点数按可无损还原的位数写出。

| 文件 | 每行 | 其余各列 |
|---|---|---|
| `contact_rs_patch_field_grids.tsv` | 一个承载的接触斑 | 纵向与横向的单元数，首个单元中心的纵向与横向坐标（m），纵向与横向步长（m），接触系 $x$、$y$、$z$ 轴在载体轨型系中的分量 |
| `contact_rs_patch_fields.tsv` | 一个接触单元 | 单元的纵向与横向序号，单元中心的纵向与横向坐标（m），法向压力（Pa），钢轨对车轮的纵向与横向切向面力（Pa），状态 `adhesion` 或 `slip` |

接触区外的单元不写入第二张表。

## 所有权

- **求解器**持有 CONTACT-rs 的模型和各工作区合用的法向解，构造后不可变，可由线程共享。
- **工作区**持有 CONTACT-rs 的工作区，按调用的需要建立：在主机上一个，在设备上一次调用的每个车轮一个；带设备的工作区另持有设备。
- **求解细节**由要求它的一方持有，求解器不保留。

## 失败行为

- `ReadContactRsSettings` 读不出文件时抛 `std::runtime_error`；内容不是合法的 JSON，或成员缺少、多余、类型不符时抛 `std::invalid_argument`，消息指明位置。
- CONTACT-rs 拒绝型面或设置时，`MakeContactRsSolver` 抛 `std::runtime_error`，带 CONTACT-rs 给出的原因。
- 要在设备上求解而 CONTACT-rs 给不出设备时，建立工作区抛 `std::runtime_error`：安装不带 CUDA 设备，或本机没有可用的设备。
- 求值时，搜索或求解失败、迭代在达到容差之前停在上限、一个车轮的承载接触斑多于 16 个，抛 `std::runtime_error`。
- 求有效滚动半径时，钢轨对车轴的力矩在只平动与只转动之间不变号，抛 `std::runtime_error`。
- 两张表写不出来时，流的异常照原样传出。

公共头位于 `include/orvd/contact_rs/`。
