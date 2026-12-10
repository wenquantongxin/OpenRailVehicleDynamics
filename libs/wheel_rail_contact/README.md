# wheel_rail_contact

本模块是一个车轮对一根钢轨的接触模型：由车轮相对钢轨的位姿与运动，求出每个接触斑的形状、法向力、蠕滑率、切向力，以及作用于车轮的扳手。
它只依赖 Eigen，线路、多体模型、力元与积分器都不在它的视野之内。安装目标为 `ORVD::wheel_rail_contact`。

多体状态怎样变成本模块的输入、接触结果怎样写回车轮刚体，属于 [`forces`](../forces/README.md) 的轮轨接触力计划。

## 接口

| 头文件 | 内容 | 理论 |
|---|---|---|
| `profile_points.h` | `ProfilePoints`：作者给出的型面点列；`SideResolvedProfile`：按侧镜像并升序排列后的点列 | [型面点列与插值](../../docs/models_and_algorithms/wheel_rail_contact/PROFILES_AND_INTERPOLANTS.md) |
| `natural_cubic_spline.h`、`monotone_cubic_interpolant.h` | 自然三次样条与保形三次 Hermite 插值 | 同上 |
| `profile_arc_length.h`、`wheel_profile_preprocessing.h` | 型面弧长；车轮型面的等弧长重采样与轮廓 | 同上 |
| `rail_gauge_datum.h` | 由轨距、量测深度与轨底坡求钢轨基准：`ComputeRailGaugeDatum`、`LayRailProfile` | 同上 |
| `wheel_rail_pose.h`、`roll_yaw_pitch.h` | 位姿归约为四个标量：`BuildContactPoseScalars`；钢轨截面在某站位的安放；X-Z-Y 姿态解析 | [轮轨位姿归约与不平顺输入](../../docs/models_and_algorithms/wheel_rail_contact/WHEEL_RAIL_POSE_REDUCTION.md) |
| `track_irregularity_field.h` | `TrackIrregularityField`：横向、竖向、轨距与滚转四个通道随站位的场 | 同上 |
| `contact_geometry.h` | `ContactGeometrySolver`：接触斑的位置、穿透、宽度、长度、接触角与曲率 | [接触几何](../../docs/models_and_algorithms/wheel_rail_contact/CONTACT_GEOMETRY.md) |
| `normal_contact_force.h` | `NormalContactLaw`：法向力与接触椭圆半轴 | [法向接触力](../../docs/models_and_algorithms/wheel_rail_contact/NORMAL_CONTACT_FORCE.md) |
| `contact_creepage.h` | 接触坐标系、蠕滑率与法向接近速度 | [蠕滑率与接触坐标系](../../docs/models_and_algorithms/wheel_rail_contact/CREEPAGE_AND_CONTACT_FRAME.md) |
| `kalker_coefficient_table.h` | `KalkerCoefficientTable`：线性蠕滑系数 | [Kalker 线性蠕滑系数](../../docs/models_and_algorithms/wheel_rail_contact/KALKER_COEFFICIENTS.md) |
| `tangential_contact_force.h` | `TangentialContactSolver` 与随滑动速度下降的摩擦律 | [切向接触力：FASTSIM 条带推进](../../docs/models_and_algorithms/wheel_rail_contact/TANGENTIAL_CONTACT_FASTSIM.md) |
| `contact_wrench.h`、`wheel_rail_contact_model.h` | 扳手的换点与换基；`WheelRailContactModel`：整个单轮接触模型 | [单轮接触模型组装与成对扳手](../../docs/models_and_algorithms/wheel_rail_contact/CONTACT_MODEL_ASSEMBLY_AND_WRENCH.md) |
| `wheel_rail_contact_runtime_personality.h` | `WheelRailContactRuntimePersonality`：一种车辆的左右两个模型与固定几何量 | [轮轨接触力计划的运动学装配](../../docs/models_and_algorithms/wheel_rail_contact/CONTACT_FORCE_PLAN_KINEMATICS.md) |

## 一次求值

`WheelRailContactModel::Evaluate` 接收五样输入，前四样彼此不能互推：

- 归约后的位姿：配对滚转、配对摇头、横向偏移与竖向抬升四个标量；
- 钢轨型面系在轨型系中的位置与姿态，不平顺对钢轨的移动与转动经由它进入；
- 车轮型面基准的刚体运动：位置、不含自转的姿态、原点速度与含自转的角速度；
- 沿线路的前进速率与车轮自身的转动速率；
- 滚转不平顺的转角：它加到钢轨的表面斜角上，确定蠕滑率、接近速度与力所在的接触系。钢轨型面系须已含这一滚转。

输出是 `WheelRailContactResult`：至多 16 个接触斑，各带一条成对扳手与各阶段的中间结果。扳手关于车轮表面的受力点取矩，在轨型系表达；在同一受力点、同一轨型系中，钢轨对车轮的扳手与车轮对钢轨的扳手等大反向。
结果另报告几何上找到的接触斑数，以及因量不到三维纵向长度而沿用解析值的次数。

钢轨在本模型里没有状态与惯量，它在接触处的材料点静止；相对速度就是车轮材料点的速度。

## 所有权

- **型面点列**由 `ProfilePoints` 持有；各插值对象持有自己的节点与数值，构造后不可变。
- **`WheelRailContactModel`** 持有几何求解器、法向力律、蠕滑系数表与切向求解器，构造后不可变。同一个模型可以为任意多个上下文求值。
- **`WheelRailContactWorkspace`** 是一次求值所需的缓冲，由调用方持有，每个上下文一份，不在线程之间共用。`PrepareWorkspace` 把它一次定好尺寸，此后求值不再分配内存。工作区还缓存上一次的接触几何：四个位姿标量逐位相同且模型相同时复用。
- **`WheelRailContactRuntimePersonality`** 持有左右两个模型、两侧的固定几何量与钢轨纵向原点约定，不可复制，不可移动。
- **`TrackIrregularityField`** 持有各通道的样条。每个通道有自己的站位网格，首末节点是它的作用区间，区间之外数值与斜率都为零。轨距与滚转两个通道可以不给，此时恒为零。

## 失败行为

- **构造时的输入**抛 `std::invalid_argument`，消息指明是哪一项：点列的长度、有限性与横坐标的单调性，型面的角色，材料常数，网格分辨率，Poisson 比的范围，几何量的有限性与名义滚动半径为正。
- **钢轨安放**的拒绝是 `RailGaugeError`，带出有问题的是型面、轨距、量测深度还是轨底坡。
- **自然样条**的三对角方程奇异时抛 `std::runtime_error`。
- **求值时**，位姿归约、蠕滑率与扳手的换算不抛异常，也不分配内存。蠕滑系数表被设为越界即拒绝时，接触椭圆的半轴比落在表外抛 `std::out_of_range`；缺省的设置改用细长椭圆的渐近式继续。
- **容量上限**：接触岛与接触斑的个数各有固定上限，病态位姿下结果被截断，不会无界分配。几何求解只在实现自身破坏了工作区界限时抛 `std::logic_error`。

公共头位于 `include/orvd/wheel_rail_contact/`，实现位于 `src/`。
