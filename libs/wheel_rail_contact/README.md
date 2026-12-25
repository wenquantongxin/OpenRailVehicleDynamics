# wheel_rail_contact

本模块是一个车轮对一根钢轨的接触模型：由车轮相对钢轨的位姿与运动，求出每个接触斑的形状、法向力、蠕滑率、切向力，以及作用于车轮的扳手。它同时定义接触求解器接口 `WheelRailContactSolver`，并把这个模型作为接口的缺省实现 `EecFastsimSolver` 提供。
它只依赖 Eigen，线路、多体模型、力元与积分器都不在它的视野之内。安装目标为 `ORVD::wheel_rail_contact`。

多体状态怎样变成本模块的输入、接触结果怎样写回车轮刚体，属于 [`forces`](../forces/README.md) 的轮轨接触力计划。

## 接口

| 头文件 | 内容 | 理论 |
|---|---|---|
| `profile_points.h` | `ProfilePoints`：作者给出的型面点列；`SideResolvedProfile`：按侧镜像并升序排列后的点列 | [型面点列与插值](../../docs/models_and_algorithms/wheel_rail_contact/PROFILES_AND_INTERPOLANTS.md) |
| `natural_cubic_spline.h`、`monotone_cubic_interpolant.h` | 自然三次样条与保形三次 Hermite 插值 | 同上 |
| `profile_arc_length.h`、`wheel_profile_preprocessing.h` | 型面弧长；车轮与钢轨型面按累积弦长的重采样与控制节点 | 同上 |
| `rail_gauge_datum.h` | 由轨距、量测深度与轨底坡求钢轨基准：`ComputeRailGaugeDatum`、`LayRailProfile` | 同上 |
| `wheel_rail_pose.h`、`roll_yaw_pitch.h` | 位姿归约为四个标量：`BuildContactPoseScalars`；钢轨截面在某站位的安放；X-Z-Y 姿态解析 | [轮轨位姿归约与不平顺输入](../../docs/models_and_algorithms/wheel_rail_contact/WHEEL_RAIL_POSE_REDUCTION.md) |
| `track_irregularity_field.h` | `TrackIrregularityField`：横向、竖向、轨距与侧滚四个通道随站位的场 | 同上 |
| `contact_geometry.h` | `ContactGeometrySolver`：接触斑的位置、穿透、重叠面积、宽度、纵向弦长、坡角、曲率与钢轨材料参考点 | [接触几何](../../docs/models_and_algorithms/wheel_rail_contact/CONTACT_GEOMETRY.md) |
| `normal_contact_force.h` | `NormalContactLaw`：法向力与接触椭圆半轴 | [法向接触力](../../docs/models_and_algorithms/wheel_rail_contact/NORMAL_CONTACT_FORCE.md) |
| `contact_creepage.h` | 接触坐标系、蠕滑率与法向接近速度 | [蠕滑率与接触坐标系](../../docs/models_and_algorithms/wheel_rail_contact/CREEPAGE_AND_CONTACT_FRAME.md) |
| `kalker_coefficient_table.h` | `KalkerCoefficientTable`：线性蠕滑系数 | [Kalker 线性蠕滑系数](../../docs/models_and_algorithms/wheel_rail_contact/KALKER_COEFFICIENTS.md) |
| `tangential_contact_force.h` | `TangentialContactSolver` 与随滑动速度下降的摩擦律 | [切向接触力：FASTSIM 条带推进](../../docs/models_and_algorithms/wheel_rail_contact/TANGENTIAL_CONTACT_FASTSIM.md) |
| `contact_wrench.h`、`wheel_rail_contact_model.h` | 扳手的换点与换基；`WheelRailContactModel`：整个单轮接触模型 | [单轮接触模型组装与成对扳手](../../docs/models_and_algorithms/wheel_rail_contact/CONTACT_MODEL_ASSEMBLY_AND_WRENCH.md) |
| `wheel_rail_contact_solver.h`、`eec_fastsim_solver.h` | `WheelRailContactSolver`：接触求解器接口及其输入、逐斑载荷与观测量；`EecFastsimSolver`：本模块的模型作为求解器 | 同上，第 7 节 |
| `wheel_rail_contact_runtime_personality.h` | `WheelRailContactRuntimePersonality`：一种车辆的接触求解器与两侧固定几何量 | [轮轨接触力计划的运动学装配](../../docs/models_and_algorithms/wheel_rail_contact/CONTACT_FORCE_PLAN_KINEMATICS.md) |

## 一次求值

`WheelRailContactModel::Evaluate` 接收一个 `WheelRailContactInput`，其三部分彼此不能互推：

- 归约后的位姿：位姿滚转、位姿摇头、横向偏移与竖向抬升四个标量；
- 钢轨型面系在轨型系中的位置与姿态，线路在截面站位的姿态、不平顺对钢轨的移动与转动以及轨底坡都经由它进入；
- 车轮型面基准的刚体运动，包括位置、不含自转的姿态、原点速度与含自转的角速度，以及计算蠕滑参考速度所需的两种速率。载体的带符号站位速率沿线路的水平投影度量。蠕滑参考转速对刚性轮对取轮对相对轨型系的 X-Z-Y 俯仰率，对独立车轮取自转关节速率的相反数。

输出是 `WheelRailContactResult`：至多 16 个承载的接触斑，各带一条成对扳手与各阶段的中间结果。扳手关于未变形轨面上的钢轨材料参考点取矩，在轨型系表达；相对速度也在这一点上形成。在同一点、同一轨型系中，钢轨对车轮的扳手与车轮对钢轨的扳手等大反向。
结果另报告几何上找到的接触斑数；它大于承载斑数时，有的斑几何上接触而不承载。

钢轨在本模型里没有状态与惯量，它在接触处的材料点静止；相对速度就是车轮材料点的速度。

## 接触求解器

`WheelRailContactSolver` 是提问一侧面对的接口。提问的一侧把每个车轮和它的钢轨放到轨型系中，说明车轮的运动，写成 `WheelRailContactInput`；求解器写回承载的接触斑和每个斑对车轮的载荷 `WheelContactLoad`。位姿怎样由多体状态得到、载荷怎样到达车轮刚体，是提问一侧的事，对任何求解器相同。

求解器不可变，线程共享它而各带工作区，一个工作区同时只供一次调用使用。接口约定：

- **一次调用取几个车轮。** `TakesAllWheelsAtOnce` 为真时，一次调用取得全部待求车轮；否则一次一个车轮，各次调用可以并行。
- **求解。** `Evaluate` 求解一组车轮。同一输入给出逐位相同的载荷，与同组的其他车轮无关，也与用的是同一种方法的哪个工作区无关。
- **供有限差分使用的方法。** 求解器可以另有一种方法，专供对载荷取有限差分时使用：`UsesDistinctFiniteDifferenceMethod` 声明有没有，`CreateFiniteDifferenceWorkspace` 给出它的工作区，`TakesAllWheelsAtOnceForFiniteDifferences` 给出这种工作区里一次调用取几个车轮。两种方法的载荷不必逐位相同，所以在差分工作区里取的差分，两端都在差分工作区里求解。缺省没有另一种方法，三项都与求载荷时相同。
- **观测量。** `PatchObservationColumns` 列出回放时随每个斑给出的自有观测量的名称与单位，缺省没有。`EvaluateAndObserve` 的载荷与 `Evaluate` 相同，另填写每个车轮的观测量；调用方要求时，求解器还可以留下这次求解的细节 `WheelContactDetail`，内容只有求解器自己的工具读取。
- **有效滚动半径。** `CalcEffectiveRollingRadius` 给出一个位姿下确定车轮起动转速所用的半径。

`EecFastsimSolver` 把本模块的模型作为求解器：一次调用处理一个车轮，没有另一种差分方法，也没有自有观测量；恰有一个承载斑时有效滚动半径取钢轨材料参考点到车轴的距离，否则取名义滚动半径。其他求解器在本模块之外实现同一接口。

## 所有权

- **型面点列**由 `ProfilePoints` 持有；各插值对象持有自己的节点与数值，构造后不可变。
- **`WheelRailContactModel`** 持有几何求解器、法向力律、蠕滑系数表与切向求解器，构造后不可变。同一个模型可以为任意多个上下文求值。
- **`WheelRailContactWorkspace`** 是一次求值所需的缓冲，由调用方持有，每个上下文一份，不在线程之间共用。`PrepareWorkspace` 把它一次定好尺寸，此后求值不再分配内存。工作区还缓存上一次的接触几何：四个位姿标量逐位相同且模型相同时复用。
- **`EecFastsimSolver`** 持有同一对型面的左右两个模型，构造后不可变；它的工作区由 `CreateWorkspace` 一次定好尺寸。
- **`WheelRailContactRuntimePersonality`** 与其他持有者共享一个接触求解器，另持有两侧的固定几何量与钢轨纵向原点约定，不可复制，不可移动。
- **`TrackIrregularityField`** 持有各通道的样条。每个通道有自己的站位网格，首末节点是它的作用区间，区间之外数值与斜率都为零。轨距与侧滚两个通道可以不给，此时恒为零。

## 失败行为

- **构造时的输入**抛 `std::invalid_argument`，消息指明是哪一项：点列的长度、有限性与横坐标的单调性，型面的角色，材料常数，网格分辨率，Poisson 比的范围，几何量的有限性与名义滚动半径为正。
- **钢轨安放**的拒绝是 `RailGaugeError`，带出有问题的是型面、轨距、量测深度还是轨底坡；轨头在轨顶以下达不到量测深度的型面没有轨距面，按量测深度一项拒绝。
- **型面重采样**的步长给不出可用的段数时抛 `std::invalid_argument`。
- **自然样条**的三对角方程奇异时抛 `std::runtime_error`。
- **求值时**，位姿归约、蠕滑率与扳手的换算不抛异常，也不分配内存。蠕滑系数表被设为越界即拒绝时，接触椭圆的半轴比落在表外抛 `std::out_of_range`；缺省的设置改用细长椭圆的渐近式继续。
- **容量上限**：每个位姿至多 16 个接触斑，超出时按横坐标次序保留前 16 个，不会无界分配。

公共头位于 `include/orvd/wheel_rail_contact/`，实现位于 `src/`。
