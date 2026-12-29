# configuration

本模块把人写的配置读成类型化的 C++ 值，并把这些值装配成可推进的系统、初始上下文与控制事件会话。
JSON 只存在于实现内部，公共接口不暴露解析器类型。安装目标为 `ORVD::configuration`。

## 职责

- **加载。** 线路、轨道横断面、不平顺、型面、车辆定义、轮轨接触记录、起动状态、仿真设置，以及控制器与执行器参数。
- **机械装配。** 由机械定义建立多体模型、约束、各载荷计划、系统实例与编译计划。
- **初始状态。** 把具名初始量写成完整的 `[q;v;z]` 与配套参数，交出初始上下文。
- **控制事件会话。** 把控制器、执行器与已装配的系统绑定成按事件提交的事务。

初始量是给定量：本模块不求平衡，不解预载，也不做时间推进。带约束的系统，初始的位置与速度还须满足约束，见[带约束的系统的起动](#带约束的系统的起动)。

## 加载

加载器从调用方给出的路径读取文件，不搜索其他目录，也不替换环境变量。车辆定义引用的轮胎参数文件以声明文件所在目录为基准，加载时一并读入。

读取 JSON 时，加载器拒绝重复键、未知键、缺失的必填键和类型错误。读入 `double` 的数须为有限值，其中整数须能用 binary64 精确表示。其他取值条件按记录类型检查。

返回的记录独立于原始文档，调用方可以在装配前修改。装配时按传入的记录解析对象引用，检查记录之间的一致性。

| 对象 | 入口 | 结果 |
|---|---|---|
| 线路 | `LoadTrackGeometryRecordFromJsonFile`、`BuildTrackGeometry`、`LoadTrackGeometryFromJsonFile` | `TrackGeometryRecord`、`TrackGeometry` |
| 轨道横断面 | `LoadTrackCrossSectionFromJsonFile` | `TrackCrossSection` |
| 轨道不平顺 | `LoadTrackIrregularityFieldFromDataRoot`、`ImportDelimitedTrackIrregularity`、`ResolveTrackIrregularityField` | `TrackIrregularityField`、`ResolvedTrackIrregularityField` |
| 型面 | `LoadProfilePointsFromJsonFile`、`WriteProfilePointsToJsonFile` | `ProfilePoints` |
| 车辆定义 | `LoadVehicleDefinitionFromJsonFile` | `VehicleDefinition` |
| [轮胎参数](../tyre_road_contact/README.md#参数) | `LoadFe253ParametersFromJsonFile` | `Fe253Parameters` |
| 轮轨接触记录 | `LoadVehicleContactRecordFromJsonFile` | `VehicleContactRecord` |
| 起动状态 | `LoadResolvedStartupStateFromJsonFile` | `ResolvedStartupState` |
| 仿真设置 | `ReadSimulationSettings` | `SimulationSettings` |

线路记录形成不可变的 `TrackGeometry`，曲率、超高与纵坡各由常值段和过渡段描述。
不平顺可以取自库中已存储的空间场、导入的数据包，或由完整的 PSD 规格与显式随机种子生成；`ResolveTrackIrregularityField` 对各种来源返回同一种空间场，生成的场另带生成元数据。

## 机械装配

`VehicleDefinition` 是机械定义的值记录：刚体、固定坐标系、输入转角坐标系、回转副、Ball-RPY 球铰、移动副、焊接副、约束、各族力元、主动转矩力偶与轮胎—路面接触。
它陈述有什么、在哪里，不含状态。坐标系名 `world` 留给世界；关节的父端与力元的两端可以接在世界上。输入转角坐标系的父系须是一个刚体的体坐标系或世界系。

从机械定义到可以推进的初始上下文，有两条路线：

- **一次完成。** `AssembleMechanicalSystem` 装配一份 `MechanicalAssemblyInput`，结果含系统与它的初始上下文。输入由若干 `MechanicalAssemblyBlock` 组成，每个是一个子系统实例，带自己的机械定义、可选的接触声明与初始量；`connections` 收纳伸入下级实例的力元与约束；重力、可选的线路与接触设置由整份输入共用。记录与端点使用完整的对象地址，求解器及其输出使用 `SolverObjectName` 给出的点分名，根对象没有实例前缀。
- **分两步。** `AssembleVehicleSystem` 装配一份机械定义，附带的轮轨接触声明只作拓扑检查，不建立轮轨接触力计划；`AssembleResolvedInitialContext` 再把一份起动状态放到给定的线路上，写出初始上下文。起动状态里没有移动副、轮胎横向力与迟滞弹簧名义力，写出时也不处理约束；带其中任何一种的系统走前一条路线。

另有两个入口供尚未完成的输入使用：`AssembleMechanicalDeclaration` 只检查机械与接触声明，不放置刚体，也不读接触资产；`PlaceMechanicalInitialState` 只把已给出的初始坐标放到世界中，不要求初始量齐全。

`AssembledVehicleSystem` 按依赖顺序持有多体模型、力元计划、可选的轮轨接触力计划、主动转矩力偶计划、轮胎—路面接触力计划、可选的约束、系统实例与编译计划，并按相反顺序释放。
它不可复制，不可移动，必须比由它创建的每个运行上下文、每个持有这种上下文的初始化结果和每个推进它的积分器存活得久。
机械定义在装配时读取一次，此后对定义的修改不影响已装配的系统；系统另保留各实例的名称集合，供起动状态核对。

轮轨接触声明由 `BuildVehicleContactTopology` 对照机械定义检查：每个载体是一个不同的自由体，左右各带一个接口；刚性轮对的接口作用于载体自身，独立车轮的接口指名连接载体与车轮的回转副。
`AssembleGz18WheelRailContact` 与 `AssembleIrwWheelRailContact` 从显式数据根装配两种已安装的接触配置，各自持有接触求解器与左右两侧的固定几何量。
接触求解器在装配时选定：`MechanicalContactSettings::solver` 给出一个 `WheelRailContactSolver` 时用它，不给时由型面、预处理设置与接触计算设置建立 `EecFastsimSolver`。

### 力元的声明

[力元](../forces/README.md#车辆力元)写在机械定义的数组 `force_elements` 里。这个键是必填的，没有力元时为空数组。每条记录以 `kind` 指明力元的种类，并给出元件的名称 `name`、参考端坐标系的名称 `reference_frame_name` 与对端坐标系的名称 `opposite_frame_name`。其余的键随种类而定：

| 力元 | `kind` | 其余的键 |
|---|---|---|
| 三向平动弹簧—阻尼 | `translational_spring_damper` | `stiffness_newtons_per_meter`、`damping_newton_seconds_per_meter` |
| 侧滚弹簧—阻尼力偶 | `roll_spring_damper_couple` | `stiffness_newton_meters_per_radian`、`damping_newton_meter_seconds_per_radian` |
| 串联弹簧—黏性阻尼 | `series_spring_viscous_damper` | `axis`、`series_stiffness_newtons_per_meter`、`series_damping_newton_seconds_per_meter` |
| 点对点串联弹簧—双斜率阻尼 | `point_to_point_series_spring_bilinear_damper` | `series_stiffness_newtons_per_meter`、`damping_below_knee_newton_seconds_per_meter`、`knee_force_newtons`、`damping_above_knee_newton_seconds_per_meter` |
| 点对点线性弹簧—阻尼 | `point_to_point_linear_spring_damper` | `nominal_length_meters`、`stiffness_newtons_per_meter`、`damping_newton_seconds_per_meter` |
| 点对点迟滞弹簧 | `point_to_point_hysteretic_spring` | `nominal_length_meters`、`stiffness_newtons_per_meter`、`hysteresis_ratio`、`hysteresis_transition_speed_meters_per_second` |
| 奇对称饱和分段线性阻尼 | `saturated_piecewise_linear_damper` | `axis`、`curve` |
| 参考坐标系线性衬套 | `reference_frame_linear_bushing` | `translational_stiffness_newtons_per_meter`、`translational_damping_newton_seconds_per_meter`、`rotational_damping_newton_meter_seconds_per_radian` |

- `axis` 是力的作用轴，取 `longitudinal`、`lateral` 或 `vertical`，依次指参考端坐标系的 x、y、z 轴。
- 三向平动弹簧—阻尼与参考坐标系线性衬套的刚度和阻尼按参考端坐标系的三个轴给出，各写成含 `x`、`y`、`z` 三个键的对象。
- `curve` 是力随相对速度变化的曲线，由若干点组成，每点给出相对速度 `relative_velocity_meters_per_second` 与力 `force_newtons`。曲线只给出非负速度的一侧，负速度的一侧由奇对称得到。

声明须满足下列条件：

- 名称不为空，不与同一份机械定义中的其他力元相同。
- 两端引用的坐标系存在，并且不是同一个坐标系。
- 参数为有限的数。两种串联力元的各参数、点对点力元的名义长度与迟滞弹簧的过渡速度为正；其余的刚度与阻尼非负；迟滞比不小于 0，不大于 1。两种串联力元的刚度与各阻尼系数之比，以及双斜率阻尼器的拐点速度，也须有限。
- 曲线至少有两点，第一点的速度与力都为零，速度严格递增，力非负。

作用轴是否合法、参数是否满足上述取值条件，在装配时检查。尚未填完的[车辆工程](../vehicle_project/README.md)因此也可以读入、编辑和保存，只须符合[加载](#加载)时对文件的要求；未选定的作用轴写成空字符串。

各种力元可以混排，读入、编辑与写出都保持数组中的次序；装配后按种类排列，见[参数与排列次序](../forces/README.md#参数与排列次序)。名义力以及串联力元内力的初值属于[初始状态](#初始状态)，不写在这个数组里。

### 约束的声明

[约束](../multibody_constraints/README.md#三种约束)写在机械定义的数组 `constraints` 里。这个键是必填的，没有约束时为空数组。每条记录以 `kind` 指明种类，各种类都有名称 `name` 与布尔值 `may_be_redundant`，其余的键随种类而定：

| 约束 | `kind` | 记录 | 其余的键 |
|---|---|---|---|
| 坐标系对约束 | `frame_pair` | `VehicleFramePairConstraintDefinition` | `first_frame_name`、`second_frame_name`、`origins_held_along`、`held_rotation` |
| 定距约束 | `distance` | `VehicleDistanceConstraintDefinition` | `first_frame_name`、`second_frame_name`、`distance_meters` |
| 坐标耦合 | `coordinate_coupling` | `VehicleCoordinateCouplingDefinition` | `terms`、`constant` |

- `origins_held_along` 是由 `x`、`y`、`z` 组成的数组，指第一坐标系的轴，每个轴至多出现一次；保持转动时可以为空。
- `held_rotation` 取 `nothing`、`first_x_perpendicular_to_second_y`、`z_axes_parallel` 或 `everything`。
- 坐标耦合使各项系数与关节坐标之积的和等于 `constant`；`terms` 的每一项有 `joint_name` 与 `coefficient`。各项之积须有相同的量纲，并与 `constant` 一致；转角以 rad 计，位移以 m 计。记录不带单位，量纲是否一致由声明的一方保证。

声明须满足下列条件：

- 名称不为空，不与同一层的关节或其他约束相同。
- 坐标系对约束与定距约束的两端属于两个不同的刚体，或其中一端属于世界。
- 坐标系对约束至少保持一个方向；距离是有限的正数。
- 坐标耦合只引用回转副与移动副，每个关节至多一次；系数与常数是有限的数，系数不全为零。
- 系统里没有输入转角坐标系：约束方程不显含时间，而输入转角可以移动约束的端点。

同一份机械定义里，三种约束共用数组中的次序。装配时先依次取各子系统实例内部的约束，再取 `connections` 中伸入下级实例的约束；方程与乘子按这个次序排列，[运行结果](../vehicle_simulation/README.md#结果目录)的各张表保持其中相应各项的先后。

## 初始状态

初始量的物理含义与换算见[起动状态装配](../../docs/models_and_algorithms/multibody_dynamics/STARTUP_STATE_ASSEMBLY.md)；线路坐标见[线路几何与轨道坐标系](../../docs/models_and_algorithms/track_geometry/TRACK_GEOMETRY_AND_FRAMES.md)第 3.8 节。

| 初始量 | 记录 |
|---|---|
| 自由体，世界坐标 | `WorldBodyInitialState` |
| 自由体，线路坐标 | `FreeBodyStartupState` |
| 回转副、Ball-RPY 球铰、移动副 | `RevoluteJointStartupState`、`BallRpyJointStartupState`、`PrismaticJointInitialState` |
| 串联元件内力 | `SeriesSpringViscousDamperForceState`、`PointToPointSeriesSpringBilinearDamperForceState` |
| 轮胎横向力 | `TyreLateralForceInitialState` |
| 三向平动元件名义力 | `TranslationalSpringDamperNominalForce` |
| 点对点迟滞弹簧名义力 | `PointToPointHystereticSpringNominalForce` |
| 轮对目标轮载 | `WheelPairTargetSupportForces` |

上述两条路线各有自己的来源与结果：

- `AssembleMechanicalSystem` 按块读取上表的初始量。自由体可以逐个采用世界坐标或线路坐标，线路坐标要求输入带线路。结果 `AssembledMechanicalSystem` 含系统、借用该系统的初始上下文、线路坐标刚体的站位，以及各轮对的站位与目标轮载。
- `AssembleResolvedInitialContext` 读一份 `ResolvedStartupState`。这份记录以线路坐标给出全部自由体，并声明它所对应的车辆、轮轨对象、载荷工况与重力。线路由调用方给出；系统已有轮轨接触力计划时，用该计划所持的线路，不必另给。结果 `ResolvedInitialContext` 持有上下文和只读的配套事实。

写入的步骤相同。`MechanicalInitialState::MakeInitialRuntimeContext` 把位姿、关节坐标与内变量按名称写入 `[q;v;z]`，名义力写入上下文参数。系统带有轮轨接触力计划时，`CalibrateNominalRailOffsets` 再在初始状态上移动每个轮轨接口的钢轨，使该车轮承受它的目标轮载。接口的目标取其载体所属轮对在该侧的目标轮载，它随装配结果保留。

装配遵守以下规则：

- 装配在新建的上下文中进行，全部成功之后才交给调用方；失败不留下写了一半的上下文。
- 名称恰好覆盖：每个状态分量有且只有一个初始量，名义力与三向平动元件、点对点迟滞弹簧一一对应。目标轮载在 `MechanicalAssemblyInput` 中与轮轨载体一一对应，在 `ResolvedStartupState` 中与机械定义列出的轮对站位参考刚体一一对应。
- 标定名义钢轨偏移时，目标轮载须能在 ±2 mm 之内承受，否则装配抛 `std::runtime_error` 并指明接口。
- 轮轨载体的刚体采用线路坐标，初始纵向速度为正；目标轮载严格为正。
- 站位须有限，可以落在线路定义区间之外的切线延长上。
- `AssembleResolvedInitialContext` 依次检查记录自身的不变量、标识与重力、名称与线路；重力按相等比较。
- 初始上下文先于 `SystemContinuousStateAdvancer` 建立，推进器在构造时复制状态与上下文参数。

### 带约束的系统的起动

带[约束](../multibody_constraints/README.md)的系统从满足约束的状态开始运动，给定的初始量却往往与约束差少许。`AssembleMechanicalSystem` 因此在标定名义钢轨偏移之前多作两步：先闭合给定的位置，再在闭合的位置上使给定的速度与约束相容。
这两步只补上填写时的舍入：位置的误差与改动不超过 $`10^{-4}`$ m 或 rad，速度的改动不超过 $`10^{-3}`$ m/s 或 rad/s，依据见[约束的起动](../multibody_constraints/README.md#起动)。差得更多时拒绝装配，而不替调用方决定改动哪一部分。

需要更大的改动时，例如只给准了机构的一部分，由 `CloseStartOnConstraints` 明确地做。`HeldAtStart` 按完整的对象地址列出保持的自由体与可动关节，它们仍受上述限度约束；其余全部跟随，移动到满足约束为止。尺寸、质量与力元都不改变。结果 `ClosedStart` 中的 `input` 是一份新的输入，初始记录里已写入求得的位置与速度。

读这些结果时注意：

- 给定的速度指记录里的数值连同它所用的参考系。刚体的姿态在闭合时若有改变，随体表达的速度也随之转动。
- 装配结果中的 `start_on_constraints` 对位置与速度各记下修正之前误差最大的方程，以及改动最大的坐标。各刚体与轮对的站位仍是给定的值，闭合若移动了刚体，由位姿重新投影得到的站位会与它略有不同。
- `ClosedStart` 中的 `changes` 逐条给出每个自由体与关节改动了多少，供调用方核对。改动以记录所用的参考系计：标量带正负号，向量取差的模，自由体的姿态取转过的角度，球铰取三个角坐标之差组成的向量的模。

### 单独提供的各步

`AssembleMechanicalSystem` 的各步也单独提供，供平衡与起动状态的求解在装配与初态之间插入自己的计算：

- `AssembleMechanicalModel` 装配输入声明的全部内容而不放置刚体，不读速率、名义力与轮载；
- `RecordInitialState` 把一个上下文所持的位置、速度与内力写回输入的初始记录，`RecordInitialMotion` 只写回速度与内力；
- `RequireNominalForces` 检查名义力，`ResolveWheelPairPlacements` 取出各轮对的站位与目标轮载。

## 仿真设置与采样时钟

`SimulationSettings` 以整数纳秒给出仿真时长、采样周期与回放帧周期。随附的 `IntegrationParameters` 指定积分方法及一次推进允许的最大内步数。

| 参数记录 | 方法 | 需要给出的量 |
|---|---|---|
| `OdeIntegrationParameters` | BDF2、BDF5、Radau5 | 一个相对容差，广义位置、广义速度及各类内变量的绝对容差 |
| `NewmarkIntegrationParameters` | Newmark | 名义步长、Newton 迭代上限、机械坐标与内变量的尺度 |
| `ZhaiIntegrationParameters` | Zhai | 步长 |

绝对容差和尺度按**状态族**给出，而不逐个分量给出；文件里可以逐项省略，系统确定之后，实际出现的族必须全部给出。

- **机械坐标。** BDF 与 Radau5 对全部广义位置使用一个绝对容差，对全部广义速度使用另一个。Newmark 分平动、角度和四元数三族，每族用 `CoordinateNewtonParameters` 记录[四项尺度](../integrators/README.md#newmark-的尺度)。
- **内变量。** 串联内力与轮胎横向力虽然都以 N 计，仍分别指定绝对容差或尺度。每组 `ForceNewtonParameters` 包含修正量、残差与参考量级（`correction`、`residual`、`reference`）。

| 内变量 | BDF 与 Radau5 的绝对容差 | Newmark 的尺度组 |
|---|---|---|
| 串联内力 | `series_force_absolute_tolerance_newtons` | `newton.scales.series_force` |
| 轮胎横向力 | `tyre_lateral_force_absolute_tolerance_newtons` | `newton.scales.tyre_lateral_force` |

Newmark 的 `newton.scales` 对象总要写出，未填任何尺度时写作 `{}`。已填的数值原样保留，包括零。

**检查**因此分两次。系统尚未确定时，`RequireValidIntegrationParameters` 只检查方法本身的要求。系统确定之后，`DescribeIntegrationStates` 按族统计机械坐标块数和内变量分量数，返回 `IntegrationStateFamilies`；`RequireValidIntegrationForStates` 据此要求实际用到的绝对容差或尺度全部给出，且均为有限正数。例如，用 Newmark 推进单个自由刚体时需要平动和四元数尺度，加入回转副后还需要角度尺度。
统计可以取自已装配的系统，也可以取自机械声明，后者逐层累加各子系统的结果，供编辑时使用。`RequireValidSimulationSettings` 还检查采样时钟、回放帧周期，以及 Newmark 和 Zhai 按给定步长走完整段时长所需的最少步数是否超过上限。

装配后的[积分配置转换](../vehicle_simulation/README.md#一次运行)将这些参数分配给各状态分量。`EncodeIntegrationMethodReport` 只报告实际使用的容差或尺度。

`SimulationSampleClock` 是输出与终点推进共用的整数时钟。样本以纳秒刻度标识，浮点采样时刻由刻度乘出，不由周期累加。终点目标与最后一个样本因此是同一个 binary64 值。

## 控制

加载入口把参数文件读成不可变的控制器或执行器：

| 对象 | 入口 |
|---|---|
| 车轮转矩调理器 | `LoadWheelDriveTorqueCommandConditionerFromJsonFile` |
| IRW 全状态轮速导向控制器 | `LoadIrwFullStateWheelSpeedGuidanceControllerFromJsonFile` |
| IRW 纵向巡航控制器 | `LoadIrwLongitudinalCruiseControllerFromJsonFile` |
| VTT 直线控制器 | `LoadVttStraightLineControllerFromJsonFile` |
| VTT EA MPC 控制器与车轮执行器限值 | `LoadVttEaMpcFromJsonFile` |

VTT 的两个参数文件同时给出绑定：观测坐标系、六个转角通道与十二个转矩通道的名称，EA MPC 另含十二个轮胎。

事件会话把控制器绑定到一个已装配的系统：

| 会话 | 事件 | 写入的保持输入 |
|---|---|---|
| `IrwFullStateControlEventSession` | 100 Hz；起始另有一次初始化 | 八个车轮转矩 |
| `IrwLongitudinalCruiseEventSession` | 100 Hz；起始另有一次初始化 | 八个车轮转矩 |
| `VttStraightLineEventSession` | 100 Hz | 六个转角与十二个转矩 |
| `VttEaMpcEventSession` | 200 Hz 执行，偶数次事件取新的控制决策 | 六个转角与十二个转矩 |

发布保持输入时，四个会话遵守同一个顺序：

1. 接受态的时刻等于下一个事件时刻时，更新调用读取该上下文，计算指令，并把保持输入与控制记忆一并提交。
2. 提交之后推进被挂起，直到调用方在积分后端完成构造或同步后调用 `ConfirmBackendSynchronized`。
3. `RequireReadyToAdvance` 在推进前确认这一点。

会话持有控制器与执行器的记忆；保持输入只属于被接受的 `SystemRuntimeContext`。已装配的系统必须比会话存活得久，传入的上下文只需在该次调用期间有效，并属于同一个系统。
`IrwFullStateControlObservationBinding` 是 IRW 全状态会话读取车轴刚体与车轮速率的唯一绑定。

两种 IRW 会话在零时刻的调用顺序不同：

- `IrwFullStateControlEventSession`：`ApplyInitializationUpdate` 只推进控制器与调理器两份记忆，不发布转矩，也不等待同步。随后在同一时刻调用第 0 次 `ApplyPeriodicUpdate`，由它发布转矩，之后才调用 `ConfirmBackendSynchronized`；在两次更新之间确认同步会被拒绝。
- `IrwLongitudinalCruiseEventSession`：`ApplyInitializationUpdate` 即发布转矩并等待同步，第一次周期更新在 10 ms。

## 失败行为

- 文件打不开或读不出时抛 `std::runtime_error`。
- `SimulationSampleClock` 按索引取采样时刻，索引越界时抛 `std::out_of_range`。
- 事件会话拒绝时刻不等于事件时刻的更新，也拒绝相位不符的调用：IRW 会话一律抛 `std::invalid_argument`，VTT 会话对相位不符抛 `std::logic_error`。
- 装配初始状态时，目标轮载不能在名义钢轨偏移的限度之内承受，抛 `std::runtime_error`。
- 装配带约束的系统时，给定的起动与约束相差超过舍入，抛 `StartOffConstraints`，它派生自 `std::invalid_argument`；起动位置上的方程不能可靠地判定或求解，也抛 `std::invalid_argument`。此后的数值失败，例如约束力求不出，抛 `ConstraintFailure` 或其基类 `std::runtime_error`。
- 本模块其余的拒绝都是 `std::invalid_argument`，诊断指出 JSON 路径或记录名称，适用时带出违规的数值。`SimulationSettingsError` 另带字段名；`SampleClockError` 指出是终止时刻还是采样周期。

公共头位于 `include/orvd/configuration/`，实现位于 `src/`。
