# vehicle_simulation

本模块组织一次运行：把已装配的系统从初始上下文推进到终止时刻，在输出时钟上回放观测量，写成一个结果目录；并提供独立于工程的结果读取。
安装目标为 `ORVD::vehicle_simulation`，依赖 `ORVD::configuration`、`ORVD::integrators` 与 `ORVD::scene_observation`。

## 接口

| 头文件 | 内容 |
|---|---|
| `vehicle_integration.h` | `VehicleIntegration`：一次积分尝试，连同工作量与耗时的账目 |
| `playback_scene_sampling.h` | 输出时钟与回放帧时钟的合并；回放帧的采样 |
| `passive_contact_observations.h` | 轮轨接触观测的回放 |
| `spring_observations.h` | 两种点对点弹簧的观测 |
| `continuous_state_writer.h` | 连续状态表 |
| `passive_simulation_archive.h` | `PublishPassiveSimulationResult`：写出并发布结果目录；失败记录 |
| `simulation_result_directory.h`、`simulation_failure_archive.h` | 结果目录与失败记录的发布 |
| `simulation_result_metadata.h` | 状态布局与性能账目的序列化 |
| `simulation_result_curves.h` | `SimulationResultCurves`：读已发布的结果 |

## 一次运行

一次运行分三步：

1. **积分推进。** `VehicleIntegration` 借用系统与接受态上下文，按给定配置构造推进器。`Advance` 推进到给定的停靠时刻，即终止时刻或下一个控制事件，返回各采样时刻的状态，每列一个时刻。
2. **观测。** 推进结束后，在另一个上下文里把各采样时刻的状态逐个放回系统，各张表只求自己需要的量：刚体状态只用运动学；轮轨接触、轮胎与两种点对点弹簧各由自己的计划求值；只有铰反力与约束的载荷需要把全部载荷源求值一遍，再做前向与逆动力学，且仅在模型有关节或约束时进行。观测不改动被接受的上下文，也不参与积分。
3. **归档。** 全部文件写进与目标同级的 `<目录名>.partial`，最后一次改名到位。

**积分配置。** `MakeVehicleIntegrationConfiguration` 把[工程设置](../configuration/README.md#仿真设置与采样时钟)转换为[积分器配置](../integrators/README.md#公共调用)。它先按已装配系统的[状态布局](../system_assembly/README.md#连续状态)检查实际用到的参数，再按方法展开。BDF 与 Radau5 的绝对容差覆盖完整的 `[q;v;z]`。Newmark 的内变量修正、残差和参考尺度各自只覆盖 `z`。转换时只传入实际用到的机械尺度组，由积分器按坐标块展开。Newmark 与 Zhai 的步长在这里由纳秒换算为秒。

没有连续状态的系统不做积分：`Advance` 只按采样时刻报告进度，把上下文的时刻置为停靠时刻，返回零行的状态矩阵；方法标识记为 `none`。观测与归档照常进行。

带控制的运行在每个控制事件处停靠。构造推进器时，接受态上下文中已有初始保持输入。之后若事件会话改写了保持输入，调用方应先调用 `Synchronize`，再推进到下一个事件。
回放观测时，调用方给出每个样本所处的保持输入，观测量与当时生效的输入一致。

## 几种时间

| 时钟 | 由谁决定 | 时刻 |
|---|---|---|
| 积分内部步 | BDF 与 Radau5 按误差控制选步，Newmark 与 Zhai 按各自的步长规则推进 | 内步时刻不单独归档 |
| 输出时钟 | 仿真设置的采样周期 | 整数纳秒 $`k\,T_s`$，$`k=0,\dots,N`$ |
| 回放帧时钟 | 仿真设置的回放帧周期 | $`0,T_f,2T_f,\dots`$，外加终止时刻 |
| 控制事件时钟 | 事件会话，见 [`configuration`](../configuration/README.md) | 各会话的事件时刻 |

- **输出时钟是结果的时间基准。** 仿真时长须是采样周期的整数倍。走完全程的运行共 $`N+1`$ 个样本：第 0 个是初始状态，最后一个是终止时刻的被接受状态。样本以纳秒刻度标识；以秒计的时刻由刻度乘出，终止目标与最后一个样本因此是同一个 binary64 值。
- **输出与回放不增加停靠点。** 中间样本由积分器在内部步之间取得；到达停靠时刻时，首尾两列分别等于进入时与被接受的端点状态。
- **回放帧时钟与输出时钟合并采样。** 两者的时刻取并集，每个时刻只采一次状态；重合的时刻用输出时钟的值。帧周期不整除时长时，终止时刻仍有一帧。数据表只含输出时钟上的样本。
- **控制事件是停靠点。** 相邻两个事件之间保持输入取常值，调用方使一次 `Advance` 覆盖一个事件区间。

## 带约束的系统

系统带[约束](../multibody_constraints/README.md)时，[三步](#一次运行)照旧，但有三处不同。

**样本要重新闭合。** 积分器只使内步的端点满足约束，步内读出的状态一般不满足。接受态写回之后，`Advance` 在另一个上下文里逐列闭合它们的位置与速度，内变量保持读出的值；首列与到达停靠时刻的末列本来就是被接受的状态，不作改动。

**反力不一定唯一。** [冗余](../multibody_constraints/README.md#冗余)的约束可以用不止一种方式分担同一组载荷而不改变运动。有约束声明允许冗余时，观测比较不同的分担方式，给每个反力分量标明它是否唯一，见[结果目录](#结果目录)。

**推进可能提前停止。** 积分器会[在奇异位置附近停下](../integrators/README.md#带约束的系统)。到不了停靠时刻，`Advance` 便作为推进失败抛出。能够利用半程结果的调用方改用 `AdvanceAsFarAsConstraintsAllow`：它按上述方法闭合已经取得的样本，然后正常返回，只含已经到达的各采样时刻，不另加停下的端点；`stopped_by_constraints()` 给出原因。两种情形下，接受态都停在最后一个成功内步的端点，继续推进前须先调用 `Synchronize`。
半程的样本怎样处置由调用方决定。运行工程的两个程序，即[工程仿真程序](../../apps/vehicle_modeling_web/README.md#运行与结果)与[非 Hertz 接触仿真程序](../../apps/non_hertzian_contact_simulation/README.md)，采用后一种：在初始时刻之外至少到达一个输出时刻时，以最后到达的输出时刻为终点，照常观测与归档；否则报告失败，不发布结果。

## 结果目录

目录只在全部文件写完之后才出现在目标位置，其中的 `COMPLETE` 写着样本数。数据表是制表符分隔的文本，浮点数按可无损还原的位数写出。

每张表的前三列相同：`sample_index`、`time_nanoseconds`、`time_seconds`。前两列是各表之间的连接键，`time_seconds` 只供核对。

表有两种排法。**宽表**每个样本一行，列名是“对象名.量名”。**长表**按样本与对象分行，对象名在 `element_name` 或 `interface_name` 列；逐接触斑的表另以接触斑序号区分，耦合载荷表另以 `joint_name` 区分。

| 文件 | 排法 | 出现条件 |
|---|---|---|
| `continuous_states.tsv` | 宽表 | 总有 |
| `observations.tsv` | 宽表 | 总有 |
| `contact_patches.tsv` | 长表，每个接触斑一行 | 带轮轨接触 |
| `contact_solver_patches.tsv` | 长表，与 `contact_patches.tsv` 逐行对应 | 接触求解器声明了自有的逐斑量 |
| `joint_reactions.tsv` | 长表，每个关节、坐标系对约束与定距约束各一行 | 模型有关节或约束 |
| `joint_reaction_uniqueness.tsv` | 长表，与 `joint_reactions.tsv` 逐行对应 | 有约束声明允许冗余 |
| `coupling_torques.tsv` | 长表，坐标耦合的每个回转副一行 | 有坐标耦合含回转副 |
| `coupling_forces.tsv` | 长表，坐标耦合的每个移动副一行 | 有坐标耦合含移动副 |
| `tyre_observations.tsv` | 长表，每个轮胎一行 | 带轮胎—路面接触 |
| `point_to_point_linear_spring_dampers.tsv` | 长表，每个元件一行 | 有这种元件 |
| `point_to_point_hysteretic_springs.tsv` | 长表，每个元件一行 | 有这种元件 |
| `metadata.json`、`performance.json` | — | 总有 |

**`continuous_states.tsv`** 是连续状态 `[q;v;z]`，列名为 `q.i`、`v.i`、`z.i`。每一列属于哪个对象、是什么量、单位与表达坐标系，在 `metadata.json` 的坐标布局里。

**`observations.tsv`** 的内容取决于系统：

- 不带轮轨接触时，每个刚体十三列：体原点位置（m）、姿态四元数 `w,x,y,z`（把体系分量变到世界系）、体原点线速度（m/s）与角速度（rad/s），都在世界系表达。
- 带轮轨接触时，依次是各载体、各接口、各代表刚体，其后可以再接上述世界系的刚体列。
  - 载体与代表刚体各三列：体原点的线路站位（m）、在该站位轨型系中的横向位置（m）与摇头角（rad，向右为正）。载体的摇头角取轮轴的朝向。
  - 接口：钢轨型面基准的线路站位（m）、接触斑个数、车轮所受竖向支承力（N）、法向力合计（N）、车轮所受合力在载体轨型系中的三个分量（N），以及主接触斑的序号、法向力和它在自身接触系中的纵向、横向力（N）。载体轨型系是在载体投影站位处求值的轨型系，坐标原点也取在那里；主接触斑是法向力最大的一个。竖向支承力是车轮所受合力沿载体轨型系 $`z`$ 轴分量的相反数：轨型系的 $`z`$ 轴垂直轨面向下，支承力因此以离开轨面向上为正，有超高或纵坡时它不沿世界竖向。

**`contact_patches.tsv`** 每行一个接触斑：法向力，车轮所受纵向、横向力（接触系），接触法向在载体轨型系横截面内的倾角，接触点坐标与车轮所受力（载体轨型系）。接触点是接触求解器给出的作用点；缺省求解器取未变形轨面上的钢轨材料参考点，见[单轮接触模型组装与成对扳手](../../docs/models_and_algorithms/wheel_rail_contact/CONTACT_MODEL_ASSEMBLY_AND_WRENCH.md)第 3 节。接触斑序号是它在当次求值中的位置，不是跨时刻的身份。

**`contact_solver_patches.tsv`** 的行与 `contact_patches.tsv` 一一对应，前几列同样是样本、时刻、接口名与接触斑序号。其后是车轮所受力矩关于接触点、在载体轨型系中的三个分量（N·m），再后是接触求解器自有的逐斑量；列名与单位在 `metadata.json` 的接触观测约定里。缺省求解器没有自有的逐斑量，不产生这张表。

**`joint_reactions.tsv`** 每行是一个连接所传递的扳手：先是各关节，含焊接副，后是各坐标系对约束与定距约束。列出力的三个分量（N）与力矩的三个分量（N·m），都在世界系表达。

- 对关节，它是声明的父端作用于子端的扳手，力矩关于子端关节坐标系的原点；定义见[多体动力学方程](../../docs/models_and_algorithms/multibody_dynamics/MULTIBODY_EQUATIONS_OF_MOTION.md)第 5.4 节。
- 对约束，它是第一端作用于第二端的扳手，力矩关于第二坐标系的原点；定义见[约束反力](../multibody_constraints/README.md#反力)。

**`joint_reaction_uniqueness.tsv`** 对 `joint_reactions.tsv` 每一行的六个分量各给一个标记。在该样本的状态与其余载荷之下，一个分量在数值精度之内不随[分担方式](#带约束的系统)改变时，标为 1，否则标为 0。标为 0 的分量，表中的值只是一种可能，不表示它必须如此，也不表示它为零。

**两张耦合载荷表**给出坐标耦合加在各关节轴上的力矩 `torque_newton_metres`（N·m）与力 `force_newtons`（N），以关节坐标增大的方向为正。每个样本里，一条耦合的每一项占一行；`element_name` 是约束的名称，`joint_name` 是受载的关节，须同时按这两列取值。铰反力已经包含这些载荷，求合力时不可重复相加。`is_unique` 的含义与上表的标记相同。

**`tyre_observations.tsv`** 每行一个轮胎：法向力与纵向力（N）、纵向滑移、侧偏角正切、行进角（rad）、自转角速度（rad/s），在轮胎的前、左、上轴系里，力是路面作用于车轮的力。松弛后的横向力是状态，在 `continuous_states.tsv` 里。定义见[轮胎—路面接触：Pacejka 相似模型](../../docs/models_and_algorithms/tyre_road_contact/TYRE_ROAD_CONTACT_PACEJKA_SIMILARITY.md)。

**两张弹簧表**每行一个元件：长度（m）、长度变化率（m/s）、弹簧力、阻尼力或迟滞力、合力（N）。轴力以拉伸为正，见[力元连接运动学与空间扳手](../../docs/models_and_algorithms/force_elements/FORCE_ELEMENT_KINEMATICS_AND_WRENCHES.md)第 3.4 节。

**`metadata.json`** 说明这次运行与各表的读法：车辆名与机械定义标识、载荷工况、重力、输入路径、终止时刻与采样周期、积分方法及其参数、坐标布局、连续状态与各观测量的约定。`completed` 表示归档完整。另有两种情形多出一些内容：

- 带轮轨接触时，有型面与接触策略的标识、各接口的名义钢轨偏移、接触点的定义、线路定义区间、载体首次越出定义区间的样本，以及各接口最长的连续无接触样本数。
- 工程仿真因约束而提前停止时，有 `stopped_by_constraints`：`reason` 是原因，`accepted_time_seconds` 是最后被接受的时刻。终止时刻此时是最后一个样本的时刻，可以早于它；`completed` 不表示到达了原定的终止时刻。

**`performance.json`** 是数值账目：积分器的各项计数、后端构造、推进与同步的耗时、观测与写文件的耗时。没有连续状态时，积分工作量标为不需要。积分配置要求时，`numerical_timings` 下另有轮轨接触与差分雅可比矩阵各列的计时，各字段及其出现条件见[性能文档](../../docs/performance/README.md#计时定义)。

**接触求解的细节。** 回放还可以向接触求解器索取求解细节。调用方用 `ContactDetailRequest` 给出若干样本序号和一个接收函数；回放到这些样本时，要求求解器留下各接口这次求解的细节，并在该样本的各表汇集时逐接口交给接收函数。细节的内容与用途由求解器自己定义，本模块不读取，也不为它写表；接收函数另写入结果目录的文件由提供它的一方说明。

**缺失值。** 数据表没有空单元。某个时刻不存在的接触斑在 `contact_patches.tsv` 里没有行；接口没有接触斑时，接触斑个数与各项合力为 0，这是真实的零；主接触斑的序号为 −1，其法向力与纵向、横向力的 0 只是占位，须凭序号识别。JSON 里不可得的量为 `null`。

**失败记录。** 推进失败时不产生结果目录，而在它旁边留下 `<目录名>.failure_result.json`：失败的阶段（构造、推进或同步）、请求的终止与停靠时刻、最后被接受的时刻、数值失败的分类与后端代码、原始消息、已做的积分工作量与耗时，以及这次运行的配置。

## 读曲线

`SimulationResultCurves` 只凭结果目录读取，不需要原来的工程。它列出目录里的表和每张表的通道；通道带对象、量、单位、表达坐标系，接触斑的通道另带序号，耦合载荷的通道另带受载关节的名称 `joint_name`。
它读 `observations.tsv`、`continuous_states.tsv`、`contact_patches.tsv`、`joint_reactions.tsv` 及其唯一性标记、两张耦合载荷表、`tyre_observations.tsv` 与两张弹簧表。`contact_solver_patches.tsv` 和调用方另写入目录的文件不在其列，按各自的列约定直接读取。

- **窗口。** `ReadWindow` 读一段时间内的若干通道，两端都含，并给出绘图区的像素宽度。窗口内的样本不多于像素数时原样返回；更多时按像素列压缩，每一列保留该列内的最小值与最大值，各段另保留首末两点。返回的点都是记录过的样本，时刻不作改动。
- **分段。** 曲线在样本不连续处断开成段，例如某个接触斑中途消失又出现。极值按段统计，不跨段。
- **游标。** `ReadSample` 取不晚于给定时刻的最近一个输出样本；时刻早于第一个样本时不返回时刻。该时刻没有记录的通道留空，例如不存在的接触斑。
- **反力的唯一性。** 反力与耦合载荷的通道带有标记 `non_unique_at_some_sample`：整个结果中至少有一个输出样本把该量标为不唯一，与所取的窗口无关。某一时刻是否唯一，要查当时的标记。

## 失败行为

- 结果目录的目标已存在时，`SimulationResultDirectory` 抛 `std::invalid_argument`；`.partial` 目录建不出来时抛 `std::runtime_error`。未发布的目录在对象析构时被清除。
- 写文件失败时，流的异常照原样传出，结果不发布。
- 构造、推进或同步失败时，`VehicleIntegration` 先把失败交给调用方给出的记录函数，再把原异常抛出；被接受的上下文停在最后一次写回的端点。因约束而提前停止时，`Advance` 也是如此；`AdvanceAsFarAsConstraintsAllow` 正常返回，不留失败记录。
- 样本的闭合在接受态写回之后进行，它若失败，按推进失败记录并抛出，接受态却已前进，不会退回。重试之前应读取接受态的实际时刻。
- 随库提供的记录函数写不出失败记录时，只在标准错误上报告，不掩盖原来的失败；调用方自备的记录函数须自己处理其中的异常。
- 读结果时，打不开的 `metadata.json` 或数据表抛 `std::runtime_error`；窗口的时刻颠倒或像素宽度为零、表中有读不成数的单元，抛 `std::invalid_argument`。

公共头位于 `include/orvd/vehicle_simulation/`，实现位于 `src/`。
