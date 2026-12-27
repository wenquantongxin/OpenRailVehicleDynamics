# system_assembly

本模块将多体模型与它的载荷计划组装为连续动力学系统，并在给定的状态上求这个系统的右端、广义力平衡与铰反力。
载荷计划有四种：车辆力元、轮轨接触、主动转矩力偶和轮胎—路面接触。系统另可带一组[约束](../multibody_constraints/README.md)。

## 组成

| 对象 | 作用 |
|---|---|
| `SystemAssemblyDescription` | 装配描述。借用已最终化的多体模型、各载荷计划与约束，由它们的维数确定体扳手与内变量的布局 |
| `SystemInstance` | 照描述固定下来的系统。提供状态区间、组件索引和具名力元的查询，签发运行上下文并读写其中的数据 |
| `SystemRuntimeContext` | 运行上下文。持有一份时间、多体状态、内变量、参数与求值暂存 |
| `CompiledSystemPlan` | 编译计划。由系统固定各载荷计划的求值次序，在给定的上下文上完成各项求值 |

各载荷计划与约束都是可选的，参与装配的须属于同一个模型。名称在装配时解析，求值时使用固定索引。
同一系统的各上下文互不影响：公开的接受态和积分器的试算状态各用自己的上下文。

## 连续状态

连续状态按 `[q;v;z]` 排列：$`q`$ 是 $`n_q`$ 个广义位置，$`v`$ 是 $`n_v`$ 个广义速度，$`z`$ 是载荷计划的内变量。$`z`$ 先放两类串联元件的内力，后放各轮胎的横向力，每个元件或轮胎占一个分量，单位为 N。

读取状态与写入导数使用同一份 `SystemInternalStateLayout`。查询区间时须区分两种起点：

- `internal_state_layout()` 给出的区间从 $`z`$ 的首分量算起，同样适用于 $`\dot z`$。
- `SystemInstance` 的 `series_spring_damper_force_state_range()` 和 `tyre_lateral_force_state_range()` 给出完整连续状态中的区间，起点已加上 $`n_q+n_v`$。

## 上下文参数

除状态之外，求值还要用到几组参数。它们存在上下文里，不参与积分。

- **名义力与关节阻尼。** 名义力有两族：三向平动元件的三分量名义力，与点对点迟滞弹簧的标量名义力，各由 `SetNominalForce` 的一个重载写入。
- **保持输入。** 有两组：输入转角坐标系的转角与主动转矩力偶的转矩，新建的上下文里全部为零。`SetHeldInputs` 在事件边界整组替换给出的那一组，转角同时更新对应坐标系的姿态；任何一项不合格时两组都保持原值。
- **名义钢轨偏移。** 带轮轨接触的系统，每个接口的钢轨可以相对名义位置移动少许，使车轮在给定的状态下恰好承受目标轮载。新建的上下文里全部为零。`SetNominalRailOffsets` 整组写入；`CalibrateNominalRailOffsets` 在上下文当前的状态上，由各接口的目标竖向支承力求出偏移并写入。两者都按接触计划的接口顺序。理论见[轮轨接触力计划的运动学装配](../../docs/models_and_algorithms/wheel_rail_contact/CONTACT_FORCE_PLAN_KINEMATICS.md)第 8 节。

## 写入与接受

写入连续状态前检查尺寸、有限性和四元数。

一次推进中，积分器在试算上下文中更新状态。到达目标，或因约束提前停止时，才把所到达的时间与连续状态写回公开的上下文；失败时不写回。带轮轨接触时，上下文还持有各接触载体在线路上的投影站位：它标识投影所在的局部分支，随每个成功的内步更新，与状态一并写回。规则见[积分器的说明](../integrators/README.md#接受态与同步)；调用方在两次推进之间改写公开的状态或参数，也须按那里的规则同步。

`SystemInstance::CopyContextLocalData` 把上下文参数复制给同一系统的另一个上下文。时间、连续状态与投影站位不在复制之列。

## 求值

### 右端

`CompiledSystemPlan::CalcStateTimeDerivatives` 让每个载荷计划求值一次，按车辆力元、轮轨接触、主动转矩力偶、轮胎—路面接触的固定切片写入体扳手，再调用多体前向动力学求出 `vdot`，与内变量导数组成 `[qdot;vdot;zdot]`。车辆力元计划与轮胎—路面接触计划同时写出内变量导数中属于自己的一块。
求值使用上下文已有的工作区，不改变状态；调用方不能在求值时另加外力。理论见[多体动力学方程](../../docs/models_and_algorithms/multibody_dynamics/MULTIBODY_EQUATIONS_OF_MOTION.md)第 7 节。

### 广义力平衡与稳态内变量

这两项求值供平衡与起动状态的求解使用。

`CalcGeneralizedForceBalance` 对给定的广义加速度给出所需的广义力，以及各载荷计划施加的广义力。从前者减去后者得到余量，即保持这一加速度还缺的广义力；在静止状态上取零加速度，余量就是静不平衡。
`CalcSteadyInternalStates` 在上下文的位姿与速度下，求使内变量导数为零的串联内力与轮胎横向力。

### 铰反力

`CalcJointReactions` 在上下文的状态与载荷下，求全部已声明关节的反力，含焊接副，按关节登记顺序返回。
每个 `JointReaction` 是父端作用于子端的扳手：力与力矩在世界系表达，力矩关于子端关节坐标系的原点。定义与求法见[多体动力学方程](../../docs/models_and_algorithms/multibody_dynamics/MULTIBODY_EQUATIONS_OF_MOTION.md)第 5.4 节。

### 轮轨接触观测

`SystemInstance::CalcWheelRailContactObservations` 在上下文的状态、投影站位与名义钢轨偏移下求一次轮轨接触，给出每个接口的观测量；随后在同一状态上求力时直接沿用这些载荷。
调用方要求时，接触求解器自有的逐斑量与求解细节随观测量一并给出，约定见 [`forces`](../forces/README.md#轮轨接触)。

## 带约束的系统

[约束](../multibody_constraints/README.md)不是载荷计划：约束力由其余全部载荷与当前的运动决定，所以在它们之后求出。它也不增加连续状态的分量：乘子随时由状态与载荷求出，不参与积分。上述各项求值因此只多一步：

- **右端。** 由全部载荷求出 `vdot` 之后，再加上约束对它的改变。
- **广义力平衡。** 约束的广义力 $`J^{\mathsf T}\lambda`$ 单独列为一项，从所需的广义力中一并减去；$`J`$ 是约束的雅可比矩阵，$`\lambda`$ 是乘子。它由当前状态与实际载荷决定，与给定的加速度无关。余量为零只说明力已平衡，不说明位置与速度满足约束。
- **铰反力。** 先求出乘子，再把约束的载荷同其余载荷合在一起求反力。乘子留在上下文的约束工作区，随后可以由它求约束反力与耦合载荷。调用方也可以给出一组乘子，此时直接采用而不求解，工作区里的乘子保持原值。

求值之外，积分器还要使状态留在约束上。判断一步是否可信，要同[起动基准](../multibody_constraints/README.md#起动)比较，即起动位置上的独立方程数、各方程的尺度与独立性的强弱。编译计划为此提供三个函数，都作用于调用方给出的上下文：

- `RequireIndependentConstraints` 在已经闭合的起动状态上定下起动基准；运动不能从那里开始时抛 `std::invalid_argument`。
- `CorrectStepEnd` 把从给定的步首状态走一步所到达的状态[带回约束上](../multibody_constraints/README.md#步末的闭合)，并检查这一步；不能带回或没有通过检查时抛 `ConstraintFailure`。
- `DescribeSingularPosition` 把上下文的位置同起动基准比较，约束方程的独立性显著减弱时，指明涉及哪些方程，见[奇异位置](../multibody_constraints/README.md#奇异位置)。

每个上下文有自己的约束工作区，起动基准却属于整个运动。`CopyContextLocalData` 复制上下文参数时，也使另一个上下文沿用同一份基准。

## 有限差分与计时

**差分用的上下文。** 积分器以有限差分求雅可比矩阵，差分两端的轮轨接触须按同一种方法求解。`CreateDefaultRuntimeContext` 给出一般求值用的上下文；`CreateFiniteDifferenceRuntimeContext` 给出供差分两端使用的上下文，其中的轮轨接触按接触求解器的差分方法求解。求解器只有一种方法时，两者相同；`uses_distinct_finite_difference_method` 给出求解器的声明。

**沿用已有的接触解。** 同一系统的两个上下文，轮轨接触按同一种方法求解时，一个上下文里各接口已求出的输入与载荷可以预置到另一个，供后者在输入逐位相同时沿用（`internal::SeedExactWheelRailContactEvaluationCaches`）。预置的内容只加快求值，不属于状态。

**轮轨接触计时。** `TimeWheelRailContact` 打开或关闭一个上下文的计时，缺省不计时。打开后累计的是轮轨接触力计划每次求值的墙钟时间，从进入算到返回或失败，由 `timed_wheel_rail_contact_seconds` 读出。经编译计划进行的求值都计入，即右端、广义力平衡与铰反力；名义钢轨偏移的标定与 `CalcWheelRailContactObservations` 直接调用力计划，不计入。累计值只属于该上下文，不随上下文复制。各计时量怎样汇总见[性能文档](../../docs/performance/README.md#计时定义)。

公共头位于 `include/orvd/system_assembly/`，实现位于 `src/`。
