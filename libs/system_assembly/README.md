# system_assembly

本模块将多体模型与它的载荷计划组装为连续动力学系统。载荷计划有四种：车辆力元、轮轨接触、主动转矩力偶和轮胎—路面接触。

## 模型与上下文

`SystemAssemblyDescription` 借用已最终化的多体模型和各载荷计划。每个计划都是可选的，参与装配的计划须属于同一个模型。
装配描述根据模型和各计划的维数确定体扳手与内变量的布局。`SystemInstance` 沿用这些布局，提供状态区间、组件索引和具名力元的查询。名称在装配时解析，求值时使用固定索引。

每个 `SystemRuntimeContext` 持有一份多体状态、内变量、时间、接触投影历史、各轮轨接口的名义钢轨偏移、上下文参数和求值暂存。接受态和试算状态各用自己的上下文。

`CreateDefaultRuntimeContext` 给出一般求值用的上下文。`CreateFiniteDifferenceRuntimeContext` 给出供有限差分两端使用的上下文，其中的轮轨接触按接触求解器的差分方法求解。求解器只有一种方法时，两者相同；`uses_distinct_finite_difference_method` 给出求解器的声明。求解器另有差分方法时，在差分上下文里取的差分，两端都取自差分上下文。

## 连续状态与接受态

连续状态按 `[q;v;z]` 排列。内变量 $`z`$ 先放两类串联元件的内力，后放各轮胎的横向力，每个元件或轮胎占一个分量，单位为 N。
读取状态与写入导数使用同一份 `SystemInternalStateLayout`。查询区间时须区分两种起点。

- `internal_state_layout()` 给出的区间从 $`z`$ 的首分量算起，同样适用于 $`\dot z`$。
- `SystemInstance` 的 `series_spring_damper_force_state_range()` 和 `tyre_lateral_force_state_range()` 给出完整连续状态中的区间，起点已加上 $`n_q+n_v`$。

名义力、关节阻尼和保持输入作为上下文参数单独存储。名义力有两族：三向平动元件的三分量名义力，与点对点迟滞弹簧的标量名义力，各由 `SetNominalForce` 的一个重载写入。

带轮轨接触的系统另在上下文中为每个接口存一个名义钢轨偏移，新建的上下文里全部为零，随试算上下文一并复制。`SetNominalRailOffsets` 整组写入；`CalibrateNominalRailOffsets` 在上下文当前的状态上，由各接口的目标竖向支承力求出偏移并写入。两者都按接触计划的接口顺序。理论见[轮轨接触力计划的运动学装配](../../docs/models_and_algorithms/wheel_rail_contact/CONTACT_FORCE_PLAN_KINEMATICS.md)第 8 节。

保持输入有两组：输入转角坐标系的转角与主动转矩力偶的转矩，新建的上下文里全部为零。
`SetHeldInputs` 在事件边界整组替换给出的那一组，转角同时更新对应坐标系的姿态；任何一项不合格时两组都保持原值。

写入连续状态前检查尺寸、有限性和四元数。一次推进中，各内步在候选上下文中更新状态和接触投影历史。推进到目标时刻后，时间、连续状态和投影历史一并写回接受态。
若调用方在两次推进之间改写接受态或上下文参数，须在继续推进前[同步积分器](../integrators/README.md#接受态与同步)。

## 右端求值

`CompiledSystemPlan::CalcStateTimeDerivatives` 让每个出现的计划求值一次，按车辆力元、轮轨接触、主动转矩力偶、轮胎—路面接触的固定切片写入体扳手，
调用多体前向动力学，并与内变量导数组成 `[qdot;vdot;zdot]`。车辆力元计划与轮胎—路面接触计划同时写出导数中属于自己的一块。
导数求值使用上下文已有工作区，保持已接受状态；系统没有调用时外力输入。
理论见[多体动力学方程](../../docs/models_and_algorithms/multibody_dynamics/MULTIBODY_EQUATIONS_OF_MOTION.md)第 7 节。

同一个编译计划另有两项不推进状态的求值，供平衡与起动状态的求解使用。`CalcGeneralizedForceBalance` 对给定的广义加速度给出所需的广义力，以及车辆力元、轮轨接触、主动转矩力偶和轮胎—路面接触各自施加的广义力；加速度取零时，余量就是静不平衡。`CalcSteadyInternalStates` 给出各刚体按上下文中的运动继续运动时保持不变的内变量。

`SystemInstance::CalcWheelRailContactObservations` 在上下文的状态、投影历史与名义钢轨偏移下求一次轮轨接触，给出每个接口的观测量；随后在同一状态上求力时直接沿用这些载荷。
调用方要求时，接触求解器自有的逐斑量与求解细节随观测量一并给出，约定见 [`forces`](../forces/README.md#轮轨接触)。

同一系统的两个上下文，轮轨接触按同一种方法求解时，一个上下文里各接口已求出的输入与载荷可以预置到另一个，供后者在输入逐位相同时沿用（`internal::SeedExactWheelRailContactEvaluationCaches`）。预置的内容只加快求值，不属于状态。

`TimeWheelRailContact` 打开或关闭一个上下文的轮轨接触计时。打开后，上下文累计编译计划每次求各力源时轮轨接触力计划的求值从进入到返回或失败的墙钟时间，由 `timed_wheel_rail_contact_seconds` 读出；右端、关节反力与广义力平衡的求值都经过这里。名义钢轨偏移的标定与 `CalcWheelRailContactObservations` 直接调用力计划，不在计时之内。这个量只属于该上下文，不随上下文复制。缺省不计时。各计时量怎样汇总见[性能文档](../../docs/performance/README.md#计时定义)。

`CompiledSystemPlan::CalcJointReactions` 在同一求值点、以同一组载荷求全部已声明关节的反力，含焊接副，按关节登记顺序返回。
每个 `JointReaction` 是父端作用于子端的扳手：力与力矩在世界系表达，力矩关于子端关节坐标系的原点。它同样不改写状态。定义与求法见[多体动力学方程](../../docs/models_and_algorithms/multibody_dynamics/MULTIBODY_EQUATIONS_OF_MOTION.md)第 5.4 节。

公共头位于 `include/orvd/system_assembly/`，实现位于 `src/`。
