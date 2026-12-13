# system_assembly

本模块将多体模型与它的载荷计划组装为连续动力学系统。载荷计划有四种：车辆力元、轮轨接触、主动转矩力偶和轮胎—路面接触。

## 模型与上下文

`SystemAssemblyDescription` 借用已最终化的多体模型和各载荷计划。每个计划都是可选的，参与装配的计划须属于同一个模型。
装配描述根据模型和各计划的维数确定体扳手与内变量的布局。`SystemInstance` 沿用这些布局，提供状态区间、组件索引和具名力元的查询。名称在装配时解析，求值时使用固定索引。

每个 `SystemRuntimeContext` 持有一份多体状态、内变量、时间、接触投影历史、上下文参数和求值暂存。接受态和试算状态各用自己的上下文。

## 连续状态与接受态

连续状态按 `[q;v;z]` 排列。内变量 $z$ 先放两类串联元件的内力，后放各轮胎的横向力，每个元件或轮胎占一个分量，单位为 N。
读取状态与写入导数使用同一份 `SystemInternalStateLayout`。查询区间时须区分两种起点。

- `internal_state_layout()` 给出的区间从 $z$ 的首分量算起，同样适用于 $\dot z$。
- `SystemInstance` 的 `series_spring_damper_force_state_range()` 和 `tyre_lateral_force_state_range()` 给出完整连续状态中的区间，起点已加上 $n_q+n_v$。

名义力、关节阻尼和保持输入作为上下文参数单独存储。

保持输入有两组：输入转角坐标系的转角与主动转矩力偶的转矩，新建的上下文里全部为零。
`SetHeldInputs` 在事件边界整组替换给出的那一组，转角同时更新对应坐标系的姿态；任何一项不合格时两组都保持原值。

写入连续状态前检查尺寸、有限性和四元数。一次推进中，各内步在候选上下文中更新状态和接触投影历史。推进到目标时刻后，时间、连续状态和投影历史一并写回接受态。
若调用方在两次推进之间改写接受态或上下文参数，须在继续推进前[同步积分器](../integrators/README.md#接受态与同步)。

## 右端求值

`CompiledSystemPlan::CalcStateTimeDerivatives` 让每个出现的计划求值一次，按车辆力元、轮轨接触、主动转矩力偶、轮胎—路面接触的固定切片写入体扳手，
调用多体前向动力学，并与内变量导数组成 `[qdot;vdot;zdot]`。车辆力元计划与轮胎—路面接触计划同时写出导数中属于自己的一块。
导数求值使用上下文已有工作区，保持已接受状态；系统没有调用时外力输入。
理论见[多体动力学方程](../../docs/models_and_algorithms/multibody_dynamics/MULTIBODY_EQUATIONS_OF_MOTION.md)第 7 节。

`CompiledSystemPlan::CalcJointReactions` 在同一求值点、以同一组载荷求全部已声明关节的反力，含焊接副，按关节登记顺序返回。
每个 `JointReaction` 是父端作用于子端的扳手：力与力矩在世界系表达，力矩关于子端关节坐标系的原点。它同样不改写状态。定义与求法见[多体动力学方程](../../docs/models_and_algorithms/multibody_dynamics/MULTIBODY_EQUATIONS_OF_MOTION.md)第 5.4 节。

公共头位于 `include/orvd/system_assembly/`，实现位于 `src/`。
