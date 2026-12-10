# system_assembly

本模块将多体模型与它的载荷计划组装为连续动力学系统。载荷计划有四种：车辆力元、轮轨接触、主动转矩力偶和轮胎—路面接触。

## 模型与上下文

`SystemAssemblyDescription` 借用已最终化的多体模型和各载荷计划。每个计划都可以不出现，出现的计划必须属于这个模型。
`SystemInstance` 确定状态布局、体扳手切片、组件索引及具名力元槽位；状态维数由所装配模型决定。

`SystemRuntimeContext` 持有多体状态、内变量、已接受时间、接触投影历史、上下文参数和求值暂存。
名称在装配阶段解析，右端求值使用固定索引。

## 连续状态与接受态

连续状态按 `[q;v;z]` 排列。`z` 先放两类串联元件的内力，后放各轮胎的横向力；每个元件或轮胎占一个分量，单位为 N。
名义力、关节阻尼和保持输入作为上下文参数单独存储。

保持输入有两组：输入转角坐标系的转角与主动转矩力偶的转矩，新建的上下文里全部为零。
`SetHeldInputs` 在事件边界整组替换给出的那一组，转角同时更新对应坐标系的姿态；任何一项不合格时两组都保持原值。

状态读取形成连续数组；写入前校验尺寸、有限性和四元数。
时间与完整状态共同提交。成功内部端点更新接触投影历史，试算使用独立上下文。
接受态或上下文参数被外部改写后，调用方须在继续推进前调用推进器的 `SynchronizeAfterAcceptedContextChange()`：它把已接受的上下文复制到试算上下文与数值后端，并重新初始化数值历史。

## 右端求值

`CompiledSystemPlan::CalcStateTimeDerivatives` 让每个出现的计划求值一次，按车辆力元、轮轨接触、主动转矩力偶、轮胎—路面接触的固定切片写入体扳手，
调用多体前向动力学，并与内变量导数组成 `[qdot;vdot;zdot]`。车辆力元计划与轮胎—路面接触计划同时写出导数中属于自己的一块。
导数求值使用上下文已有工作区，保持已接受状态；系统没有调用时外力输入。
理论见[多体动力学方程](../../docs/models_and_algorithms/multibody_dynamics/MULTIBODY_EQUATIONS_OF_MOTION.md)第 7 节。

`CompiledSystemPlan::CalcJointReactions` 在同一求值点、以同一组载荷求全部已声明关节的反力，含焊接副，按关节登记顺序返回。
每个 `JointReaction` 是父端作用于子端的扳手：力与力矩在世界系表达，力矩关于子端关节坐标系的原点。它同样不改写状态。定义与求法见[多体动力学方程](../../docs/models_and_algorithms/multibody_dynamics/MULTIBODY_EQUATIONS_OF_MOTION.md)第 5.4 节。

公共头位于 `include/orvd/system_assembly/`，实现位于 `src/`。
