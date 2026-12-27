# integrators

本模块从[已装配系统](../system_assembly/README.md)的接受态出发，推进完整的连续状态 `[q;v;z]`，并可在步内采样。
调用方给出积分方法、数值参数和目标时刻。各方法的离散方程与稳定性见[时间积分方法](../../docs/models_and_algorithms/numerical_methods/TIME_INTEGRATION_METHODS.md)，接口设计见 [ADR-0003](../../docs/adr/0003-abstract-advancer-cvode-first.md)。
安装目标为 `ORVD::integrators`。

## 公共调用

`SystemContinuousStateAdvancer` 借用系统实例、编译计划和接受态上下文，三者的寿命都须长于推进器。积分配置按值传入。以下用已给定的误差容差构造 BDF2 推进器。

```cpp
#include <orvd/integrators/system_continuous_state_advancer.h>

orvd::integrators::SystemContinuousStateAdvancer advancer(
    system, plan, accepted_context,
    orvd::integrators::SystemIntegrationConfiguration{
        orvd::integrators::CvodeBdf2Configuration{tolerances}},
    orvd::integrators::NoCallTimeAppliedForces{});
advancer.AdvanceTo(target_time_seconds);
```

`SystemIntegrationConfiguration::method` 显式选择一种方法。`method_identifier()` 返回实际使用的方法名。时间和步长均以 `double` 秒表示。
`NoCallTimeAppliedForces{}` 表明推进时没有调用方另加的外力；重力、关节阻尼与各载荷计划照常起作用。

| 配置类型 | 方法名 | 调用方给出的数值参数 |
|---|---|---|
| `CvodeBdf2Configuration` | `cvode_bdf2` | 相对容差与逐分量绝对容差 |
| `CvodeBdf5Configuration` | `cvode_bdf5` | 同上 |
| `Radau5Configuration` | `radau5` | 同上 |
| `NewmarkConfiguration` | `newmark` | 名义步长、Newton 迭代上限与尺度 |
| `ZhaiConfiguration` | `zhai` | 固定步长 |

BDF 与 Radau5 直接推进一阶方程。`ContinuousStateErrorTolerances` 给出一个相对容差和一个与 `[q;v;z]` 等长、同序的绝对容差向量。
相对容差须有限且非负，绝对容差各项须为有限正数。Radau5 另要求相对容差大于 `1e-15`，容差变换中的比值和结果也须为有限正数。

Newmark 与 Zhai 要求系统具有机械坐标，给定的步长须为有限正数。两种方法都将机械运动写成坐标的二阶方程，联立推进全部一阶内变量。`z` 可以为空。
工程中按物理量给出的容差和尺度由 [`vehicle_simulation`](../vehicle_simulation/README.md#一次运行) 在装配后转换为数值配置。

## 推进与采样

`AdvanceTo` 将系统推进到不早于当前时刻的有限目标时刻。若还需中间状态，调用 `AdvanceToWithDenseStateSamples`。
采样时刻严格递增，首尾分别为当前时刻和目标时刻。返回矩阵每列为一个时刻的完整物理状态。若目标时刻等于当前时刻，推进器直接返回当前状态这一列。

中间采样时刻不打断积分，也不改变积分历史。BDF 与 Radau5 使用各自的稠密输出。Newmark 与 Zhai 在相邻内步端点之间对物理状态作线性插值，四元数取同半球归一化插值并恢复参考范数。端点直接取值。

`maximum_internal_steps_per_advance` 限制一次公开推进中成功的内步数，须为正整数，默认值 `kDefaultMaximumInternalStepsPerAdvance` 为 1,000,000。

## 接受态与同步

推进器在独立的试算上下文中工作。每个成功内步更新候选状态与各接触载体在线路上的投影站位，只有整次推进成功后，才把时间、完整状态和投影站位一并写回调用方的上下文。带约束的系统有一个例外，见[下一节](#带约束的系统)。
可选的 `on_accepted_step` 回调报告内步进度，此时调用方的上下文仍是推进前的接受态。

外部改写接受态、保持输入或上下文参数后，继续推进前须调用 `SynchronizeAfterAcceptedContextChange()`；推进失败之后也须先同步。
同步从当前接受态重新初始化：重建数值历史，Newmark 恢复名义步长，Zhai 清除两步历史。若同步失败，已提交的外部变更仍在上下文中。排除失败原因后应重试同步，无需重复提交事件。

`integration_statistics()` 返回自最近一次成功初始化以来的工作量，包括右端求值、迭代和线性求解准备。成功同步后重新计数，初始化求值计入新的一段。

## 带约束的系统

[约束](../multibody_constraints/README.md)的方程 $`g(q)=0`$ 以加速度的形式进入右端，有冗余时只取其中独立的组合。从 $`g=0`$、$`\dot g=0`$ 出发，精确解一直满足约束；数值步却会离开少许，而方程中没有使偏离衰减的项，已经出现的偏离不会自行消失，见[闭链约束](../../docs/models_and_algorithms/multibody_dynamics/CLOSED_CHAIN_CONSTRAINTS.md)第 6.1 节。因此每个内步的末端都把位置与速度[带回约束上](../multibody_constraints/README.md#步末的闭合)。这一修正属于本步：方法的历史取修正之后的端点，下一步从那里开始。

| 方法 | 修正的时机与影响 |
|---|---|
| BDF2、BDF5 | 每个内步由 CVODE 的投影进行。误差检验仍用未经投影的估计；修正进入积分历史，会影响此后的步长与阶数。最小内步长设为 $`10^{-12}`$ s |
| Radau5 | 误差检验通过之后。修正量计入稠密输出与下一步的外推，在步内由零线性增至全量 |
| Newmark | Newton 迭代收敛之后。端点因此改变时，重新求它的坐标加速度与内变量导数 |
| Zhai | 显式递推出端点之后，求端点的坐标加速度与内变量导数之前 |

不能修正时怎样重试，见[失败行为](#失败行为)。内步之间的样本不在修正之列：它们由稠密输出或插值读出，一般不满足约束，[`vehicle_simulation`](../vehicle_simulation/README.md#带约束的系统) 对读出的样本再作一次闭合。

**起动与外部改写。** 构造推进器时，接受态须已满足约束，推进器从它定下[起动基准](../multibody_constraints/README.md#起动)，此后的同步沿用接受上下文里的基准。外部改写接受态之后，位置仍须闭合，速度仍须相容，这由调用方保证。输入转角的改变可以移动约束的端点，带约束的系统因此不能在途中改变它；改变之后同步，抛 `std::invalid_argument`。

**在奇异位置附近停下。** 机构走近[奇异位置](../multibody_constraints/README.md#奇异位置)时，约束方程渐渐失去独立性，步末的修正终究不能通过，缩短步长也无济于事；已经走过的部分却仍然有效。因此，后端因约束失败而不能继续时，推进器检查最近一次接受的位置。若那里约束方程的独立性已比起动时显著减弱，推进就到此为止；否则按普通失败处理。

停下时，已到达的时间、完整状态与投影站位写回调用方的上下文，并抛出 `AdvanceStoppedByConstraints`。异常说明约束失败的原因，以及哪些方程接近失去独立；它不断定机构已经到达奇异位置。请求了采样时，`state_samples` 带回到这个端点为止的各个采样时刻的样本，不另加端点本身。

## 各方法的要点

各方法共用系统的完整右端与轮轨载荷的并行求值能力，各推进器独立持有数值计算所需的工作区。
内步端点的投影站位更新之后，Radau5 丢弃缓存的雅可比矩阵及其分解，Zhai 的两步历史不受影响。

### Newmark 与 Zhai

两种方法在内部以坐标速度 $`s=\dot q=N(q)v`$ 代替广义速度 $`v`$。`SystemCoordinateProblem` 从 $`s`$ 还原 $`v`$，在同一试算状态下求出广义加速度与内变量导数，再把广义加速度转换为坐标加速度。这个转换保持 $`z`$ 及其导数的分量顺序。
自由体的姿态以四元数存储，$`s`$ 的分量因此多于 $`v`$。试算时用速率映射的左伪逆还原角速度；内步端点则投影回去：恢复四元数在最近一次成功初始化时的范数，并使坐标速度与它相切，物理角速度保持不变。

Newmark 对内变量使用梯形法则，联立求解端点的坐标加速度和内变量，每次 Newton 迭代都对完整残差作前向差分。Zhai 用相邻两端点的坐标加速度和内变量导数显式递推：保留了前一步的历史且两步实际步长相同时，使用常规两步递推，其余情况使用启动式。

两种方法都按网格起点和整数步号确定时刻，目标落在两个网格点之间时，末步只走到目标。Zhai 的步长固定。Newmark 遇到[可以重试的失败](#失败行为)时，从同一端点将本次实际步长减半；重试步长不得低于名义步长的 $`1/1024`$，为到达目标而截短的首次尝试可以更短。每连续成功两步，计划步长加倍，直至恢复名义步长。缩步只用于恢复收敛，不控制局部误差。

### Newmark 的尺度

`NewmarkConfiguration::nonlinear_solver` 的类型为 `NewmarkNewtonConfiguration`。`maximum_iterations` 限制每次尝试的 Newton 迭代次数，须为正整数，默认 12。
尺度用于判断残差与修正量是否足够小，以及确定差分扰动和线性系统的缩放。它们与局部积分误差容差的作用不同。

**机械坐标。** 位置修正和速度修正分别度量 $`q`$ 与 $`s`$ 的变化。
平动、角度和四元数各用一个 `CoordinateNewtonScales`。其中 `position_correction` 和 `velocity_correction` 分别给出位置与坐标速度的修正尺度，`acceleration_residual` 和 `acceleration_reference` 分别给出坐标加速度的残差尺度与参考量级。

| 坐标族 | 适用坐标 | 位置 | 坐标速度 | 坐标加速度 |
|---|---|---|---|---|
| `translation` | 自由体平移、移动副 | m | m/s | m/s² |
| `angle` | 回转副、Ball-RPY 球铰 | rad | rad/s | rad/s² |
| `quaternion` | 自由体姿态的四元数分量 | 1 | 1/s | 1/s² |

推进器按多体模型的 `coordinate_blocks()` 展开尺度。每个出现的坐标族须给出四个有限正数，未出现的族可以省略，给出也不参与检查和计算。
四元数的四项尺度还要乘以该块在最近一次成功初始化时的存储范数。显式同步时按传入的四元数重新计算范数，浮点舍入可能影响末位。投影参考与尺度只在同步成功时一同更新，普通推进期间保持不变。

**内变量。** 下列三个向量都与 `z` 等长、同序。每一项须为有限正数，单位与对应的内变量相同。没有内变量时，三个向量均为空。

| 向量 | 用途 |
|---|---|
| `internal_state_correction_scales` | 度量一次 Newton 迭代对内变量的修正 |
| `internal_state_residual_scales` | 度量内变量端点方程的残差 |
| `internal_state_reference_scales` | 给出内变量的参考量级，用于差分与线性系统缩放 |

## 差分雅可比矩阵与计时

CVODE 的差分雅可比矩阵有两种形成方式：由 CVODE 在试算上下文上自己取差分，或者由系统的**列提供者**求各列。列提供者可以并行求值，这时工作线程数取 4、8、12、16、32 中不超过可用线程数的最大一个。

采用哪一种，取决于系统是否带轮轨接触、接触求解器是否另有[差分用的方法](../system_assembly/README.md#有限差分与计时)，以及线程是否足够，即 OpenMP 不启用动态线程数且可用线程不少于 4 个：

| 情形 | 由谁形成 | 各列的基线 |
|---|---|---|
| 系统不带轮轨接触 | CVODE | 积分器自己的导数 |
| 带轮轨接触，求解器只有一种方法，线程足够 | 列提供者 | 积分器自己的导数 |
| 带轮轨接触，求解器只有一种方法，线程不足 | CVODE | 积分器自己的导数 |
| 带轮轨接触，求解器另有差分用的方法 | 列提供者；线程不足时只用一个工作线程 | 先在差分上下文中求出，形成一张矩阵多一次右端求值 |

列提供者的各列在系统的[差分上下文](../system_assembly/README.md#有限差分与计时)中求值。最后一种情形另求基线，是为了使差商两端由同一种接触方法给出。依据见[时间积分方法](../../docs/models_and_algorithms/numerical_methods/TIME_INTEGRATION_METHODS.md)第 2.3 节。

`SystemIntegrationConfiguration::times_wheel_rail_contact` 为真时，各次推进对轮轨接触求值和列提供者所求的各列计时，由 `wheel_rail_contact_timings()` 返回到目前为止的累计值 `WheelRailContactTimings`；缺省不计时，此时没有返回值。构造与同步不计时，失败的推进照常计入。各计时量的含义、何时出现与怎样使用，见[性能文档](../../docs/performance/README.md#计时定义)。

## 失败行为

**构造**时检查方法参数、状态维数及计划和上下文的归属。缺少方法所需的机械坐标、容差或尺度向量长度不符等配置错误抛 `std::invalid_argument`。若传入的 Newton 迭代上限或尺度不合法，则抛出其派生类 `NewtonParameterError`，指明出错字段。

**推进**中的下列失败，有的方法可以重试：

| 失败 | BDF2、BDF5 | Radau5 | Newmark | Zhai |
|---|---|---|---|---|
| 非线性迭代不收敛 | 缩步重试 | 缩步重试 | 以一半步长重试 | — |
| 试探步的右端抛出 `TrackStationProjectionIterationLimit` 或 `ConstraintFailure` | 缩步重试 | 以一半步长重试 | 系统带约束时以一半步长重试，否则直接上报 | 直接上报 |
| 步末不能[修正到约束上](#带约束的系统) | 缩步重试 | 以一半步长重试 | 以一半步长重试 | 直接上报 |
| 求差分雅可比矩阵时右端抛出上述两种异常 | 缩步重试 | 缩小扰动 | 与试探步相同 | — |

这两种异常见[线路投影](../track_geometry/README.md#投影)与[约束的失败行为](../multibody_constraints/README.md#失败行为)。其余物理求值异常保留原类型和原因，直接上报；Newmark 的线性系统奇异也不重试。

**不能再重试**时，后端的数值失败以 `ContinuousStateNumericalFailure` 报告，包括耗尽内步预算；上述两种异常则照原样上报，Newmark 报告的是这一步第一次遇到的那个。

**推进失败之后**，外部接受态保持不变，不返回部分样本；已做的工作仍计入统计。`AdvanceStoppedByConstraints` 是例外，见[带约束的系统](#带约束的系统)。两种情形下，再次推进前都须从接受态成功同步，否则推进器抛 `std::logic_error`。

公共头位于 `include/orvd/integrators/`，实现位于 `src/`。
