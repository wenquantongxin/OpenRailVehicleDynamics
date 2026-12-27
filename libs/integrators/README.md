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

## 数值方法与状态边界

各方法共用系统的完整右端。Newmark 和 Zhai 在内部以坐标速度 $`s=\dot q=N(q)v`$ 代替广义速度 $`v`$。
`SystemCoordinateProblem` 从 $`s`$ 还原 $`v`$，在同一试算状态下求出广义加速度与内变量导数，再把广义加速度转换为坐标加速度。这个转换保持 $`z`$ 及其导数的分量顺序。
对四元数块，试算时用速率映射的左伪逆还原角速度。端点投影同时恢复四元数参考范数与坐标速度的切向性，保持物理角速度。

Newmark 对内变量使用梯形法则，联立求解端点的坐标加速度和内变量。每次 Newton 迭代都对完整残差作前向差分。Zhai 用相邻两端点的坐标加速度和内变量导数显式递推。

各后端共用轮轨载荷的并行求值能力。各推进器独立持有数值计算所需的工作区。

CVODE 的差分雅可比矩阵有两种形成方式。带轮轨接触的系统在 OpenMP 不启用动态线程数、可用线程不少于 4 个时，由系统的列提供者在 4、8、12、16 或 32 个工作线程上并行求各列；否则由 CVODE 在试算上下文上自己取差分。接触求解器另有差分方法时，矩阵总由列提供者形成，线程达不到上述条件时只用一个工作线程。
列提供者的各列在[系统的差分上下文](../system_assembly/README.md#模型与上下文)中求值。接触求解器另有差分方法时，各列的基线也先在差分上下文中求出，差商两端由同一种方法给出，形成一张矩阵多一次右端求值；否则沿用积分器自己的基线导数。依据见[时间积分方法](../../docs/models_and_algorithms/numerical_methods/TIME_INTEGRATION_METHODS.md)第 2.3 节。

## Newmark 的尺度

`NewmarkConfiguration::nonlinear_solver` 的类型为 `NewmarkNewtonConfiguration`。`maximum_iterations` 限制每次尝试的 Newton 迭代次数，须为正整数，默认 12。
尺度用于判断残差与修正量是否足够小，以及确定差分扰动和线性系统的缩放。它们与局部积分误差容差的作用不同。

**机械坐标。** 位置修正和速度修正分别度量 $`q`$ 与 $`s`$ 的变化。使用四元数时，坐标速度 $`s`$ 与广义速度 $`v`$ 的维数不同。
平动、角度和四元数各用一个 `CoordinateNewtonScales`。其中 `position_correction` 和 `velocity_correction` 分别给出位置与坐标速度的修正尺度，`acceleration_residual` 和 `acceleration_reference` 分别给出坐标加速度的残差尺度与参考量级。

| 坐标族 | 适用坐标 | 位置 | 坐标速度 | 坐标加速度 |
|---|---|---|---|---|
| `translation` | 自由体平移、移动副 | m | m/s | m/s² |
| `angle` | 转动副、Ball-RPY 球铰 | rad | rad/s | rad/s² |
| `quaternion` | 自由体姿态的四元数分量 | 1 | 1/s | 1/s² |

推进器按多体模型的 `coordinate_blocks()` 展开尺度。每个出现的坐标族须给出四个有限正数，未出现的族可以省略，给出也不参与检查和计算。
四元数的四项尺度还要乘以该块在最近一次成功初始化时的存储范数。显式同步时按传入的四元数重新计算范数，浮点舍入可能影响末位。投影参考与尺度只在同步成功时一同更新，普通推进期间保持不变。

**内变量。** 下列三个向量都与 `z` 等长、同序。每一项须为有限正数，单位与对应的内变量相同。没有内变量时，三个向量均为空。

| 向量 | 用途 |
|---|---|
| `internal_state_correction_scales` | 度量一次 Newton 迭代对内变量的修正 |
| `internal_state_residual_scales` | 度量内变量端点方程的残差 |
| `internal_state_reference_scales` | 给出内变量的参考量级，用于差分与线性系统缩放 |

## 推进与采样

`AdvanceTo` 将系统推进到不早于当前时刻的有限目标时刻。若还需中间状态，调用 `AdvanceToWithDenseStateSamples`。
采样时刻严格递增，首尾分别为当前时刻和目标时刻。返回矩阵每列为一个时刻的完整物理状态。若目标时刻等于当前时刻，推进器直接返回当前状态这一列。

中间采样时刻不打断积分。BDF 与 Radau5 使用各自的稠密输出。Newmark 与 Zhai 在相邻内步端点之间对物理状态作线性插值，四元数取同半球归一化插值并恢复参考范数。端点直接取值。采样不改变积分历史。

Newmark 与 Zhai 都按网格起点和整数步号确定时刻。目标落在两个网格点之间时，末步只走到目标。两者对步长变化的处理不同。

- **Newmark** 仅在 Newton 迭代耗尽时从同一端点将本次实际步长减半重试。重试步长不得低于名义步长的 $`1/1024`$，为到达目标而截短的首次尝试可以更短。每连续成功两步，计划步长加倍，直至恢复名义步长。缩步用于恢复收敛，物理求值失败或线性系统奇异时直接报告失败。
- **Zhai** 保留了前一步的历史且两步实际步长相同时，使用常规两步递推。其余情况使用启动式。该方法不自动缩步。

`maximum_internal_steps_per_advance` 限制一次公开推进中成功的内步数，须为正整数，默认值 `kDefaultMaximumInternalStepsPerAdvance` 为 1,000,000。
`integration_statistics()` 返回自最近一次成功初始化以来的工作量，包括右端求值、迭代和线性求解准备。成功同步后重新计数，初始化求值计入新的一段。

`SystemIntegrationConfiguration::times_wheel_rail_contact` 为真时，各次推进对轮轨接触求值和列提供者所求的差分雅可比矩阵各列计时，`wheel_rail_contact_timings()` 返回到目前为止的累计值 `WheelRailContactTimings`；缺省不计时，此时没有返回值。一次求值从进入算到返回或失败。构造与同步不计时，失败的推进照常计入。

| 计时量 | 含义 |
|---|---|
| `trial_context_wheel_rail_contact_wall_seconds` | 试算上下文中轮轨接触求值的墙钟时间 |
| `parallel_jacobian.columns_wall_seconds` | 列提供者各批求列的墙钟时间 |
| `parallel_jacobian.columns_worker_seconds` | 各列在工作线程上所用时间之和 |
| `parallel_jacobian.wheel_rail_contact_worker_seconds` | 其中轮轨接触求值所用时间之和 |
| `parallel_jacobian.baseline` | 各列基线的墙钟时间及其中轮轨接触求值的墙钟时间，不含在以上三项中 |

矩阵不经列提供者形成时没有 `parallel_jacobian`，接触在矩阵上的开销含在试算上下文一项里；经列提供者形成时就有，工作线程只有一个时也是如此。各列沿用积分器自己的基线时没有 `baseline`。工作线程的时间是各线程所用时间之和，线程多于一个时不是墙钟时间。怎样用这些量见[性能文档](../../docs/performance/README.md#计时定义)。

## 接受态与同步

推进器在独立的上下文中试算。每个成功内步更新候选状态和轮轨投影提示，只有整次推进成功后，才把时间、完整状态和投影提示一并写回调用方的上下文。
可选的 `on_accepted_step` 回调报告内步进度，此时调用方的上下文仍是推进前的接受态。

在同一物理端点更新轮轨投影提示时，Zhai 保留两步历史，Radau5 则使缓存的雅可比矩阵及其相关的矩阵分解失效。

外部改写接受态、保持输入或上下文参数后，继续推进前须调用 `SynchronizeAfterAcceptedContextChange()`。
同步从当前接受态重建数值历史，Newmark 恢复名义步长，Zhai 清除两步历史。若同步失败，已提交的外部变更仍在上下文中。排除失败原因后应重试同步，无需重复提交事件。

## 失败行为

- 构造时检查方法参数、状态维数及计划和上下文的归属。缺少方法所需的机械坐标、容差或尺度向量长度不符等配置错误抛 `std::invalid_argument`。若传入的 Newton 迭代上限或尺度不合法，则抛出其派生类 `NewtonParameterError`，指明出错字段。
- 后端的数值失败以 `ContinuousStateNumericalFailure` 报告，包括耗尽内步预算和缩步后仍无法收敛。
- 试探步的系统右端抛出 [`TrackStationProjectionIterationLimit`](../track_geometry/README.md#投影) 时，CVODE 与 Radau5 按可恢复失败处理，可缩步重试。CVODE 的差分雅可比列提供者也按此规则处理。Newmark 与 Zhai 不因投影失败缩步。其余物理求值异常保留原类型和原因，直接上报。
- 进入后端后若推进失败，外部接受态保持不变，不返回部分样本。已做的工作仍计入统计。再次推进前须从接受态成功同步，否则推进器抛 `std::logic_error`。
