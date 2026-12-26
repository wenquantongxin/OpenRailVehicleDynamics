# 计算性能

平台评价覆盖 GZ18 直线与 R300 曲线、IRW R300 被动与 100 Hz 受控四个工况。每项使用 8 个 OpenMP 线程，取两次完整运行的均值。

- [Linux x86-64](platform_evaluations/LINUX_X86_64.md) 使用 Ryzen 9 9950X3D 和 GCC，绑定 8 个物理核。
- [macOS Apple silicon](platform_evaluations/MACOS_APPLE_SILICON.md) 使用 M3 Max 和 AppleClang，由系统调度，另列峰值驻留内存。

两组测量的线路输入、轮轨计算和线程调度有差异。比较耗时时应同时核对积分工作量。

[GZ18 单线程积分器评价](integrator_evaluations/LINUX_X86_64_SINGLE_THREAD.md)给出四种方法的计算量、墙钟与数值差值。
运行命令和积分配置见[车辆运行工具](../../tools/dynamics_qualification/README.md)。

## 计时定义

- **推进／控制**：数值推进墙钟；受控运行另加保持量同步和控制计算。
- **观测**：在保存的状态样本上求车辆响应和轮轨接触观测。
- **写出**：结果表与元数据的组织、写入。
- **完整进程**：从运行程序启动到退出，包含模型载入、数值计算、观测和结果发布。

实时系数为仿真时长与相应墙钟时间之比，度量平均吞吐。后端构造单独计时，包含在完整进程中。
机械输出周期决定采样密度；控制周期决定保持输入的更新时刻。

### 轮轨接触与差分雅可比矩阵

运行要求时，推进另对轮轨接触和差分雅可比矩阵的各列计时，各项写在 `performance.json` 的 `numerical_timings` 之下，都发生在推进墙钟之内。一次求值从进入算到返回或失败。这里的轮轨接触求值指整个轮轨接触力元的求值：从多体状态形成各接口的接触输入，求解接触，再把载荷换算到车轮刚体。

差分雅可比矩阵有两种形成方式，见[时间积分方法](../models_and_algorithms/numerical_methods/TIME_INTEGRATION_METHODS.md)第 2.3 节：由 CVODE 在试算上下文上自己取差分，或者由系统的列提供者在工作线程上求各列。后一种才有各列的计时；它的字段名以 `parallel_jacobian_` 开头，工作线程只有一个时也是这些字段。

| 字段 | 含义 |
|---|---|
| `trial_context_wheel_rail_contact_wall_seconds` | 试算上下文中轮轨接触求值的墙钟时间 |
| `parallel_jacobian_columns_wall_seconds` | 列提供者各批求列的墙钟时间 |
| `parallel_jacobian_columns_worker_seconds` | 各列在工作线程上所用时间之和 |
| `parallel_jacobian_wheel_rail_contact_worker_seconds` | 其中轮轨接触求值所用时间之和 |
| `parallel_jacobian_baseline_wall_seconds` | 各列基线求值的墙钟时间 |
| `parallel_jacobian_baseline_wheel_rail_contact_wall_seconds` | 其中轮轨接触求值的墙钟时间 |

哪些字段出现，取决于是否要求计时和矩阵怎样形成：

| 情形 | 出现的字段 |
|---|---|
| 没有要求计时 | 都不出现 |
| 要求计时，矩阵不经列提供者形成 | 只有第一项，接触在矩阵上的开销含在其中 |
| 经列提供者形成，各列沿用积分器的基线导数 | 前四项 |
| 经列提供者形成，各列的基线另求 | 六项齐全 |

读这些量时注意：

- **互不包含。** 试算上下文的求值、各列和各列的基线是三段分开的计算：各列在工作线程上完成，基线先于它的各列，由推进线程完成。
- **工作线程时间不是墙钟时间。** 它是各工作线程所用时间之和，线程多于一个时不能与推进墙钟相加或相减。矩阵各列占用推进的时间是各批的墙钟时间。
- **接触在各列上所占的墙钟时间**没有直接测量。按工作线程时间的比例分摊各批的墙钟时间，即 `columns_wall × wheel_rail_contact_worker / columns_worker`，得到的是估计量，使用时应注明。

回放时由接触求解器给出并随即写出的数据，其求值与写出都计入观测。
