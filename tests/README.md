# tests

这里存放 ORVD 的模块测试、跨实现比较和安装包测试。多数测试按被测模块分目录。CTest 的测试名、程序和运行参数见[测试登记](CMakeLists.txt)。

## 运行

按[构建说明](../docs/build_and_install/README.md)启用 `BUILD_TESTING` 并完成构建。使用 `release` 预设时，可在仓库根目录列出测试、单独运行一项或运行全集。

```bash
ctest --preset release -N                    # 列出本次构建登记的测试
ctest --preset release -R '^verify_fe253$'   # 单独运行轮胎力律测试
ctest --preset release                      # 运行该预设的全部测试
```

自选构建目录时，将 `--preset release` 换为 `--test-dir <构建目录> --output-on-failure`。测试程序按退出状态报告成败，失败输出给出未满足的条件。`BUILD_TESTING=OFF` 时跳过本测试目录。建模网页的界面与浏览器测试由应用自己的 [npm 脚本](../apps/vehicle_modeling_web/package.json)运行。

## 按问题找测试

| 验证问题 | 测试位置 |
|---|---|
| 编译环境、浮点选项和头文件能否独立使用 | [工具链](toolchain/)、[刚体树适配头编译检查](header_diagnostics/) |
| 刚体和关节怎样编号，位姿、速度和力是否算对 | [拓扑](topology/)、[位姿代数](math/)、[多体模型](multibody_model/) |
| 约束能否闭合机构的回路，约束力与反力是否算对，接近奇异位置时怎样停下 | [多体约束](multibody_constraints/)、[带约束的推进](integrators/verify_advance_with_constraints.cc)、[机构工程](vehicle_simulation/verify_mechanism_library.py) |
| 状态由谁持有，缓存何时重算，试算状态怎样提交 | [多体运行时](multibody_runtime/)、[系统装配](system_assembly/)、[积分器](integrators/) |
| 线路、接触和力元能否重现各自的几何与力学关系 | [线路几何](track_geometry/)、[轨道不平顺](track_irregularity/)、[轮轨](wheel_rail_contact/)、[轮胎](tyre_road_contact/)、[力元](forces/) |
| 两个独立实现对同一场景的观测是否在容差内一致 | [场景与观测定义](contract/)、[ORVD](orvd_candidate/)、[Drake](drake_reference/)、[比较程序](comparison/) |
| 控制器给出什么指令，执行器实际施加什么 | [控制器](control/)、[执行器](actuation/) |
| 怎样从配置建立模型与初态，绑定参数并处理控制事件 | [配置与装配](configuration/) |
| 预载与起动状态能否求出，换用另一个接触求解器后车辆力计划是否照常工作 | [平衡与起动](equilibrium/)、[CONTACT-rs 求解器](contact_rs/)（随可选组件构建；在 CUDA 设备上求解的两项另由 `ORVD_TEST_CONTACT_RS_CUDA` 登记） |
| 工程能否编辑、装配、运行，结果能否读回 | [工程读写与装配](vehicle_project/)、[工程编辑与建模服务](vehicle_project_editing/)、[工程仿真与结果](vehicle_simulation/) |
| 整车模型与应用能否组合运行 | [GZ18 与 IRW 车辆装配](vehicle_library/)、[整车动力学工况](dynamics_qualification/)、[VTT 控制应用的净距、铰力指标与回放](vtt_control/) |
| 场景中的刚体与观测能否记录、读回 | [场景观测](scene_observation/)、[场景记录](scene_record/) |
| 搬移安装目录后能否编译调用程序、运行已安装的命令 | [安装与重定位](installation/) |

## 物理量怎样判定

本地数值测试用解析解、力学恒等式或独立的数值计算建立期望值。测量对象决定比较方法。

- **位姿。** 比较两个物理姿态时，先检查两个矩阵都是旋转矩阵，再求相对转角。[位姿组合测试](math/verify_double_pose_composition_contract.cc)检验矩阵乘法，按定义逐元素比较。四个组合函数都允许输出与输入共用存储，期望值须在函数覆盖输入之前算好。
- **速度与加速度。** [空间速度测试](multibody_model/verify_multibody_model_spatial_kinematics.cc)从刚体运动、换点和换系关系求期望值。[微分运动学测试](multibody_model/verify_multibody_model_differential_kinematics.cc)用位姿的中心差分逐列核对雅可比矩阵，用空间速度的中心差分核对加速度。在相同的位姿和速度下改变广义加速度，空间加速度的变化还应等于雅可比矩阵乘以广义加速度的变化。
- **质量矩阵。** [质量矩阵测试](multibody_model/verify_multibody_model_mass_matrix.cc)从各刚体的质量、惯量和运动独立计算总动能。每次只让一个广义速度分量取单位值，可求得对角项。让两个分量同时取单位值，再减去两次单独运动的动能，可求得耦合项。矩阵对称性另行核对，因为动能对反对称部分不敏感。
- **约束与反力。** [多体约束测试](multibody_constraints/verify_multibody_constraints.cc)用方程值的中心差分核对它的一阶、二阶导数。同一个系统的全部关节改写成约束之后，加速度应当不变，约束反力应当等于原来的关节反力。[机构工程测试](vehicle_simulation/verify_mechanism_library.py)按网页的做法新建并运行各个机构，核对的内容见[机构工程](../mechanism_library/README.md#核对)。
- **预载与起动状态。** [预载测试](equilibrium/verify_preload.cc)先用能够直接写出答案的小系统核对，再为没有给出预载的整车求解，检查各部件能否静止。[起动测试](equilibrium/verify_running_start.cc)检查随库车辆的各轮承受目标轮载、没有纵向蠕滑；刚性轮对两轮的有效滚动半径不同时，只有最后声明的车轮没有纵向蠕滑。GZ18 起动后再推进一段，各自由体应当前进相同的距离，横轴的方向不变。[路面起动测试](equilibrium/verify_running_start_on_road.cc)另与 SIMPACK 求得的平衡比较。
- **站位投影。** 空间点到线路的连线可以在距离取极大值时也垂直于切线。[投影测试](track_geometry/verify_track_station_projection.cc)在弯道上分别构造极小点和极大点，检验程序是否按距离平方的二阶条件选取局部极小点。
- **力元与接触。** [力元测试](forces/verify_vehicle_force_elements.cc)检查两端载荷、功率和耗散。[轮胎力律测试](tyre_road_contact/verify_fe253.cc)检查纯滚动、滑移反向，以及整体平移、旋转车轮与路面后轮心载荷是否随之正确变换。[单轮仿真](vehicle_simulation/verify_single_wheel_simulation.cc)从结果文件读回横向力状态，与指数衰减解析解比较。

## 跨进程比较

两个程序分别用 ORVD 和 Drake 计算同一场景，输出具名观测和拓扑信息。[比较程序](comparison/observation_comparator.h)核对必需观测是否齐全、拓扑数量是否相等。设标量的参照值为 $`r`$，该物理量的绝对误差限为 $`a`$，则允许的绝对差为 $`\max(10^{-8}|r|,a)`$。这样即使参照值为零，也能按被测量的单位判定。混合自由度的广义力按分量区分 N 与 N·m，姿态按相对转角比较，限值为 `1e-8 rad`。

[跨进程测试](drake_reference/verify_cross_process_observation_comparison.cc)先运行两次 Drake 参照，核对观测传输，并用已知扰动检验比较程序。随后比较 ORVD 与 Drake 在同一高耦合模型上的结果。该模型包含运动的安装座、反向分支、串联关节和自由体，分动态、近零两组激励。从位姿、速度映射和微分运动学，比到质量矩阵、速度偏置、重力与阻尼、外力作用下的广义力、加速度和完整状态导数。这里检验两种实现在约定观测上的一致性，其他拓扑的解析与性质检查由本地测试承担。详见[动力学验证决策](../docs/adr/0004-focused-dynamics-qualification.md)。

这组比较默认关闭。当前参照测试要求 POSIX 进程接口和 Drake 1.54.0。下例中的编译器和依赖目录取本机的实际安装路径。

```bash
cmake --preset drake-reference \
  -DCMAKE_CXX_COMPILER=/absolute/path/to/cxx \
  "-DCMAKE_PREFIX_PATH=/absolute/path/to/orvd-dependencies;/absolute/path/to/drake"
cmake --build --preset drake-reference
ctest --preset drake-reference
```

## 状态推进与数值方法

**缓存何时重算。** [ORVD 缓存测试](multibody_runtime/verify_multibody_cache_evaluation.cc)分别观察状态改变后哪些条目过期，以及随后一次查询实际重算了哪些条目。[Drake 参照测试](drake_reference/verify_drake_multibody_kinematics_cache_invalidation.cc)读取位置、速度缓存的序号，核对重复查询、整段状态访问和不同上下文之间的隔离。

**哪个状态可见。** [连续状态与右端测试](integrators/verify_system_rhs_bridge.cc)往返读写广义位置和广义速度，并给各分量不同的容差以检查顺序。求导使用独立的试算上下文。若试算或状态校验失败，调用者仍能读到原来的接受态。[系统推进测试](integrators/verify_system_continuous_state_advancer.cc)用阻尼解析解、名义力与串联内力检查推进结果，以及修改接受态后显式同步的效果。[轮胎状态族测试](vehicle_simulation/verify_tyre_state_families.cc)核对串联内力与轮胎横向力在完整状态中的范围和各自的容差。

**一步积分怎样核对。** [连续状态推进测试](integrators/continuous_state_advancer_contract.cc)以自由落体和线性振子检查端点与步内插值，用显含时间的方程检查求导时刻。求导发生致命错误后，测试核对原异常、最后接受的时间与状态、旧插值区间失效，以及重新初始化后的恢复。[Radau5 测试](integrators/verify_radau5_core.cc)另查刚性问题、Newton 迭代的接受边界、差分列的重试和误差范数。对接近奇异的实矩阵、复矩阵，分别检验线性方程的残差及相对于解析解的误差。[Newmark](integrators/verify_newmark_core.cc) 和 [Zhai](integrators/verify_zhai_core.cc) 用解析解和逐次减半的步长检查二阶收敛。

**带约束时怎样推进。** [带约束的推进测试](integrators/verify_advance_with_constraints.cc)检查内步端点的位置与速度是否满足约束。四连杆的曲柄应在由能量方程算出的时刻转满一周，回到原来的角度与转速。齿轮摆每过四分之一周期，角度与转速也与能量方程给出的值比较。弹簧四连杆与空间六杆环没有这样的解，以 BDF5 的结果为参照核对 Newmark 与 Zhai。平行四边形机构转向各杆共线的奇异位置时，推进应当提前停止，保留此前的样本和最后一个成功内步的端点。Zhai 不细分步长，步长过大而可能越过奇异位置的一步应当失败，接受态不变。

**哪些结果应逐位一致。** 对同一可执行程序，[GZ18](dynamics_qualification/verify_gz18_straight_aar6_v60_passive_dense_output_and_publication.cc) 与 [IRW](dynamics_qualification/verify_irw_r300_v60_passive_and_100hz_full_state_guidance.cc) 的短时测试以串行运行为基准，改变并行工作线程数，核对状态表、物理观测、接触斑、终态与数值统计。跨工具链的数值结果使用相应物理容差。[浮点编译检查](toolchain/verify_strict_floating_point_qualification.py)另行检验配置和实际编译选项，拒绝 `-ffast-math` 一类改变浮点语义的设置，允许控制融合乘加的选项。

## 安装包与重定位

[重定位测试](installation/verify_relocated_install_consumer.cmake)把产品装到临时前缀，整体搬移，再从独立目录用 `find_package(OpenRailVehicleDynamics CONFIG REQUIRED)` 构建并运行调用程序。运行内容按接口分组，完整目标名见[消费方构建文件](installation/consumer/CMakeLists.txt)。

| 接口 | 搬移后实际验证的行为 |
|---|---|
| 系统与积分 | 用 CVODE BDF2、BDF5、Radau5、Newmark 和 Zhai 推进阻尼转子，对照解析解，并检查球铰坐标映射与数值失败行为。 |
| 配置与线路 | 从安装目录加载线路、车辆与初态。线路几何与不平顺库各自独立调用。 |
| 接触与力元 | 分别调用轮轨接触、轮胎稳态力和力元接口，各程序单独链接所用模块。 |
| 平衡与起动 | 求出弹簧托住一个重物所需的预载。 |
| 场景记录与状态流 | 写入并读回刚体场景记录，检查状态流的编码、分包、报头和正文解码。 |
| 工程与编辑 | 保存并重开工程，从随包数据装配车辆，检查刚体初值修改、预览、撤销和树中属性。 |
| 仿真与结果 | 写出、发布并读回状态表，核对失败记录。用已安装的工程命令运行自由落体工程和机构库中的双摆，再从自由落体的结果中读取指定时间窗。 |

搬移后的任务命令和结果命令各自实际运行，VTT 控制入口也从该安装完成一次闭环运行。测试检查 CMake 元数据中有无残留的源码路径与原安装前缀，并用[动态依赖检查](installation/verify_runtime_dependencies.cmake)检查未解析依赖和共享 Drake 库。另一个程序刻意加载带 Drake 标识的共享库，验证检查器确实能检出这种依赖。
