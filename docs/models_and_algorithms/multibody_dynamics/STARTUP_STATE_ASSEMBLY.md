[English](STARTUP_STATE_ASSEMBLY.en.md)

# 起动状态装配

本篇由给定的物理初始量构造连续状态 $y_0=[q_0;v_0;z_0]$，并说明配套的非状态量。[多体动力学方程](MULTIBODY_EQUATIONS_OF_MOTION.md)（下称多体篇）定义完整右端；[时间积分方法](../numerical_methods/TIME_INTEGRATION_METHODS.md)（时间积分篇）推进该初值。初态装配由给定初始量的赋值与换基构成。

## 1. 范围与记号

### 1.1 对象

输入为已装配的多体系统及其载荷源，以及给定的初始量。输出为 $t_0=0$ 时的 $y_0=[q_0;v_0;z_0]$ 及配套的非状态量。按[坐标与记号约定](../CONVENTIONS_AND_NOTATION.md)（下称基座）第 5.1 节，自由体各贡献七个位置和六个速度分量，关节贡献各自的坐标和速率；$z_0$ 由各内变量的初值组成。

初始量可以分组给出，每组覆盖模型的一部分；全部初始量合在一起，恰好覆盖每个状态分量各一次。

自由体的初态在本篇以世界量陈述。带线路的模型可以改用线路坐标陈述自由体，[线路几何与轨道坐标系](../track_geometry/TRACK_GEOMETRY_AND_FRAMES.md)第 3.8 节把它换成同一组世界量。

初始量是给定量。平衡位姿、预载与各速率以何种方法求得不在本篇范围内；本篇说明它们怎样进入状态与参数。

### 1.2 记号表

| 记号 | 含义 | 来源 |
|---|---|---|
| I、B、F、M | 惯性系，即多体篇的世界系 W；自由体的体系；关节的父系与子系 | 基座 §2.1、§4.3 |
| $\mathsf q_{IB}$ | 与 $R_{IB}$ 对应的单位四元数，分量顺序 $(w,x,y,z)$ | 基座 §4.2 |
| $\mathbf p_{IoBo\_I}$ | 体原点在 I 中的位置 | 基座 §4.1 |
| $\boldsymbol\omega_{IB\_B}$、$\boldsymbol\omega_{IB\_I}$ | B 相对 I 的角速度，在 B 或 I 中表达 | 基座 §4.1 |
| $\mathbf v_{IBo\_I}$ | 体原点相对 I 的速度，在 I 中表达 | 基座 §4.1 |
| $\theta_j$、$\dot\theta_j$ | 回转副 $j$ 的角与速率 | 多体篇 §2.1 |
| $d_j$、$\dot d_j$ | 移动副 $j$ 的位移与速率 | 多体篇 §2.1 |
| $(\mathrm{roll},\mathrm{pitch},\mathrm{yaw})$、$\boldsymbol\omega_{FM\_F}$ | 球铰的三个角与子系相对父系的角速度，在父系中表达 | 基座 §4.3 |
| $F_i$ | 第 $i$ 个串联元件的内力，即参考端所受的轴向力 | 本篇 §2 |
| $\mathbf f_0$ | 平动元件的名义力，在其参考端坐标系中表达 | 平动篇 §2.3 |
| $g$、$\mathbf g_I$ | 重力加速度大小与重力向量 $g\,\mathbf e_z^I$ | 基座 §2.1；多体篇 §2.4 |
| $[q;v;z]$、$y_0$、$N(q)$ | 连续状态、其初值与位置导数映射 | 基座 §5.1；时间积分篇 §1.1 |

### 1.3 与基座及他篇记号的关系

坐标系、旋转矩阵与角速度的下标沿用基座第 4.1 节：$R_{IB}$ 把体系分量变到 I 中的分量，$\boldsymbol\omega_{IB\_B}$ 是 B 相对 I 的角速度在 B 中表达，$\mathbf v_{IBo\_I}$ 是 B 的原点相对 I 的速度在 I 中表达。本篇以串联篇、平动篇分别简称[串联弹簧—黏性阻尼力元](../force_elements/SERIES_SPRING_VISCOUS_DAMPER.md)与[三向平动弹簧—阻尼力元](../force_elements/TRANSLATIONAL_SPRING_DAMPER.md)。无衬线的 $\mathsf q$ 是单位四元数，与广义位置 $q$ 不是同一个量。$g$ 只表示重力加速度大小，与多体篇第 2.4 节相同。$F_i$ 沿用串联篇的力状态 $F$。

## 2. 给定的初始量

本节按物理量陈述给定的初始量。

**每个自由体 $B$。** 姿态 $R_{IB}$，以单位四元数 $\mathsf q_{IB}$ 给出；体原点的位置 $\mathbf p_{IoBo\_I}$；体原点的惯性速度 $\mathbf v_{IBo\_I}$，在 I 中表达；惯性角速度 $\boldsymbol\omega_{IB\_B}$，在 B 中表达。

**每个回转副 $j$。** 角 $\theta_j$ 与速率 $\dot\theta_j$。

**每个移动副 $j$。** 位移 $d_j$ 与速率 $\dot d_j$，沿关节轴为正。

**每个 Ball-RPY 球铰。** 三个角 $(\mathrm{roll},\mathrm{pitch},\mathrm{yaw})$，按基座第 4.3 节合成 $R_{FM}=R_z(\mathrm{yaw})R_y(\mathrm{pitch})R_x(\mathrm{roll})$；以及子系 M 相对父系 F 的角速度 $\boldsymbol\omega_{FM\_F}$，在 F 中表达。焊接副没有坐标，也没有初始量。

**每个内变量。** 初值，其单位与正号由定义它的力律给出。串联元件 $i$ 的内力 $F_i$ 以 N 计：[定轴元件](../force_elements/SERIES_SPRING_VISCOUS_DAMPER.md)沿参考架指定轴取正；[点对点元件](../force_elements/POINT_TO_POINT_SERIES_SPRING_BILINEAR_DAMPER.md)以由参考端指向对端的拉力为正。

**每个三向平动弹簧—阻尼元件。** 名义力 $\mathbf f_0$：作用于参考端、在参考端坐标系中表达的常向量，含义见[三向平动弹簧—阻尼力元](../force_elements/TRANSLATIONAL_SPRING_DAMPER.md)第 2.3 节。

**整个模型共用的量。** 重力加速度大小 $g$。

下表汇总初始量的坐标系与装配去向。

| 初始量 | 陈述所在的坐标系 | 去向 |
|---|---|---|
| $\mathsf q_{IB}$、$\mathbf p_{IoBo\_I}$ | I | $q_0$ 的自由体段（第 3.1 节） |
| $\boldsymbol\omega_{IB\_B}$ | B | $v_0$ 的自由体段（第 3.2 节） |
| $\mathbf v_{IBo\_I}$ | I | $v_0$ 的自由体段（第 3.2 节） |
| $\theta_j$、$\dot\theta_j$；$d_j$、$\dot d_j$ | 关节轴 | $q_0$ 与 $v_0$ 的单轴关节段（第 4.1 节） |
| $(\mathrm{roll},\mathrm{pitch},\mathrm{yaw})$、$\boldsymbol\omega_{FM\_F}$ | F | $q_0$ 与 $v_0$ 的球铰段（第 4.2 节） |
| 内变量的初值 | 由所属力律定义 | $z_0$（第 4.3 节） |
| $\mathbf f_0$ | 参考端坐标系 | 上下文参数（第 5.1 节） |
| $g$ | I | 模型常量（第 5.2 节） |

## 3. 自由体

### 3.1 位姿

$\mathsf q_{IB}$ 与 $\mathbf p_{IoBo\_I}$ 直接进入 $q_0$ 中该体的段。四元数的四个分量按 $(w,x,y,z)$ 的顺序写入，多体篇第 3.1 节的位置导数映射按存储值使用它。

### 3.2 速度

惯性角速度以体系分量给出，装配把它换到 I：

$$
\boldsymbol\omega_{IB\_I}=R_{IB}\,\boldsymbol\omega_{IB\_B}.
$$

$\boldsymbol\omega_{IB\_I}$ 的三个分量进入 $v_0$ 中该体段的前三个位置，是多体篇第 2.1 节自由体广义速度的角速度部分；$\mathbf v_{IBo\_I}$ 取给定值，进入后三个位置。两者都是相对 I 的速度，上式只是换基。

## 4. 关节坐标与内变量

### 4.1 单轴关节

回转副 $j$ 的广义位置是绕关节轴的角 $\theta_j$，广义速度是其速率 $\dot\theta_j$；移动副的广义位置是沿关节轴的位移 $d_j$，广义速度是其速率 $\dot d_j$（多体篇第 2.1 节）。四个量都直接取给定值。速率是子坐标系相对父坐标系沿关节轴的相对速率：一个部件经绕自转轴的回转副挂在自转的刚体上并且应当在 I 中不自转时，它的相对速率抵消该刚体的轴向转动率，这一关系由给定值自身满足。

### 4.2 球铰与焊接副

Ball-RPY 球铰的三个广义位置就是给定的三个角 $(\mathrm{roll},\mathrm{pitch},\mathrm{yaw})$，其合成 $R_{FM}=R_z(\mathrm{yaw})R_y(\mathrm{pitch})R_x(\mathrm{roll})$ 按基座第 4.3 节；三个广义速度就是给定的 $\boldsymbol\omega_{FM\_F}$，即子系相对父系的物理角速度，在父系中表达。它不是三个角的时间导数：二者由多体篇第 3.2 节的位形相关映射联系，该映射在 $\cos(\mathrm{pitch})=0$ 处奇异；装配不求这个映射，两组量都按给定值直接写入。焊接副没有广义坐标，子系相对父系的位姿是模型的常量。

### 4.3 内变量与 $z_0$

$z$ 块的每个分量是一个内变量，初值取给定值；每个初值都是独立初始量，此后按所属力律的状态方程演化，方程见定义该内变量的章节。

### 4.4 初值的合成

综合第 3、4 节，

$$
q_0=\Big[\ \{\mathsf q_{IB};\ \mathbf p_{IoBo\_I}\}_{B}\ ;\ \{\theta_j\}\ ;\ \{d_j\}\ ;\ \{(\mathrm{roll},\mathrm{pitch},\mathrm{yaw})\}\ \Big],
\qquad
v_0=\Big[\ \{\boldsymbol\omega_{IB\_I};\ \mathbf v_{IBo\_I}\}_{B}\ ;\ \{\dot\theta_j\}\ ;\ \{\dot d_j\}\ ;\ \{\boldsymbol\omega_{FM\_F}\}\ \Big],
$$

其中花括号表示按名称填入各自的段，段在向量中的位置属于模型，不由本篇规定。$y_0=[q_0;v_0;z_0]$ 与时刻 $t_0=0$ 一起写入一个新的运行上下文，成为时间积分篇第 1.1 节初值问题的初始条件 $y(t_0)=y_0$。

## 5. 配套的非状态量

### 5.1 名义力

每个三向平动元件的名义力 $\mathbf f_0$ 写入运行上下文的参数，而不是状态：它在每次右端求值时被读取，从不被积分，积分器的试算上下文复制同一组值。其数学角色见平动篇第 2.3 节：它是弹性部分在两端原点重合处的值，也是本构中唯一能把无力位形移离原点重合处的项。给定的 $\mathbf f_0$ 因此改变每个平动元件的力—位移关系，而不改变 $y_0$。

### 5.2 重力

装配只给定重力的大小：$\mathbf g_I=g\,\mathbf e_z^I$，$g>0$，方向取 I 的 $+z$（基座第 2.1 节）；多体层本身接受任意常向量（多体篇第 2.4 节）。内变量初值与名义力是在同一个 $g$ 之下求得的一组量，所描述的平衡以模型取这个 $g$ 为前提。$g$ 是模型常量，不属于 $y_0$。

### 5.3 保持输入

保持输入按基座第 5.1 节在相邻两次输入事件之间取常值，不参与积分。它们存放在运行上下文中，没有给定的初始量：新建的上下文里全部为零，此后由输入事件写入。

## 6. 数学性质与适用条件

- **运动学一致性。** $\mathsf q_{IB}$ 是单位四元数，$R_{IB}$ 是真旋转；四元数的整体符号不携带物理内容，$\pm\mathsf q_{IB}$ 给出同一个 $R_{IB}$。$v_0$ 中每个自由体段是在 I 中表达的角速度与原点速度，与多体篇第 2.1 节自由体广义速度的定义相同，$\dot q_0=N(q_0)v_0$ 因此直接有定义，起动时不需要任何投影或归一化。
- **各速度独立给定。** 关节速率与自由体的速度是相互独立的初始量，装配不在它们之间施加任何运动学关系，滚动关系亦然；运动方程中也没有滚动约束，自转与平动从 $t_0$ 起由完整动力学耦合。
- **初始载荷。** 各力律在 $(q_0,v_0,z_0)$ 与名义力下给出起动载荷。由此得到的 $\dot v(t_0)$ 决定初始机械暂态，内变量按各自的状态方程演化。
- **定义域。** $\lVert\mathsf q_{IB}\rVert=1$。球铰的三个角本身没有限制，但 $\cos(\mathrm{pitch})=0$ 使 $N(q)$ 奇异，积分不能从那里起步（多体篇第 3.2 节）。
- **不在 $y_0$ 中的量。** 时刻 $t_0$、名义力与保持输入都在上下文中而不在连续状态中，与基座第 5.1 节一致。

## 7. 源码映射

| 理论对象 | 主要实现 |
|---|---|
| 分组给出的初始量 | `MechanicalAssemblyBlock`，见 [`mechanical_assembly_input.h`](../../../libs/configuration/include/orvd/configuration/mechanical_assembly_input.h) |
| 自由体与移动副的初始量 | `WorldBodyInitialState`、`PrismaticJointInitialState`，见 [`mechanical_initial_state.h`](../../../libs/configuration/include/orvd/configuration/mechanical_initial_state.h) |
| 回转副、球铰、串联内力与名义力的初始量 | `RevoluteJointStartupState`、`BallRpyJointStartupState`、`SeriesSpringViscousDamperForceState`、`PointToPointSeriesSpringBilinearDamperForceState`、`TranslationalSpringDamperNominalForce`，见 [`resolved_startup_state.h`](../../../libs/configuration/include/orvd/configuration/resolved_startup_state.h) |
| $\boldsymbol\omega_{IB\_I}$、关节速率与 $z_0$ 的形成，状态区间的完整覆盖 | `MechanicalInitialState::MakeInitialRuntimeContext`，见 [`assemble_resolved_initial_context.cc`](../../../libs/configuration/src/assemble_resolved_initial_context.cc) |
| 位姿与关节坐标按名称写入 $q_0$ 的各段 | `CalcInitialGeneralizedPositions`，见 [`initial_positions.h`](../../../libs/configuration/include/orvd/configuration/initial_positions.h) |
| 系统与初始上下文的整体装配 | `AssembleMechanicalSystem`，见 [`assemble_mechanical_system.h`](../../../libs/configuration/include/orvd/configuration/assemble_mechanical_system.h) |
| 自由体段内的分量顺序 | `MultibodyModel::GetFreeBodyPositionRange`、`MultibodyModel::GetFreeBodyVelocityRange`，见 [`multibody_model.h`](../../../libs/multibody_model/include/orvd/multibody_model/multibody_model.h) |
| $z$ 块在状态中的位置 | `SystemInstance::internal_state_range`，见 [`system_instance.h`](../../../libs/system_assembly/include/orvd/system_assembly/system_instance.h) |
| $y_0$ 与 $t_0$ 写入运行上下文 | `SystemInstance::SetTimeAndContinuousState`，见 [`system_instance.h`](../../../libs/system_assembly/include/orvd/system_assembly/system_instance.h) |
| 名义力 $\mathbf f_0$ 作为上下文参数 | `SystemInstance::SetNominalForce`，见 [`system_instance.h`](../../../libs/system_assembly/include/orvd/system_assembly/system_instance.h) |
| 保持输入及其写入 | `HeldInputs`、`SystemInstance::SetHeldInputs`，见 [`system_instance.h`](../../../libs/system_assembly/include/orvd/system_assembly/system_instance.h) |
| 重力方向与模型重力常量 | `GravitationalAccelerationInInertial`，见 [`track_inertial_frame.h`](../../../libs/track_geometry/include/orvd/track_geometry/track_inertial_frame.h)；`MultibodyModel::gravity_vector`，见 [`multibody_model.h`](../../../libs/multibody_model/include/orvd/multibody_model/multibody_model.h) |
