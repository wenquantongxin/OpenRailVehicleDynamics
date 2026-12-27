[English](CONTACT_MODEL_ASSEMBLY_AND_WRENCH.en.md)

# 单轮接触模型组装与成对扳手

本篇说明 `WheelRailContactModel` 如何把接触几何、法向力、蠕滑率、Kalker 系数与 FASTSIM 切向力组装成一个车轮—钢轨配对中各接触斑的空间扳手。这条物理链是 ORVD 默认采用的接触理论，下文称默认模型。重点是各物理阶段之间传递什么、钢轨材料参考点 `R` 承担的两种职责、力和力矩如何换点与换基，以及一种接触理论接收和交回哪些物理量；默认模型的有效滚动半径也在本篇定义。

## 1. 五阶段物理链

单个车轮对单根钢轨的接触由五个理论阶段构成：

1. **接触几何**：由轮轨型面和相对位姿得到零个或多个接触斑，以及每个斑的钢轨材料参考点、沿轨面的宽度、重叠面积、纵向弦长、局部半径和轨面自身坡角。
2. **法向接触**：由斑的面积、宽度、纵向弦长和法向接近速度得到法向力 $`N`$、等效穿透 $`\delta_{\mathrm{eq}}`$ 与接触椭圆半轴 $`a`$、$`b`$。
3. **蠕滑率**：由接触坐标系中的相对平动、相对转动及蠕滑参考速度 $`V`$ 的绝对值得到 $`\xi_x`$、$`\xi_y`$ 与 $`\xi_{sp}`$。带符号的 $`V`$ 随三者一同传给切向求解器。
4. **Kalker 系数**：由半轴比 $`a/b`$ 与材料泊松比得到 $`C_{11}`$、$`C_{22}`$、$`C_{23}`$，并由此形成切向局部柔度。
5. **切向接触**：按 $`V`$ 的符号确定行进方向，由 $`N`$、$`a`$、$`b`$、摩擦系数、蠕滑率与局部柔度求得接触坐标系中的 $`F_x`$、$`F_y`$。

随后，组装层把 $`(F_x,F_y,N)`$ 转为轨型系中的力，放置到钢轨材料参考点 `R`，并形成成对扳手。各阶段的内部理论分别见[接触几何](CONTACT_GEOMETRY.md)、[法向接触力](NORMAL_CONTACT_FORCE.md)、[蠕滑率与接触坐标系](CREEPAGE_AND_CONTACT_FRAME.md)、[Kalker 线性蠕滑系数](KALKER_COEFFICIENTS.md)和 [FASTSIM 切向接触](TANGENTIAL_CONTACT_FASTSIM.md)。

## 2. 输入运动学与静止钢轨假设

接触几何只消费轮轨型面的相对位姿标量；力学组装还需要钢轨型面在轨型系 `T` 中的刚体放置，以及轮型面基准点的位置、速度和轮体角速度。载体站位速率与蠕滑参考转速由同一车轮的各斑共用，各斑再按自身的局部滚动半径形成参考速度。不含自旋的轮型面姿态也属于接触输入（第 7.1 节）；默认模型只取它的车轴方向，用于第 7.3 节的有效滚动半径。

在本模型中，钢轨是线路携带的几何约束，不是车辆多体树中具有状态与惯量的刚体。钢轨材料速度因而取零。接触处的相对速度完全由轮刚体运动在指定钢轨材料点处的速度给出。这一假设不表示钢轨动力学效应一般不存在，而是说明它们不属于当前接触元的自由度。

## 3. 钢轨材料参考点 R

几何阶段给出 `R` 在钢轨型面系中的坐标 $`\mathbf r_R=(x_R,Y_R,Z_R)`$：横坐标取重叠区域形心的横坐标，竖坐标取该处未变形轨面的高度，纵向坐标由形心在轮上的纵向坐标、轮站位与径向偏移按位姿摇头和位姿滚转合成，见[接触几何](CONTACT_GEOMETRY.md)第 3.7 节。钢轨型面在轨型系中的放置原点为 $`\mathbf o_c`$、姿态为 $`R_{TT_\ell}`$；后者除轨底坡外还含方向与高低不平顺的两个斜率角、侧滚不平顺，以及载体站位与截面站位两处轨型系之间的姿态差，见[轮轨位姿归约与不平顺输入](WHEEL_RAIL_POSE_REDUCTION.md)第 3.3 节。`R` 在轨型系中的位置向量为

```math
\mathbf x_R=\mathbf o_c+R_{TT_\ell}\,\mathbf r_R.
```

若轮型面基准的位置与速度为 $`\mathbf o_W`$、$`\mathbf v_o`$，轮体实际角速度为 $`\boldsymbol\omega`$，则轮材料在 `R` 处的速度以及相对角速度为

```math
\Delta\mathbf v
=\mathbf v_o+\boldsymbol\omega\times(\mathbf x_R-\mathbf o_W),
\qquad
\Delta\boldsymbol\omega=\boldsymbol\omega.
```

轮型面姿态不含车轮自旋：轴对称型面的几何放置不随自旋改变；自旋包含在 $`\boldsymbol\omega`$ 中并影响材料速度。

`R` 同时承担两种职责。其一，轮、轨材料速度在这一个空间位置上比较，由此得到法向接近速度与蠕滑率。其二，接触力就施加在这一点上，成对扳手关于它取矩。同一个点用于速度与力，接触力的功率就是这一点上的力与相对速度的内积。`R` 是未变形轨面上的点，不是轮面点，也不是压力形心；模型不另设轮侧的力作用点。以未变形轨面上的 `R` 为作用点是默认模型的取法，不是每一种接触理论都如此：其他接触理论可以交回各自的作用点（第 7.2 节）。

## 4. 接触坐标系中的力

接触坐标系 `C` 由钢轨型面系的姿态与斑的 `rail_profile_slope_angle_radians` 合成，其到轨型系的旋转为 $`R_{TC}=R_{TT_\ell}R_x(\alpha_r)`$，见[蠕滑率与接触坐标系](CREEPAGE_AND_CONTACT_FRAME.md)第 2.1 节。同一个接触坐标系用于法向接近速度、蠕滑率和最终力变换，避免三部分采用不同的表面方向。

法向 $`+z_C`$ 指入钢轨，因此钢轨作用于车轮的法向分量为 $`-N`$。接触坐标系与轨型系中的力为

```math
\mathbf f_C=
\begin{bmatrix}F_x\\F_y\\-N\end{bmatrix},
\qquad
\mathbf f_T=R_{TC}\mathbf f_C.
```

默认模型不输出接触斑绕自身法向的直接自旋力矩，所以在作用点 `R` 处取

```math
\mathbf m_R=\mathbf 0.
```

车辆在其他参考点看到的接触力矩来自 $`\mathbf f_T`$ 的力臂，而不是由此处补造一个斑内自旋力矩。斑内直接力矩为零同样只是默认模型的取法：其他接触理论可以在各自的作用点上给出非零力矩（第 7.2 节）。

## 5. 空间扳手代数

### 5.1 换取矩点

空间扳手记为 $`\mathcal W=(\mathbf m,\mathbf f)`$。若它原来关于点 $`\mathbf a`$ 取矩，改为关于点 $`\mathbf b`$ 取矩而表达系不变，则

```math
\mathbf f_b=\mathbf f_a,
\qquad
\mathbf m_b=\mathbf m_a+(\mathbf a-\mathbf b)\times\mathbf f_a.
```

这对应 `TransportWrench`。叉积中的向量从新取矩点指向旧取矩点。

### 5.2 换表达基

若旋转 $`R`$ 把旧表达系中的分量写入新表达系，而取矩点不变，则

```math
\mathbf f'=R\mathbf f,
\qquad
\mathbf m'=R\mathbf m.
```

这对应 `RotateWrench`。换点与换基是不同操作；当旋转还改变点坐标时，二者不能在没有明确几何关系的情况下互换顺序。

### 5.3 成对扳手

`MakePairedContactWrench` 从作用于车轮的一组力矩与力 $`(\mathbf m,\mathbf f)`$ 构造两半相互作用 $`(\mathbf m,\mathbf f)`$ 与 $`(-\mathbf m,-\mathbf f)`$，二者关于同一个点、在同一个表达系中。默认模型以 `R` 为这个点，并取 $`\mathbf m=\mathbf m_R=\mathbf 0`$、$`\mathbf f=\mathbf f_T`$：

```math
\mathcal W_{\mathrm{rail\ on\ wheel}}=(\mathbf 0,\mathbf f_T),
\qquad
\mathcal W_{\mathrm{wheel\ on\ rail}}=(\mathbf 0,-\mathbf f_T).
```

成对存放确保作用与反作用来自同一组数。若两半随后被搬移到不同的参考点，各自新增的力矩必须按各自力臂计算，不能只在一个点取负后假定所有参考点上的力矩仍逐项互消。

## 6. 组装算法

对一次给定轮轨状态，`WheelRailContactModel::Evaluate` 的物理计算顺序可概括为：

```text
patches = contact_geometry(relative_pose)
for each geometric patch:
    x_R = place_rail_reference_point(patch, rail_profile_frame)
    relative_motion = wheel_rigid_motion_at(x_R) - stationary_rail_motion
    frame = contact_frame(rail_profile_frame.rotation, patch.rail_profile_slope_angle)

    v_n = dot(frame.normal, relative_motion.velocity)
    normal = normal_contact(patch.area, patch.arc_width, patch.longitudinal_length, v_n)
    if normal load is not positive: continue

    creepages = contact_creepages(relative_motion, frame, patch.rolling_radius)
    mu = friction_law(creepages)
    (F_x, F_y) = tangential_contact(normal, creepages, mu)

    f_C = (F_x, F_y, -N)
    f_T = frame.rotation * f_C
    emit paired_wrench(point = x_R, force = f_T, direct_moment = 0)
```

法向载荷不为正时不计算切向力，因为没有法向约束就没有库仑摩擦容量；这样的斑不进入结果。多斑情况下，每个斑独立走完以上链条。

## 7. 接触理论的输入与输出

第 1 至 6 节的物理链是一种接触理论；源码把接触理论称为接触求解器，默认模型是其中的 `EecFastsimSolver`。车辆力的装配只依赖接触理论接收和交回的物理量，不依赖它的内部步骤；这些量对任何接触理论相同。它们如何由多体状态形成、交回的载荷如何合成车轮刚体上的扳手，见[轮轨接触力计划的运动学装配](CONTACT_FORCE_PLAN_KINEMATICS.md)。

### 7.1 接收的量

对一个车轮及其钢轨，接触理论接收车轮的侧别和下列各量（`WheelRailContactInput`）：

- 四个位姿标量：位姿滚转 $`\varphi`$、位姿摇头 $`\beta`$、横向偏移 $`d_y`$ 与向上为正的竖向抬升 $`d_z^{\uparrow}`$，在轮型面基准与钢轨型面系之间度量，见[轮轨位姿归约与不平顺输入](WHEEL_RAIL_POSE_REDUCTION.md)第 3.5 节。
- 钢轨型面系在轨型系 `T` 中的原点 $`\mathbf o_c`$ 与姿态 $`R_{TT_\ell}`$。
- 轮型面基准的刚体运动，各量在 `T` 中表达。基准是车轴上该侧标称滚动圆的圆心，位置为 $`\mathbf o_W`$，速度为 $`\mathbf v_o`$；轮型面姿态不含自旋，其三列依次沿周向、车轴方向与径向向下；轮体角速度 $`\boldsymbol\omega`$ 含自旋。
- 载体的带符号站位速率 $`\dot s_c`$（`station_rate_meters_per_second`）与蠕滑参考转速 $`\Omega`$（`creep_reference_rotation_rate_radians_per_second`）。$`\dot s_c`$ 沿站位增加方向为正。刚性轮对的 $`\Omega`$ 取轮对相对轨型系的俯仰率，独立旋转车轮取车轮相对载体绕车轴的转速。两种车轮在前进滚动时均有 $`\Omega<0`$。

`T` 取在载体站位上。输入不含钢轨的速度：钢轨材料静止（第 2 节），$`\mathbf v_o`$ 与 $`\boldsymbol\omega`$ 就是相对钢轨的速度与角速度。

### 7.2 交回的量

接触理论交回零个或多个承载的接触斑。每个斑给出下列各量（`ContactPatchLoad`）：

- 作用点在 `T` 中的位置 $`\mathbf x`$。
- 钢轨作用于车轮的扳手 $`(\mathbf m,\mathbf f)`$，在 `T` 中表达，力矩关于 $`\mathbf x`$ 取。
- 同一个力在该斑接触坐标系中的三个分量：作用于车轮的纵向力 $`F_x`$ 与横向力 $`F_y`$，以及以压为正的法向力 $`N`$。接触法向指入钢轨，钢轨对车轮的法向分量为 $`-N`$，$`\mathbf f`$ 在接触坐标系中的分量即 $`(F_x,F_y,-N)`$。
- 纵向与横向蠕滑率 $`\xi_x`$、$`\xi_y`$。
- 接触坐标系角 $`\alpha_C=\mathop{\mathrm{atan2}}(-n_{T,y},\,n_{T,z})`$，即接触法向 $`\mathbf n_T`$ 在轨型系横截面内的倾角。

默认模型按第 3 至 6 节给出这些量：承载的斑是 $`N>0`$ 的斑，$`\mathbf x=\mathbf x_R`$，$`\mathbf m=\mathbf m_R=\mathbf 0`$，$`\mathbf f=\mathbf f_T`$，即成对扳手中钢轨作用于车轮的一半；$`\xi_x`$、$`\xi_y`$ 以车轮相对钢轨的速度为分子，与 $`\alpha_C`$ 一起按[蠕滑率与接触坐标系](CREEPAGE_AND_CONTACT_FRAME.md)第 3.2 节和第 2.1 节形成。

对每个轮轨接口，车辆力计划把各斑的钢轨作用于车轮扳手从各自的作用点搬移到车轮刚体原点，在载体站位的轨型系中累加，再把总扳手转入惯性系并施加到车轮刚体。钢轨不是多体树中的刚体，因而成对结果中车轮作用于钢轨的一半不作为刚体外力施加。

### 7.3 有效滚动半径

接触理论还对一个车轮的接触输入给出有效滚动半径 $`r_{\mathrm{eff}}`$。它不进入接触力，只用来为起动的车辆确定车轮的转速：车辆以速度 $`v`$ 起动时，由它确定的转速大小为 $`v/r_{\mathrm{eff}}`$。求这个半径时车辆可以仍然静止。

默认模型在恰有一个承载斑时取 `R` 点到车轴的距离：

```math
r_{\mathrm{eff}}=\left\lVert(\mathbf x_R-\mathbf o_W)-\bigl[(\mathbf x_R-\mathbf o_W)\cdot\mathbf a\bigr]\mathbf a\right\rVert,
```

其中 $`\mathbf a`$ 是车轴方向的单位向量，即轮型面姿态的第二列，与第 5.1 节表示取矩点的 $`\mathbf a`$ 无关。没有承载斑或承载斑多于一个时，取型面的标称滚动半径 $`r_0`$。

## 8. 模型范围与近似

该组装继承各阶段的适用条件与非光滑性：接触斑出现、消失或合并；法向力的单边接触；低速蠕滑参考速度约定；Kalker 折线与渐近拼接；FASTSIM 的黏滑切换和自适应条带。组装层不会消除这些特征。

默认模型还作出四项明确取舍：钢轨材料在接触元中静止；斑间不直接弹性耦合；斑内直接自旋力矩为零；接触力施加在未变形轨面上的参考点 `R`，而不是压力形心。钢轨静止来自接触输入本身，输入不含钢轨的速度，对任何接触理论相同；其余三项是默认模型的取法，其他接触理论可以不同。这些量若要进入车辆动力学，需要扩展相应物理阶段，不能从现有成对力扳手中唯一恢复。

## 9. 源码映射

| 理论对象 | 主要实现 |
|---|---|
| 五阶段组装与 `R` 的形成 | `WheelRailContactModel::Evaluate`，见 [`wheel_rail_contact_model.cc`](../../../libs/wheel_rail_contact/src/wheel_rail_contact_model.cc) |
| 逐斑结果 | `WheelRailContactPatchResult`，见 [`wheel_rail_contact_model.h`](../../../libs/wheel_rail_contact/include/orvd/wheel_rail_contact/wheel_rail_contact_model.h) |
| 接触理论接收与交回的量 | `WheelRailContactInput`、`WheelProfileRigidMotion`、`ContactPatchLoad`，见 [`wheel_rail_contact_solver.h`](../../../libs/wheel_rail_contact/include/orvd/wheel_rail_contact/wheel_rail_contact_solver.h) |
| 默认模型交回的量与有效滚动半径 | `EecFastsimSolver::Evaluate`、`EecFastsimSolver::CalcEffectiveRollingRadius`，见 [`eec_fastsim_solver.cc`](../../../libs/wheel_rail_contact/src/eec_fastsim_solver.cc) |
| 接触坐标系与相对运动 | `ContactFrame`、`ContactRelativeMotion`，见 [`contact_creepage.h`](../../../libs/wheel_rail_contact/include/orvd/wheel_rail_contact/contact_creepage.h) |
| 空间扳手换点与换基 | `TransportWrench`、`RotateWrench`，见 [`contact_wrench.cc`](../../../libs/wheel_rail_contact/src/contact_wrench.cc) |
| 成对扳手 | `PairedContactWrench`、`MakePairedContactWrench`，见 [`contact_wrench.h`](../../../libs/wheel_rail_contact/include/orvd/wheel_rail_contact/contact_wrench.h) 与 [`contact_wrench.cc`](../../../libs/wheel_rail_contact/src/contact_wrench.cc) |
| 多斑换点、累加与施加 | `WheelRailContactForcePlan::CalcAppliedForcesImpl`，见 [`wheel_rail_contact_force_plan.cc`](../../../libs/forces/src/wheel_rail_contact_force_plan.cc) |
