[English](ROLL_SPRING_DAMPER_COUPLE.en.md)

# 侧滚弹簧—阻尼力偶

侧滚弹簧—阻尼力偶用来表示抗侧滚扭杆一类装置。它从两端的相对姿态取一个侧滚量，从相对角速度取一个分量，两者线性组合成绕参考端坐标系第一轴的力矩。两个刚体所受的力偶大小相等、方向相反。

本篇给出侧滚量的定义，推导小转角极限，说明有限转动下两个输入的几何含义，并由功率与储能讨论适用范围。两端坐标系、相对运动、扳手与功率关系见[力元连接运动学与空间扳手](FORCE_ELEMENT_KINEMATICS_AND_WRENCHES.md)。

## 1. 对象与记号

### 1.1 两端与作用轴

参考端坐标系 A 与对端坐标系 C 分别固定在刚体 $`\mathcal A`$ 与 $`\mathcal C`$ 上。A 的第一轴为侧滚轴。两端只受力偶，因此只要坐标系的方向不变，改变安装点在各自刚体上的位置就不影响载荷。

### 1.2 记号

两端坐标系、相对运动、扳手与功率的记号沿用《力元连接运动学与空间扳手》。矩阵元和标准基向量的记法见[坐标与记号约定](../CONVENTIONS_AND_NOTATION.md)。

| 记号 | 含义 |
|---|---|
| $`k`$、$`c`$ | 侧滚刚度与侧滚阻尼系数 |
| $`\sigma`$ | 无量纲侧滚量 |
| $`\omega_{rel,A,1}`$ | C 相对 A 的角速度沿 A 第一轴的分量 |
| $`m`$ | 参考端绕侧滚轴所受的力矩 |
| $`\phi`$ | 纯侧滚时的相对转角，或 Z-Y-X 分解中的滚转角 |

### 1.3 侧滚量与转角

纯侧滚时 $`\sigma`$ 等于 $`\sin\phi`$，只有在小转角下才近似等于以弧度计的 $`\phi`$。刚度 $`k`$ 按零转角处的切线刚度以 N·m/rad 计，$`c`$ 以 N·m·s/rad 计。

## 2. 模型与推导

### 2.1 侧滚量与角速度分量

记 $`\mathbf a_i=R_{IA}\mathbf e_i`$ 为 A 的第 $`i`$ 条轴在惯性系 I 中的单位向量。侧滚量定义为相对姿态矩阵 $`R_{AC}=R_{IA}^{\mathsf T}R_{IC}`$ 的第三行第二列元素，即

```math
\sigma=(R_{AC})_{32}=\mathbf e_3^{\mathsf T}R_{AC}\,\mathbf e_2=\mathbf a_3\cdot R_{IC}\mathbf e_2 .
```

它是 C 的第二轴在 A 的第三轴上的投影，因而 $`|\sigma|\le1`$。将两刚体的角速度之差投影到侧滚轴上，得到阻尼所用的角速度分量

```math
\omega_{rel,A,1}=\mathbf e_1\cdot\boldsymbol\omega_{rel,A}=\mathbf a_1\cdot\left(\boldsymbol\omega_C-\boldsymbol\omega_A\right).
```

### 2.2 恢复力矩与阻尼力矩

以绕 A 第一轴的右手方向为正，参考端所受力矩为

```math
m=k\,\sigma+c\,\omega_{rel,A,1},
\qquad
\mathbf m_A=m\,\mathbf e_1 .
```

对端所受力矩在 A 中为 $`-\mathbf m_A`$。以小幅正向侧滚为例，弹性项使两端趋于对齐。若此时两端正在转回平衡位置，$`\omega_{rel,A,1}<0`$，阻尼项就与弹性项反向，阻碍回转。

### 2.3 纯侧滚与小转角极限

设 C 相对 A 只绕侧滚轴转过 $`\phi`$，则

```math
R_{AC}=R_x(\phi)=
\begin{bmatrix}
1&0&0
\\ 0&\cos\phi&-\sin\phi
\\ 0&\sin\phi&\cos\phi
\end{bmatrix},
\qquad
\sigma=(R_{AC})_{32}=\sin\phi .
```

将 $`\dot R_x=\dot\phi\,\mathop{\mathrm{skew}}(\mathbf e_1)R_x`$ 与 $`\dot R_{AC}=\mathop{\mathrm{skew}}(\boldsymbol\omega_{rel,A})R_{AC}`$ 比较，得到

```math
\boldsymbol\omega_{rel,A}=\dot\phi\,\mathbf e_1,
\qquad
\omega_{rel,A,1}=\dot\phi .
```

代入力矩表达式，得到

```math
m=k\sin\phi+c\,\dot\phi .
```

由 $`\sin\phi=\phi-\phi^3/6+O(\phi^5)`$ 可得

```math
m=k\,\phi+c\,\dot\phi+O(\phi^3),
```

即一阶近似下，线性扭转弹簧与黏性扭转阻尼器并联。有限转角下，弹性项的切线刚度为 $`k\cos\phi`$。

### 2.4 有限转动下两个输入的几何含义

在纯侧滚中，两个输入分别是同一转角的正弦和时间导数。几种转动耦合时，两者不再有这种关系。例如，绕 C 自身的第二轴以角速率 $`\dot\beta`$ 转动 C，$`\sigma`$ 不变，却产生沿侧滚轴的相对角速度 $`\dot\beta\,(R_{AC})_{12}`$。对侧滚量求导得

```math
\dot\sigma=\mathbf e_3^{\mathsf T}\mathop{\mathrm{skew}}(\boldsymbol\omega_{rel,A})\,R_{AC}\,\mathbf e_2
=\boldsymbol\omega_{rel,A}\cdot\left(R_{AC}\mathbf e_2\times\mathbf e_3\right)
=(R_{AC})_{22}\,\omega_{rel,A,1}-(R_{AC})_{12}\,\omega_{rel,A,2}.
```

可见 $`\dot\sigma`$ 在纯侧滚时已含因子 $`\cos\phi`$，一般还与相对角速度的第二分量有关。取 $`R_{AC}=R_z(\psi)R_y(\theta)R_x(\phi)`$，用摇头角 $`\psi`$、俯仰角 $`\theta`$ 和滚转角 $`\phi`$ 表示两个输入，得到

```math
\sigma=\sin\phi\cos\theta,
\qquad
\omega_{rel,A,1}=\dot\phi\cos\theta\cos\psi-\dot\theta\sin\psi .
```

因此 $`\omega_{rel,A,1}`$ 一般不等于滚转角的时间导数。它也不是任何姿态角函数的时间导数。假设它是函数 $`\chi(\phi,\theta,\psi)`$ 的时间导数，由于上式没有 $`\dot\psi`$ 项，$`\chi`$ 与 $`\psi`$ 无关；但 $`\dot\phi`$ 与 $`\dot\theta`$ 的系数，即 $`\partial\chi/\partial\phi`$ 与 $`\partial\chi/\partial\theta`$，又随 $`\psi`$ 变化，两者矛盾。力元因此直接以相对角速度为输入，不需要选定一组姿态角。在功率中，与 $`\omega_{rel,A,1}`$ 配对的是绕侧滚轴的力矩 $`m`$，见第 2.6 节。若以姿态角表示运动，力矩的变换见[多体动力学方程](../multibody_dynamics/MULTIBODY_EQUATIONS_OF_MOTION.md)第 3.2 节。

### 2.5 两端的力偶

将参考端所受力偶变换到惯性系，得到

```math
\mathbf m_I=R_{IA}\,\mathbf m_A=m\,\mathbf a_1 .
```

两端的扳手为

```math
\mathcal W_{A_o}^{I}[\mathcal A]=\left(\mathbf m_I,\ \mathbf 0\right),
\qquad
\mathcal W_{C_o}^{I}[\mathcal C]=\left(-\mathbf m_I,\ \mathbf 0\right).
```

合力与合力矩均为零。力偶的轴线方向随 A 转动，对端所受力偶在 C 中为 $`-mR_{AC}^{\mathsf T}\mathbf e_1`$，一般在 C 的三条轴上都有分量。

### 2.6 功率一致性条件

两个力偶传给两刚体的总功率为

```math
\mathcal P=\mathbf m_I\cdot\boldsymbol\omega_A-\mathbf m_I\cdot\boldsymbol\omega_C
=-m\,\mathbf a_1\cdot\boldsymbol\omega_{rel,I}
=-m\,\mathbf e_1\cdot\boldsymbol\omega_{rel,A}
=-m\,\omega_{rel,A,1}.
```

它恰为元件吸收的功率 $`m\,\omega_{rel,A,1}`$ 的相反数，满足《力元连接运动学与空间扳手》第 4.5 节的功率一致性条件。分开弹性项与阻尼项，得到

```math
\mathcal P=-k\,\sigma\,\omega_{rel,A,1}-c\,\omega_{rel,A,1}^{2}.
```

当 $`c\ge0`$ 时，阻尼项对任何运动都不做正功。若改用 $`c\,\dot\sigma`$ 作为阻尼力矩，其功率为 $`-c\,\dot\sigma\,\omega_{rel,A,1}`$，由第 2.4 节可知，这个乘积可正可负。

纯侧滚时，记储能为 $`\mathcal V`$、耗散率为 $`\mathcal D`$，有

```math
-k\sin\phi\,\dot\phi=-\frac{d}{dt}\mathcal V,
\qquad
\mathcal V=k\left(1-\cos\phi\right),
\qquad
\mathcal D=c\,\dot\phi^{2},
```

于是 $`\mathcal P=-\dot{\mathcal V}-\mathcal D`$。这一储能关系在纯侧滚时成立，在一般的耦合转动下未必成立，见第 4 节。

## 3. 计算过程

### 3.1 相对姿态与角速度

由两端姿态求 $`R_{AC}`$，取第三行第二列元素作为 $`\sigma`$。将相对角速度在 A 中表达，取第一分量作为 $`\omega_{rel,A,1}`$。这两个输入都由当前运动确定，无须内变量。

### 3.2 力矩的大小与方向

由 $`m=k\sigma+c\,\omega_{rel,A,1}`$ 得到力矩的代数值，乘以 $`\mathbf a_1`$ 得到 $`\mathbf m_I`$。两个输入都直接由姿态矩阵与角速度求得，不经过转角，故在 $`\sigma=\pm1`$ 处公式不变。

### 3.3 两端的扳手

两端的扳手见第 2.5 节，分别以各自的安装点为作用点。由于没有力，换算到所在刚体的原点时力矩不变。若一端固定在世界上，该端的力偶由世界承受。

## 4. 数学性质与适用条件

刚度与阻尼系数均须有限且非负。相对转动只有纯侧滚时，储能与耗散率都非负，力元无源；一般的耦合转动见下文“耦合转动下的储能”。取 $`k=0`$ 得纯阻尼器，取 $`c=0`$ 得纯弹簧，两者同时为零时没有载荷。

**转角范围。** 弹性力矩的大小不超过 $`k`$。当 $`k>0`$ 且 $`|\phi|\le\pi`$ 时，切线刚度随 $`|\phi|`$ 从 $`k`$ 降至 $`-k`$，在 $`\pi/2`$ 处为零。半周处弹性力矩为零，势能最大，是不稳定平衡位置。$`\phi`$ 与 $`\pi-\phi`$ 的正弦相同，弹性力矩不能区分这两个转角。

因此，若要求弹簧的切线刚度为正，转角应限于 $`|\phi|<\pi/2`$。若还要求近似线性，须有 $`|\phi|\ll1`$，此时恢复力矩相对于线性律的偏差为 $`1-\sin\phi/\phi=\phi^2/6+O(\phi^4)`$。阻尼力矩不受侧滚量上界的限制。

**耦合转动下的储能。** 当 $`k>0`$ 时，纯侧滚的势能不能推广到所有相对姿态。假设存在只依赖相对姿态的势函数 $`\mathcal V`$，则 $`\dot{\mathcal V}=k\,\sigma\,\omega_{rel,A,1}`$。由第 2.4 节，右端没有 $`\dot\psi`$ 项，$`\mathcal V`$ 与 $`\psi`$ 无关；但 $`\dot\phi`$ 的系数 $`k\sin\phi\cos^{2}\theta\cos\psi`$ 随 $`\psi`$ 变化，两者矛盾。因此相对姿态经过耦合转动回到原处时，弹性力矩可以做非零的净功。沿相反方向经过同一组姿态，净功反号，所以总有一个方向使弹性力矩每绕行一周都向两刚体输出能量；绕行足够缓慢时，阻尼的耗散小于这一输出。若相对姿态可以任意变化，$`k>0`$ 的本力元就不是无源的。

仍取纯侧滚的储能 $`\mathcal V=k(1-\cos\phi)`$，以第 2.4 节的姿态角表示，实际弹性功率与 $`-\dot{\mathcal V}`$ 之差为

```math
-k\,\sigma\,\omega_{rel,A,1}+\frac{d}{dt}\mathcal V
=-k\sin\phi\left[\dot\phi\left(\cos^{2}\theta\cos\psi-1\right)-\dot\theta\cos\theta\sin\psi\right],
```

当 $`\theta`$、$`\psi`$ 很小时，括号中的两项分别为 $`O((\theta^2+\psi^2)\dot\phi)`$ 和 $`O(\psi\dot\theta)`$。姿态角的时间导数有界时，两项都随俯仰角与摇头角趋于零而消失，纯侧滚的储能关系近似成立。

**参考端的选择。** 两个输入对任何相对姿态都光滑，没有姿态角的奇异性，但其定义依赖参考端。互换两端后，侧滚量变为 $`(R_{AC})_{23}`$，作用轴变为 $`R_{IC}\mathbf e_1`$。纯侧滚时轴线方向不变，两个输入都反号，作用于各刚体的力偶不变。一般耦合转动下，互换两端会改变模型。

## 5. 源码映射

| 理论对象 | 主要实现 |
|---|---|
| 力元的类型、两端与常数 $`k`$、$`c`$ | `RollSpringDamperCouple`、`RollSpringDamperCoupleParameters`，见 [`vehicle_force_elements.h`](../../../libs/forces/include/orvd/forces/vehicle_force_elements.h) |
| 相对姿态 $`R_{AC}`$、相对角速度 $`\boldsymbol\omega_{rel,A}`$ 与参考端姿态 $`R_{IA}`$ | `CalcRelativeMotion`，见 [`vehicle_force_plan.cc`](../../../libs/forces/src/vehicle_force_plan.cc) |
| 侧滚量 $`\sigma`$、角速度分量 $`\omega_{rel,A,1}`$、力矩 $`m`$ 与惯性系中的力偶 $`\mathbf m_I`$ | `CalcForce`，见 [`vehicle_force_plan.cc`](../../../libs/forces/src/vehicle_force_plan.cc) |
| 作用于两端的扳手 | `VehicleForcePlan::CalcAppliedForces`，见 [`vehicle_force_plan.cc`](../../../libs/forces/src/vehicle_force_plan.cc) |
| 扳手的表示与作用点的体坐标 | `AppliedBodyWrench`、`BodyFixedPoint`，见 [`multibody_applied_forces.h`](../../../libs/multibody_model/include/orvd/multibody_model/multibody_applied_forces.h) |
| 扳手换算到刚体原点后对前向动力学的贡献 | `MultibodyModel::CalcStateTimeDerivatives`，见 [`multibody_model.cc`](../../../libs/multibody_model/src/multibody_model.cc) |
