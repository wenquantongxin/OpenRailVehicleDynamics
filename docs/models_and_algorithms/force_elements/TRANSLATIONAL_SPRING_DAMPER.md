[English](TRANSLATIONAL_SPRING_DAMPER.en.md)

# 三向平动弹簧—阻尼力元

三向平动弹簧—阻尼力元用来表示三个方向上的刚度和阻尼可以各不相同的连接，例如车辆悬挂中纵向、横向与垂向特性不同的弹性支承。每个方向上，弹簧与黏性阻尼器并联。三个方向随参考端坐标系转动。

本篇从各轴的变形出发，说明名义力与弹簧零力位置的关系，推导两端的扳手、储能与耗散，并讨论参考端转动对载荷的影响。两端的运动学与功率关系见[力元连接运动学与空间扳手](FORCE_ELEMENT_KINEMATICS_AND_WRENCHES.md)。

## 1. 对象与记号

### 1.1 安装点与作用方向

参考端坐标系 A 与对端坐标系 C 的原点分别为安装点 $`A_o`$ 与 $`C_o`$。两点在惯性系 I 中的位置为 $`\mathbf p_A,\mathbf p_C`$，由 $`A_o`$ 指向 $`C_o`$ 的向量为 $`\mathbf d_I=\mathbf p_C-\mathbf p_A`$。沿 A 的三个轴分解这个向量，就得到三对弹簧与阻尼器各自的变形。

### 1.2 记号

两端坐标系、相对运动、扳手与功率的记号沿用《力元连接运动学与空间扳手》。矩阵元和标准基向量的记法见[坐标与记号约定](../CONVENTIONS_AND_NOTATION.md)。

| 记号 | 含义 |
|---|---|
| $`\mathbf k=(k_1,k_2,k_3)`$、$`\mathbf c=(c_1,c_2,c_3)`$ | 各轴的刚度（N/m）与阻尼系数（N·s/m） |
| $`\mathbf f_0`$ | 在 A 中表达的名义力（N） |
| $`\mathbf f_A^{\mathrm{el}},\mathbf f_A^{\mathrm d}`$ | 参考端所受力的弹性部分与阻尼部分 |
| $`\mathbf d_{0,A}`$ | 弹性力为零时的相对位置（m） |
| $`\mathop{\mathrm{diag}}(\mathbf k)`$ | 以 $`k_i`$ 为对角元的对角矩阵 |

### 1.3 力的正号与下标

$`\mathbf f_A`$ 与 $`\mathbf f_I`$ 表示参考端所受的同一个力，末下标指明表达系。$`f_{A,i}>0`$ 表示参考端沿 A 的第 $`i`$ 轴正向受力。$`\mathbf f_0`$ 的下标 0 标记名义值，三个分量 $`f_{0,i}`$ 始终在 A 中给定。

## 2. 模型与推导

### 2.1 变形与变形率

设 $`R_{IA}`$ 为 A 相对 I 的旋转矩阵，$`\mathbf v_{Ao},\mathbf v_{Co}`$ 为两安装点的速度，$`\boldsymbol\omega_A`$ 为 A 的角速度，速度与角速度均在 I 中表达。将相对位置投影到 A 的各轴上，再对时间求导，得到

```math
\mathbf d_A=R_{IA}^{\mathsf T}\left(\mathbf p_C-\mathbf p_A\right),
\qquad
\mathbf u_A=R_{IA}^{\mathsf T}\left(\mathbf v_{Co}-\mathbf v_{Ao}-\boldsymbol\omega_A\times\mathbf d_I\right)=\dot{\mathbf d}_A.
```

变形的零点取在两安装点重合处。即使两点在空间中的间距不变，A 的转动也可能改变各轴的变形。减去牵连项 $`\boldsymbol\omega_A\times\mathbf d_I`$，才得到对端安装点相对参考端坐标系的速度。它在 A 中的分量正是各轴的变形率。

### 2.2 并联本构律

每个轴上的弹簧和阻尼器经历相同的位移，二者的力相加。计入名义力后，参考端所受的力为

```math
\mathbf f_A=\mathbf k\circ\mathbf d_A+\mathbf c\circ\mathbf u_A+\mathbf f_0,
\qquad
f_{A,i}=k_i\,d_{A,i}+c_i\,u_{A,i}+f_{0,i},
\quad i=1,2,3.
```

其中 $`\circ`$ 表示逐分量乘积。给定名义力后，第 $`i`$ 轴的力只与该轴的位移和速度有关。将与速度无关的两项归入弹性力，得

```math
\mathbf f_A=\mathbf f_A^{\mathrm{el}}+\mathbf f_A^{\mathrm{d}},
\qquad
\mathbf f_A^{\mathrm{el}}=\mathbf k\circ\mathbf d_A+\mathbf f_0,
\qquad
\mathbf f_A^{\mathrm{d}}=\mathbf c\circ\mathbf u_A.
```

例如，当 $`d_{A,i}>0`$ 且 $`u_{A,i}<0`$ 时，位移项 $`k_i d_{A,i}`$ 非负，阻尼项 $`c_i u_{A,i}`$ 非正。参考端实际受力的方向取决于这两项与名义力之和的符号。

### 2.3 名义力与零力位置

两安装点重合且相对静止时，参考端所受的力就是 $`\mathbf f_0`$。名义力对每个元件分别给定，在 A 中保持不变，给定的方式见[起动状态装配](../multibody_dynamics/STARTUP_STATE_ASSEMBLY.md)第 5.1 节。刚度为正的轴上的分量也可以由预载求解确定，使车辆在给定位姿上从静止释放时的加速度尽可能小，见[预载与起动状态的求解](../multibody_dynamics/PRELOAD_AND_RUNNING_START.md)第 3 节。在刚度为正的轴上，给定名义力等价于规定弹性力为零的相对位置：

```math
d_{0,A,i}=-\frac{f_{0,i}}{k_i},
\qquad
k_i\,d_{A,i}+f_{0,i}=k_i\left(d_{A,i}-d_{0,A,i}\right),
\qquad k_i>0.
```

三轴刚度都为正时，弹性力只在 $`\mathbf d_{0,A}=-\mathop{\mathrm{diag}}(\mathbf k)^{-1}\mathbf f_0`$ 处为零。若 $`k_i=0`$，该轴的弹性力恒为 $`f_{0,i}`$，不随位移改变。

### 2.4 两安装点的力与附加力矩

三个方向的力合成后一般不沿两安装点的连线。大小相等、方向相反的两个力若分别作用于两安装点，就会留下一个合力矩。为使两端的扳手关于同一点互相抵消，参考端还须承受附加力矩。以 $`\mathcal A,\mathcal C`$ 表示两端所在的刚体，力矩分别关于各自的安装点计算，得

```math
\mathbf f_I=R_{IA}\mathbf f_A,
\qquad
\mathcal W_{A_o}^{I}[\mathcal A]=\left(\mathbf d_I\times\mathbf f_I,\ \mathbf f_I\right),
\qquad
\mathcal W_{C_o}^{I}[\mathcal C]=\left(\mathbf 0,\ -\mathbf f_I\right).
```

附加力矩在 A 中为 $`\mathbf d_A\times\mathbf f_A`$。当两点重合、力为零或力沿连线作用时，它为零。附加力矩全部作用于参考端的理由见《力元连接运动学与空间扳手》第 3.2 节。

### 2.5 功率一致性条件

两端扳手对两刚体的总功率为

```math
\mathcal P
=\mathbf f_I\cdot\mathbf v_{Ao}+\left(\mathbf d_I\times\mathbf f_I\right)\cdot\boldsymbol\omega_A-\mathbf f_I\cdot\mathbf v_{Co}
=-\mathbf f_I\cdot\left(\mathbf v_{Co}-\mathbf v_{Ao}-\boldsymbol\omega_A\times\mathbf d_I\right)
=-\mathbf f_A\cdot\mathbf u_A.
```

它等于参考端所受的力与变形率的负内积，满足《力元连接运动学与空间扳手》第 4.5 节的功率一致性条件。其中附加力矩的功率恰好对应牵连项，略去附加力矩，这一关系一般就不成立。若保留附加力矩，却以两安装点的速度之差计算阻尼力，这一关系仍然成立，但阻尼力的功率一般不等于 $`-\sum_i c_i u_{A,i}^2`$，甚至可能为正。

### 2.6 储能、耗散与无源性

代入本构律，得到

```math
\mathcal P=-\mathbf u_A\cdot\left(\mathbf k\circ\mathbf d_A\right)-\mathbf f_0\cdot\mathbf u_A-\mathbf u_A\cdot\left(\mathbf c\circ\mathbf u_A\right).
```

前两项来自弹性力，末项来自阻尼力。定义储能与耗散率为

```math
\mathcal V(\mathbf d_A)=\tfrac12\,\mathbf d_A\cdot\left(\mathbf k\circ\mathbf d_A\right)+\mathbf f_0\cdot\mathbf d_A
=\sum_{i=1}^{3}\left(\tfrac12\,k_i\,d_{A,i}^2+f_{0,i}\,d_{A,i}\right),
\qquad
\mathcal D(\mathbf u_A)=\mathbf u_A\cdot\left(\mathbf c\circ\mathbf u_A\right)=\sum_{i=1}^{3}c_i\,u_{A,i}^2.
```

由于 $`\mathbf u_A=\dot{\mathbf d}_A`$，弹性力对两刚体的功率为 $`-\dot{\mathcal V}`$。在时间区间 $`[t_0,t_1]`$ 上积分，得

```math
\mathcal P=-\dot{\mathcal V}-\mathcal D,
\qquad
\int_{t_0}^{t_1}\mathcal P\,dt
=\mathcal V\!\left(\mathbf d_A(t_0)\right)-\mathcal V\!\left(\mathbf d_A(t_1)\right)-\int_{t_0}^{t_1}\mathcal D\,dt.
```

**可提取的功。** 各轴阻尼系数非负时，$`\mathcal D\ge0`$，力元对两刚体做的功不超过储能的减少量。要使给定初态下可提取的功有上界，还须使储能有下界。三轴刚度均为正时，配方得

```math
\mathcal V(\mathbf d_A)=\tfrac12\sum_{i=1}^{3}k_i\left(d_{A,i}-d_{0,A,i}\right)^2-\tfrac12\sum_{i=1}^{3}\frac{f_{0,i}^2}{k_i},
```

故储能在 $`\mathbf d_{0,A}`$ 处最小。若有零刚度轴，且各轴的位移可以独立地取任意实数，无源性就要求这些轴的名义力分量都为零。否则势能中有无下界的线性项，沿相应方向缓慢移动就能提取任意多的功。满足这一要求时，将储能的最小值选为零，非负的储能为 $`\tfrac12\sum_{k_i>0}k_i(d_{A,i}-d_{0,A,i})^2`$。

**由储能求扳手。** 给两安装点以虚位移 $`\delta\mathbf p_A,\delta\mathbf p_C`$，给参考端以虚转动 $`\delta\boldsymbol\theta_A`$，均在惯性系中表达。相对位置在 A 中的变分还包含坐标轴转动的贡献，即

```math
\delta\mathbf d_A=R_{IA}^{\mathsf T}\left(\delta\mathbf p_C-\delta\mathbf p_A-\delta\boldsymbol\theta_A\times\mathbf d_I\right),
```

其中虚转动项对虚功也有贡献。记 $`\mathbf f_I^{\mathrm{el}}=R_{IA}\mathbf f_A^{\mathrm{el}}`$，利用混合积的循环对称性，得到弹性力的虚功

```math
-\delta\mathcal V=-\mathbf f_A^{\mathrm{el}}\cdot\delta\mathbf d_A
=\mathbf f_I^{\mathrm{el}}\cdot\delta\mathbf p_A+\left(\mathbf d_I\times\mathbf f_I^{\mathrm{el}}\right)\cdot\delta\boldsymbol\theta_A-\mathbf f_I^{\mathrm{el}}\cdot\delta\mathbf p_C.
```

两个虚位移的系数正是作用于两安装点的力。保持两安装点不动而转动 A，弹性变形仍可能改变，虚转动的系数就是相应的附加力矩。单独转动 C 不改变变形，故对端没有相应的力矩。阻尼力按同一方式施加，对两刚体的功率为 $`-\mathcal D`$。

### 2.7 惯性系中的刚度与阻尼

将本构律变换到惯性系，记 $`\mathbf u_I=R_{IA}\mathbf u_A`$，得

```math
\mathbf f_I=R_{IA}\mathop{\mathrm{diag}}(\mathbf k)R_{IA}^{\mathsf T}\,\mathbf d_I+R_{IA}\mathop{\mathrm{diag}}(\mathbf c)R_{IA}^{\mathsf T}\,\mathbf u_I+R_{IA}\mathbf f_0.
```

两个系数矩阵都对称，沿主方向 $`R_{IA}\mathbf e_i`$ 的特征值分别为 $`k_i`$ 和 $`c_i`$。因此，主方向随 A 转动，名义力在空间中的方向也随之改变。即使两安装点的位置不变，转动 A 一般也会改变弹性力。

若把同一个刚度矩阵改在 C 中表达，得到 $`R_{CA}\mathop{\mathrm{diag}}(\mathbf k)R_{CA}^{\mathsf T}`$，其中 $`R_{CA}`$ 把 A 中的分量变换到 C。这个矩阵一般不再对角。若直接交换两端并沿用各轴系数，还会改变牵连项所用的角速度和承受附加力矩的刚体。

### 2.8 特例

**纯弹簧与纯阻尼。** 当 $`\mathbf c=\mathbf 0`$ 时，$`\mathcal P=-\dot{\mathcal V}`$，力元保守。当 $`\mathbf k=\mathbf f_0=\mathbf 0`$ 时，$`\mathcal P=-\mathcal D\le0`$。纯阻尼仍可阻碍垂直于连线的相对运动，并产生附加力矩。

**单轴作用。** 若只有第 $`j`$ 轴的刚度 $`k_j`$、阻尼系数 $`c_j`$ 与名义力 $`f_{0,j}`$ 可以非零，则

```math
\mathbf f_A=\left(k_j\,d_{A,j}+c_j\,u_{A,j}+f_{0,j}\right)\mathbf e_j,
\qquad
\mathbf d_I\times\mathbf f_I=\left(k_j\,d_{A,j}+c_j\,u_{A,j}+f_{0,j}\right)R_{IA}\left(\mathbf d_A\times\mathbf e_j\right).
```

力沿所选的坐标轴。只要力不为零，且过 $`C_o`$ 的作用线不经过 $`A_o`$，参考端就有附加力矩。

**各向同性。** 取 $`k_1=k_2=k_3`$、$`c_1=c_2=c_3`$，两个系数矩阵均为单位矩阵的倍数，故

```math
\mathbf f_I=k_1\,\mathbf d_I+c_1\,\mathbf u_I+R_{IA}\mathbf f_0.
```

若再令 $`c_1=0`$、$`\mathbf f_0=\mathbf 0`$，便得到自然长度为零的中心弹簧，储能为 $`\tfrac12 k_1\lVert\mathbf d_I\rVert^2`$，附加力矩恒为零。这是对任意位移和速度都只沿连线施力的唯一情形。各向同性阻尼所用的速度 $`\mathbf u_I`$ 仍须减去牵连项，并且可以有垂直于连线的分量。

## 3. 计算过程

### 3.1 相对运动

已知两安装点的位置与速度、参考端的姿态与角速度，按第 2.1 节求 $`\mathbf d_A,\mathbf u_A`$。对端的姿态与角速度不单独进入本构律。

### 3.2 参考端的力

沿每个轴将位移项、阻尼项与名义力相加，得到 $`\mathbf f_A`$。名义力在运动中保持给定值，本力元没有内变量。

### 3.3 两端的扳手

按第 2.4 节将力变换到惯性系，求参考端的附加力矩。各扳手的力矩由安装点换算到所在刚体的原点，计入前向动力学。若一端固定在世界上，该端的载荷由世界承受。

## 4. 数学性质与适用条件

各轴的刚度与阻尼系数须为有限非负数，名义力须有限。负刚度会使势能沿相应轴无下界，负阻尼则能向系统供能。零刚度轴上允许有名义力，其对无源性的影响见第 2.6 节。

本构律是相对位置与相对速度的光滑仿射函数。两安装点重合时，力仍为 $`\mathbf c\circ\mathbf u_A+\mathbf f_0`$，附加力矩为零。两端须为不同的坐标系，若同在一个刚体上，相对位置保持不变，两端载荷对该刚体的合力与合力矩均为零。

在 A 中，力对位移和速度的偏导数分别是常矩阵 $`\mathop{\mathrm{diag}}(\mathbf k)`$ 与 $`\mathop{\mathrm{diag}}(\mathbf c)`$。在系统的广义坐标中，主方向和力臂却随位形变化，故切线刚度一般含有几何刚度项。除第 2.8 节所述的自然长度为零的中心弹簧外，本力元一般还传递垂直于两安装点连线的力。若实际连接只沿连线传力，且力由两点的距离及其变化率决定，宜选用相应的点对点力元。

## 5. 源码映射

| 理论对象 | 主要实现 |
|---|---|
| 力元的类型、两端与各轴的刚度和阻尼 | `TranslationalSpringDamper`、`TranslationalSpringDamperParameters`，见 [`vehicle_force_elements.h`](../../../libs/forces/include/orvd/forces/vehicle_force_elements.h) |
| 相对位置、相对速度与参考端姿态 | `CalcRelativeMotion`，见 [`vehicle_force_plan.cc`](../../../libs/forces/src/vehicle_force_plan.cc) |
| 对端坐标系相对参考端坐标系的速度与角速度 | `MultibodyModel::CalcFrameSpatialVelocityRelativeToFrameExpressedInFrame`，见 [`multibody_model.h`](../../../libs/multibody_model/include/orvd/multibody_model/multibody_model.h) |
| 参考端所受的力 $`\mathbf f_A`$ | `CalcForce`，见 [`vehicle_force_plan.cc`](../../../libs/forces/src/vehicle_force_plan.cc) |
| 惯性系中的力、参考端的附加力矩与两端的扳手 | `VehicleForcePlan::CalcAppliedForces`，见 [`vehicle_force_plan.cc`](../../../libs/forces/src/vehicle_force_plan.cc) |
| 每个元件的名义力 $`\mathbf f_0`$ | `SystemInstance::SetNominalForce`，见 [`system_instance.h`](../../../libs/system_assembly/include/orvd/system_assembly/system_instance.h) |
| 扳手的表示与作用点的体坐标 | `AppliedBodyWrench`、`BodyFixedPoint`，见 [`multibody_applied_forces.h`](../../../libs/multibody_model/include/orvd/multibody_model/multibody_applied_forces.h) |
| 扳手换算到刚体原点后对前向动力学的贡献 | `MultibodyModel::CalcStateTimeDerivatives`，见 [`multibody_model.cc`](../../../libs/multibody_model/src/multibody_model.cc) |
