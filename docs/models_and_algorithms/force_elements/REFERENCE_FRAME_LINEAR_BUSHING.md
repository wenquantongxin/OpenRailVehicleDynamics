[English](REFERENCE_FRAME_LINEAR_BUSHING.en.md)

# 参考坐标系线性衬套

参考坐标系线性衬套用来表示既能承受平动变形、又能阻碍相对转动的柔性连接。名称中的参考坐标系指参考端坐标系，平动刚度、平动阻尼和转动阻尼沿它的三条轴分别给定。相对角速度产生阻尼力偶，相对转角本身不产生弹性力偶。

本篇推导两安装点的扳手，说明参考端的附加力矩与转动阻尼力偶各自的作用，并给出储能与耗散的关系。两端的运动学与功率关系见[力元连接运动学与空间扳手](FORCE_ELEMENT_KINEMATICS_AND_WRENCHES.md)。

## 1. 定义

两端坐标系、相对运动、扳手与功率的记号沿用《力元连接运动学与空间扳手》，矩阵元的记法见[坐标与记号约定](../CONVENTIONS_AND_NOTATION.md)。

参考端坐标系 A 与对端坐标系 C 分别固定在刚体 $`\mathcal A`$ 与 $`\mathcal C`$ 上。两安装点 $`A_o`$、$`C_o`$ 在惯性系 I 中的位置为 $`\mathbf p_A`$、$`\mathbf p_C`$。记两点的速度为 $`\mathbf v_{Ao}`$、$`\mathbf v_{Co}`$，两刚体的角速度为 $`\boldsymbol\omega_A`$、$`\boldsymbol\omega_C`$，都在 I 中表达。令 $`\mathbf d_I=\mathbf p_C-\mathbf p_A`$，将相对位置、相对速度和相对角速度在 A 中表达，得到

```math
\mathbf d_A=R_{IA}^{\mathsf T}(\mathbf p_C-\mathbf p_A),\qquad
\mathbf u_A=\dot{\mathbf d}_A
=R_{IA}^{\mathsf T}
(\mathbf v_{Co}-\mathbf v_{Ao}-\boldsymbol\omega_A\times\mathbf d_I),
```

```math
\boldsymbol\omega_{rel,A}
=R_{IA}^{\mathsf T}(\boldsymbol\omega_C-\boldsymbol\omega_A).
```

各轴的系数在 A 中为常数。下标 $`t`$ 表示平动，$`r`$ 表示转动。三个对角矩阵分别为

```math
K_t=\mathop{\mathrm{diag}}(k_1,k_2,k_3),\qquad
C_t=\mathop{\mathrm{diag}}(c_1,c_2,c_3),\qquad
C_r=\mathop{\mathrm{diag}}(c_{r,1},c_{r,2},c_{r,3}).
```

| 记号 | 含义 |
|---|---|
| $`k_i`$ | 第 $`i`$ 轴的平动刚度，N/m |
| $`c_i`$ | 第 $`i`$ 轴的平动阻尼系数，N·s/m |
| $`c_{r,i}`$ | 绕第 $`i`$ 轴的转动阻尼系数，N·m·s/rad |

所有系数均须有限且非负。参考端所受的力与转动阻尼力偶为

```math
\mathbf f_A=K_t\mathbf d_A+C_t\mathbf u_A,\qquad
\mathbf m_A=C_r\boldsymbol\omega_{rel,A}.
```

平动弹性以两安装点重合为零位，转动阻尼直接取决于相对角速度。

## 2. 载荷与功率的推导

### 2.1 参考端坐标系中的相对速度

平动阻尼以平动变形率为输入。由于 A 随刚体转动，对 $`\mathbf d_A`$ 求导时须同时考虑两点间向量和坐标轴方向的变化，故

```math
\frac{\mathrm d}{\mathrm dt}
\left(R_{IA}^{\mathsf T}\mathbf d_I\right)
=R_{IA}^{\mathsf T}
\left(\dot{\mathbf d}_I-\boldsymbol\omega_A\times\mathbf d_I\right)
=\mathbf u_A.
```

因此须从两安装点的速度之差中减去牵连项 $`\boldsymbol\omega_A\times\mathbf d_I`$，再将结果变换到 A。

### 2.2 两安装点的扳手

将力与阻尼力偶变换到惯性系，记 $`\mathbf f_I=R_{IA}\mathbf f_A`$、$`\mathbf m_I=R_{IA}\mathbf m_A`$。两个安装点所受的力大小相等、方向相反，一般不共线。为平衡这两个力产生的力矩，参考端还须承受附加力矩，故

```math
\mathcal W_{A_o}^{I}[\mathcal A]
=(\mathbf d_I\times\mathbf f_I+\mathbf m_I,\ \mathbf f_I),
\qquad
\mathcal W_{C_o}^{I}[\mathcal C]
=(-\mathbf m_I,\ -\mathbf f_I).
```

两端的阻尼力偶在求合力矩时互相抵消。关于位置为 $`\mathbf x_O`$ 的任意点 O，合力矩为

```math
(\mathbf p_A-\mathbf x_O)\times\mathbf f_I
+\mathbf d_I\times\mathbf f_I+\mathbf m_I
-(\mathbf p_C-\mathbf x_O)\times\mathbf f_I-\mathbf m_I=\mathbf 0.
```

### 2.3 储能与耗散

分别将力与安装点速度、力矩与刚体角速度作内积并求和，得到衬套对两刚体的总功率

```math
\begin{aligned}
\mathcal P
&=\mathbf f_I\cdot(\mathbf v_{Ao}-\mathbf v_{Co})
+\boldsymbol\omega_A\cdot(\mathbf d_I\times\mathbf f_I+\mathbf m_I)
-\boldsymbol\omega_C\cdot\mathbf m_I
\\ &=-\mathbf f_A\cdot\mathbf u_A
-\mathbf m_A\cdot\boldsymbol\omega_{rel,A}.
\end{aligned}
```

第二行表明，附加力矩的功率对应 $`\mathbf u_A`$ 中的牵连项，转动阻尼力偶与相对角速度功率共轭，两者都符合《力元连接运动学与空间扳手》第 4.5 节的功率一致性条件。由于 $`K_t`$ 在 A 中为常对称矩阵，弹性储能及其变化率为

```math
\mathcal V=\tfrac12\mathbf d_A^{\mathsf T}K_t\mathbf d_A,\qquad
\dot{\mathcal V}=\mathbf u_A^{\mathsf T}K_t\mathbf d_A.
```

代入两个阻尼项，得到耗散率和功率平衡式

```math
\mathcal D
=\mathbf u_A^{\mathsf T}C_t\mathbf u_A
+\boldsymbol\omega_{rel,A}^{\mathsf T}C_r\boldsymbol\omega_{rel,A}\ge0,
\qquad
\mathcal P+\dot{\mathcal V}+\mathcal D=0.
```

## 3. 性质与适用条件

两安装点重合时，平动弹性力和附加力矩均为零，平动与转动阻尼仍由相应的相对速度决定。若某一方向的刚度与阻尼均为零，衬套就不沿该方向传力。只要有非零速度分量对应正的阻尼系数，耗散率就为正。

平动变形使衬套储存弹性能，求力时只需当前的相对运动，无须另设内变量。对两端同时施加同一刚体变换，在 A 中表示的力与力偶不变，在惯性系中则随之旋转。互换两端会改变系数所依附的坐标系、牵连项和附加力矩的作用端，一般会改变载荷。

## 4. 源码映射

| 理论对象 | 实现 |
|---|---|
| 力元的类型、两端与三组对角系数 | `ReferenceFrameLinearBushing`、`ReferenceFrameLinearBushingParameters`，见 [vehicle_force_elements.h](../../../libs/forces/include/orvd/forces/vehicle_force_elements.h) |
| 两端的相对运动 | `CalcRelativeMotion`，见 [vehicle_force_plan.cc](../../../libs/forces/src/vehicle_force_plan.cc) |
| 参考端坐标系中的力 $`\mathbf f_A`$ 与惯性系中的阻尼力偶 $`\mathbf m_I`$ | `CalcForce`，见 [vehicle_force_plan.cc](../../../libs/forces/src/vehicle_force_plan.cc) |
| 惯性系中的力、参考端的附加力矩与两端的扳手 | `VehicleForcePlan::CalcAppliedForces`，见 [vehicle_force_plan.cc](../../../libs/forces/src/vehicle_force_plan.cc) |
