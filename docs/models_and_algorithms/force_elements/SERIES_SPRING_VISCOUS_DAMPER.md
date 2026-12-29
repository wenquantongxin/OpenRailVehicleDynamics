[English](SERIES_SPRING_VISCOUS_DAMPER.en.md)

# 串联弹簧—黏性阻尼力元

黏性阻尼器的安装件有一定柔度时，可用一根线性弹簧与阻尼器串联来表示。两者传递相同的力，伸长却可以彼此补偿。因此即使两端的相对位置保持不变，弹簧也能逐渐回缩，内力随之松弛。

本篇从串联条件推导内力方程，求阶跃和正弦激励下的响应，并由两端的扳手说明储能与耗散。两端的运动学与功率关系见[力元连接运动学与空间扳手](FORCE_ELEMENT_KINEMATICS_AND_WRENCHES.md)。

## 1. 对象与记号

### 1.1 作用轴与内力

参考端坐标系 A 与对端坐标系 C 分别固定在刚体 $`\mathcal A`$ 与 $`\mathcal C`$ 上。力沿 A 的第 $`j`$ 轴作用，$`j=1,2,3`$ 依次为 A 的 x、y、z 轴，即纵向、横向、垂向作用轴。内力 $`F`$ 为正时，参考端沿该轴正向受力，对端沿反向受力。

### 1.2 记号

两端坐标系、相对运动、扳手与功率的记号沿用《力元连接运动学与空间扳手》。矩阵元和标准基向量的记法见[坐标与记号约定](../CONVENTIONS_AND_NOTATION.md)。

| 记号 | 含义 |
|---|---|
| $`k`$、$`c`$ | 弹簧刚度与黏性阻尼系数 |
| $`\delta_k`$、$`\delta_c`$ | 弹簧与阻尼器各自的伸长 |
| $`u`$ | 沿作用轴的总伸长速度 |
| $`F`$、$`F(t_0)`$ | 串联内力及其在初始时刻 $`t_0`$ 的值 |
| $`\tau_{\mathrm r}`$ | 松弛时间 |

### 1.3 内力的初值

初始内力 $`F(t_0)`$ 确定弹簧的初始伸长 $`F(t_0)/k`$，此后内力 $`F`$ 随运动变化。$`F(t_0)`$ 只是内力方程的初值，与三向平动弹簧—阻尼力元的名义力不同，后者是弹性力中在参考端坐标系内保持不变的一项。

## 2. 模型与推导

### 2.1 由串联条件到 Maxwell 松弛方程

弹簧与阻尼器传递同一个力，两者的伸长速度之和等于元件的总伸长速度，故

```math
F=k\,\delta_k,
\qquad
F=c\,\dot\delta_c,
\qquad
\dot\delta_k+\dot\delta_c=u.
```

对第一式求导，由后两式消去阻尼器的伸长速度，得

```math
\dot F=k\,\dot\delta_k=k\left(u-\dot\delta_c\right)=k\left(u-\frac{F}{c}\right),
```

即 Maxwell 松弛方程（[Maxwell, 1867](https://doi.org/10.1098/rstl.1867.0004)）：

```math
\dot F=k\,u-\frac{k}{c}\,F.
```

引入松弛时间

```math
\tau_{\mathrm r}=\frac{c}{k},
```

得到 $`\tau_{\mathrm r}\dot F+F=c\,u`$。两端的运动只给定总伸长速度，不能确定伸长在弹簧与阻尼器之间的分配。取 $`F`$ 为内变量，就能由 $`F/k`$ 得到弹簧的伸长，由 $`F/c`$ 得到阻尼器的伸长速度，无须另求阻尼器的伸长。

### 2.2 沿作用轴的伸长速度

设从参考端安装点 $`A_o`$ 指向对端安装点 $`C_o`$ 的向量在惯性系 I 与 A 中分别为 $`\mathbf d_I`$ 和 $`\mathbf d_A`$，则 $`u=\mathbf e_j^{\mathsf T}\dot{\mathbf d}_A=\mathbf e_j^{\mathsf T}\mathbf u_A`$。由于作用轴随 A 转动，$`u`$ 是两安装点的绝对速度之差减去牵连项 $`\boldsymbol\omega_A\times\mathbf d_I`$ 后沿作用轴的分量。

### 2.3 解析响应

给定初始内力 $`F(t_0)`$，对任意可积的速度输入 $`u`$，常数变易法给出

```math
F(t)=F(t_0)\,e^{-(t-t_0)/\tau_{\mathrm r}}+k\int_{t_0}^{t}e^{-(t-\sigma)/\tau_{\mathrm r}}\,u(\sigma)\,d\sigma.
```

松弛函数 $`k\,e^{-t/\tau_{\mathrm r}}`$ 决定过去的速度对当前内力的贡献。下列三种激励分别揭示力的松弛、稳态值和频率特性。

**位移阶跃。** 这是速度输入趋于脉冲的极限情形。设阶跃前的内力为 $`F_0`$。若在 $`t=0`$ 总伸长瞬时增加 $`\Delta`$，随后保持不变，则在内力有限的条件下，阻尼器的伸长来不及改变。弹簧承受全部增量，内力从 $`F_0`$ 跳至 $`F_0+k\Delta`$，随后衰减至零，满足

```math
F(t)=\left(F_0+k\,\Delta\right)e^{-t/\tau_{\mathrm r}},\qquad t>0.
```

**速度阶跃。** 若从 $`t=0`$ 起保持 $`u=u_0`$，且 $`F(0)=F_0`$，则

```math
F(t)=c\,u_0+\left(F_0-c\,u_0\right)e^{-t/\tau_{\mathrm r}},\qquad t\ge0.
```

从零内力起步时，初始斜率为 $`k\,u_0`$，与弹簧单独作用时相同。经过松弛，内力趋于阻尼器在这一速度下的力 $`c\,u_0`$。

**正弦稳态。** 对于 $`u(t)=\hat u\sin\omega t`$，暂态消失后

```math
F(t)=\frac{c\,\hat u}{1+(\omega\tau_{\mathrm r})^2}\left(\sin\omega t-\omega\tau_{\mathrm r}\cos\omega t\right)
=\frac{c\,\hat u}{\sqrt{1+(\omega\tau_{\mathrm r})^2}}\,\sin\left(\omega t-\vartheta\right),
\qquad
\tan\vartheta=\omega\tau_{\mathrm r},
```

其中 $`0\le\vartheta<\pi/2`$ 为力相对速度的相位滞后。力与速度的复振幅之比为 $`c/(1+\mathrm i\omega\tau_{\mathrm r})`$。乘以 $`\mathrm i\omega`$ 得力与位移的复振幅之比，即复刚度

```math
k^*(\omega)=\frac{\mathrm i\omega c}{1+\mathrm i\omega\tau_{\mathrm r}}
=k\,\frac{(\omega\tau_{\mathrm r})^2}{1+(\omega\tau_{\mathrm r})^2}
+\mathrm i\,k\,\frac{\omega\tau_{\mathrm r}}{1+(\omega\tau_{\mathrm r})^2}.
```

随频率升高，实部即储能刚度从零趋于 $`k`$，虚部即损耗刚度在 $`\omega\tau_{\mathrm r}=1`$ 处达到最大值 $`k/2`$。低频下元件的响应接近阻尼系数为 $`c`$ 的阻尼器，高频下则接近刚度为 $`k`$ 的弹簧。一个周期内的平均耗散功率为

```math
\bar{\mathcal D}=\frac{c\,\hat u^2}{2\left(1+(\omega\tau_{\mathrm r})^2\right)}.
```

### 2.4 两端的力与参考端的附加力矩

参考端所受的力分别在 A 与惯性系 I 中表示为

```math
\mathbf f_A=F\,\mathbf e_j,
\qquad
\mathbf f_I=R_{IA}\mathbf f_A=F\,R_{IA}\mathbf e_j.
```

两安装点 $`A_o`$、$`C_o`$ 所受的力大小相等、方向相反。为使合力矩为零，参考端还须承受附加力矩 $`\mathbf d_I\times\mathbf f_I`$，故

```math
\mathcal W_{A_o}^{I}[\mathcal A]=\left(\mathbf d_I\times\mathbf f_I,\ \mathbf f_I\right),
\qquad
\mathcal W_{C_o}^{I}[\mathcal C]=\left(\mathbf 0,\ -\mathbf f_I\right).
```

附加力矩垂直于作用轴，其大小等于 $`|F|`$ 乘以两安装点连线在垂直于作用轴的平面上的投影长度。

### 2.5 功率一致性条件、储能与耗散

计入附加力矩后，两端扳手对两刚体的总功率为 $`-\mathbf f_A\cdot\mathbf u_A`$，即

```math
\mathcal P=-F\,\mathbf e_j^{\mathsf T}\mathbf u_A=-F\,u.
```

这与元件吸收的功率 $`F\,u`$ 互为相反数，满足《力元连接运动学与空间扳手》第 4.5 节的功率一致性条件。附加力矩的功率恰好对应伸长速度中的牵连项。按串联条件分解吸收的功率，得到

```math
F\,u=F\dot\delta_k+F\dot\delta_c
=k\,\delta_k\dot\delta_k+c\,\dot\delta_c^{\,2}
=\frac{d}{dt}\left(\frac{F^2}{2k}\right)+\frac{F^2}{c}.
```

定义储能和耗散率

```math
\mathcal V=\frac{F^2}{2k},
\qquad
\mathcal D=\frac{F^2}{c}=c\,\dot\delta_c^{\,2},
```

便有

```math
-\mathcal P=\dot{\mathcal V}+\mathcal D.
```

由于 $`\mathcal V`$ 和 $`\mathcal D`$ 非负，元件向两刚体净输出的能量不超过弹簧的初始储能 $`F(t_0)^2/(2k)`$。元件因而无源。

## 3. 计算过程

### 3.1 运动输入

由两端的相对运动求 $`u`$。参考端姿态 $`R_{IA}`$ 确定力的方向，两安装点的相对位置 $`\mathbf d_I`$ 确定力臂。

### 3.2 内力与内力导数

给定当前内力 $`F`$，由 $`u`$ 求内力导数

```math
\dot F=k\,u-\frac{k}{c}\,F,
```

而此刻的力为 $`\mathbf f_A=F\mathbf e_j`$。载荷不依赖 $`\dot F`$，内力方程也不需要先求两端的扳手，两者之间没有代数环。

### 3.3 两端的扳手

将 $`\mathbf f_A`$ 变换到惯性系。以安装点为取矩点，参考端受力 $`\mathbf f_I`$ 和附加力矩 $`\mathbf d_I\times\mathbf f_I`$，对端只受力 $`-\mathbf f_I`$。

### 3.4 内力与多体运动的耦合

每个元件的 $`F`$ 是内变量 $`z`$ 的一个分量，单位为 N。它通过两端的扳手影响加速度，运动又通过 $`u`$ 改变 $`\dot F`$，因而内力与广义坐标、广义速度一同积分。除初始位形与速度外，还须对每个元件分别给定初始内力。

## 4. 数学性质与适用条件

**参数与极限。** $`k`$、$`c`$ 须有限且为正，$`k/c`$ 须有限。任一参数为零时，串联元件不能维持非零内力。固定 $`c`$ 令 $`k\to\infty`$，对光滑输入，初始暂态消失后 $`F`$ 趋于 $`c\,u`$。固定 $`k`$ 令 $`c\to\infty`$，阻尼器的伸长不再改变，内力增量等于 $`k`$ 乘以总伸长增量。

**初值与静载。** 内力方程对 $`u`$ 和 $`F`$ 线性，输入与初值的响应可叠加。伸长速度恒为 $`u_0`$ 时，稳态内力为 $`c\,u_0`$。若初始内力等于稳态值，内力保持不变；否则，内力与稳态值之差按指数衰减。静止时稳态内力为零，静载须由其他元件或约束承担。

**连续性与时间尺度。** 对可积输入，内力连续。输入连续时，内力连续可微。速度的有限跳变只改变内力的斜率。孤立内力方程的特征值 $`-1/\tau_{\mathrm r}`$ 是耦合系统雅可比矩阵中相应的对角元，一般不等于整个系统的特征值。松弛时间远短于多体运动的特征时间时，内力的快速衰减可能使耦合方程呈刚性。BDF 与 Radau5 方法求解刚性方程时的稳定性见[时间积分方法](../numerical_methods/TIME_INTEGRATION_METHODS.md)第 2.4 节与第 3.4 节。

**安装方向。** 力沿 A 的指定轴作用。垂直于该轴的相对速度不影响 $`u`$，两安装点在垂直于该轴方向上的偏距则是附加力矩的力臂。互换两端一般会改变作用轴和伸长速度。

## 5. 源码映射

| 理论对象 | 主要实现 |
|---|---|
| 力元的类型、两端、作用轴与常数 $`k`$、$`c`$ | `SeriesSpringViscousDamper`、`SeriesSpringViscousDamperParameters`、`ForceElementAxis`，见 [`vehicle_force_elements.h`](../../../libs/forces/include/orvd/forces/vehicle_force_elements.h) |
| 相对速度、参考端姿态与两安装点的相对位置 | `CalcRelativeMotion`，见 [`vehicle_force_plan.cc`](../../../libs/forces/src/vehicle_force_plan.cc) |
| 参考端所受的力 $`\mathbf f_A`$ 与内力导数 $`\dot F`$ | `CalcForce`，见 [`vehicle_force_plan.cc`](../../../libs/forces/src/vehicle_force_plan.cc) |
| 惯性系中的力、参考端的附加力矩与两端的扳手 | `VehicleForcePlan::CalcAppliedForces`，见 [`vehicle_force_plan.cc`](../../../libs/forces/src/vehicle_force_plan.cc) |
| 串联内力的状态数与各分量的导数 | `VehicleForcePlan::CalcAppliedForces`、`VehicleForcePlan::series_spring_damper_force_state_count`，见 [`vehicle_force_plan.h`](../../../libs/forces/include/orvd/forces/vehicle_force_plan.h) |
| 串联内力在系统状态中的位置 | `SystemInstance::series_spring_damper_force_state_range`，见 [`system_instance.h`](../../../libs/system_assembly/include/orvd/system_assembly/system_instance.h) |
| 耦合运动方程的右端 | `CompiledSystemPlan::CalcStateTimeDerivatives`，见 [`compiled_system_plan.cc`](../../../libs/system_assembly/src/compiled_system_plan.cc) |
| 扳手的表示 | `AppliedBodyWrench`，见 [`multibody_applied_forces.h`](../../../libs/multibody_model/include/orvd/multibody_model/multibody_applied_forces.h) |
