[English](POINT_TO_POINT_SERIES_SPRING_BILINEAR_DAMPER.en.md)

# 点对点串联弹簧—双斜率阻尼力元

点对点串联弹簧—双斜率阻尼力元适用于两端可转动、沿两安装点连线传力的减振器。线性弹簧表示串联柔度，阻尼器在低速段和高速段可有不同的阻尼系数。两者传递同一轴力。

本篇由阻尼律的反函数推导内力方程，说明内力怎样随两安装点的距离变化，并求固定长度下的松弛响应。两端的运动学与功率关系见[力元连接运动学与空间扳手](FORCE_ELEMENT_KINEMATICS_AND_WRENCHES.md)。

## 1. 定义

### 1.1 几何与参数

两端坐标系、相对运动、扳手与功率的记号沿用《力元连接运动学与空间扳手》。设参考端安装点 $`A_o`$ 与对端安装点 $`C_o`$ 在惯性系 I 中的位置为 $`\mathbf p_A`$、$`\mathbf p_C`$，速度为 $`\mathbf v_{Ao}`$、$`\mathbf v_{Co}`$。由 $`A_o`$ 指向 $`C_o`$ 的单位向量在 I 和参考端坐标系 A 中分别记为 $`\mathbf e_I`$ 和 $`\mathbf e_A`$。元件的长度 $`l`$ 与伸缩速度 $`\dot l`$ 满足

```math
\mathbf d_I=\mathbf p_C-\mathbf p_A,\qquad
l=\|\mathbf d_I\|>0,\qquad
\mathbf e_I=\mathbf d_I/l,\qquad
\dot l=\mathbf e_I\cdot(\mathbf v_{Co}-\mathbf v_{Ao})
=\mathbf e_A\cdot\mathbf u_A.
```

最后一个等号成立，是因为对端安装点相对 A 的速度 $`\mathbf u_A`$ 中，牵连项垂直于两点连线。轴力 $`F`$ 以拉伸为正。决定弹簧和阻尼器特性的四个参数如下。

| 记号 | 含义 |
|---|---|
| $`k`$ | 串联弹簧刚度，N/m |
| $`c`$、$`c_2`$ | 低速段与高速段的阻尼系数，N·s/m |
| $`f_b`$ | 拐点力，即低速段与高速段交界处阻尼力的大小，N |

四个参数均须有限且严格为正，拐点速度 $`v_b=f_b/c`$ 及比值 $`k/c`$、$`k/c_2`$ 也须有限。

### 1.2 阻尼律及其反函数

设阻尼器自身的伸长速度为 $`v_d`$。阻尼力 $`g(v_d)`$ 在两个拐点之间随速度以斜率 $`c`$ 线性变化，在拐点以外按斜率 $`c_2`$ 延伸，其表达式为

```math
g(v_d)=
\begin{cases}
c\,v_d,& |v_d|\le v_b,
\\ \mathop{\mathrm{sgn}}(v_d)\left[f_b+c_2(|v_d|-v_b)\right],& |v_d|>v_b.
\end{cases}
```

两段在拐点取值相同，斜率均为正，故 $`g`$ 为严格递增的连续奇函数。给定内力 $`F`$，由反函数唯一确定阻尼器的伸长速度，得

```math
g^{-1}(F)=
\begin{cases}
F/c,& |F|\le f_b,
\\ \mathop{\mathrm{sgn}}(F)\left[f_b/c+(|F|-f_b)/c_2\right],& |F|>f_b.
\end{cases}
```

## 2. 串联关系与内力

### 2.1 内力方程

设弹簧和阻尼器的伸长分别为 $`\delta_s`$ 和 $`\delta_d`$。两者传递同一力，伸长速度之和等于元件的伸缩速度，故

```math
F=k\delta_s=g(\dot\delta_d),\qquad
\dot\delta_s+\dot\delta_d=\dot l.
```

对弹簧力求导，代入 $`\dot\delta_d=g^{-1}(F)`$，得到

```math
\dot F=k\left(\dot l-g^{-1}(F)\right).
```

若改取弹簧的伸长 $`\delta_s=F/k`$ 为内变量，同一方程可表示为

```math
\dot\delta_s=\dot l-g^{-1}(k\delta_s).
```

两种表示只相差常数因子 $`k`$。这里取内力 $`F`$ 为内变量 $`z`$ 的一个分量，单位为 N。初始长度不能确定弹簧和阻尼器各自的伸长，须对每个元件分别给定 $`F(t_0)`$。

### 2.2 两安装点的载荷

参考端所受的力沿两点连线，对端所受的力大小相等、方向相反。作用于两刚体 $`\mathcal A`$、$`\mathcal C`$ 的扳手为

```math
\mathcal W_{A_o}^{I}[\mathcal A]=(\mathbf 0,\ F\mathbf e_I),\qquad
\mathcal W_{C_o}^{I}[\mathcal C]=(\mathbf 0,\ -F\mathbf e_I).
```

由于两力共线，合力与关于任意点的合力矩均为零，无须附加力矩。

### 2.3 储能与耗散

将两力与各自安装点的速度作内积并求和，得到对两刚体的总功率。弹簧的伸长为 $`F/k`$，阻尼器的伸长速度为 $`g^{-1}(F)`$，故总功率 $`\mathcal P`$、储能 $`\mathcal V`$ 和耗散率 $`\mathcal D`$ 分别为

```math
\mathcal P=-F\dot l,\qquad
\mathcal V=\frac{F^2}{2k},\qquad
\mathcal D=F g^{-1}(F)\ge0.
```

内力方程给出

```math
\dot{\mathcal V}=\frac{F\dot F}{k}
=F\dot l-F g^{-1}(F),\qquad
\mathcal P+\dot{\mathcal V}+\mathcal D=0.
```

总功率是元件吸收的功率 $`F\dot l`$ 的相反数，满足《力元连接运动学与空间扳手》第 4.5 节的功率一致性条件。由于非零内力 $`F`$ 与阻尼器的伸长速度 $`g^{-1}(F)`$ 同号，拉伸和压缩时阻尼器都耗散能量。储能非负，元件因而无源。

## 3. 响应性质

### 3.1 固定长度下的松弛

固定两安装点的距离，令 $`\dot l=0`$。若初始内力满足 $`|F(t_0)|\le f_b`$，阻尼器始终处于低速段，内力随时间按下式衰减

```math
F(t)=F(t_0)e^{-k(t-t_0)/c}.
```

若初始内力的大小超过拐点力，令 $`r=|F|`$。在 $`r>f_b`$ 时有

```math
\dot r=-k\left[\frac{f_b}{c}+\frac{r-f_b}{c_2}\right].
```

令 $`r_*=f_b(1-c_2/c)`$，解得

```math
r(t)=r_*+[r(t_0)-r_*]e^{-k(t-t_0)/c_2}.
```

因为 $`r_*<f_b`$，内力的大小会在有限时间内降至 $`f_b`$。此时以到达拐点的时刻为新的时间起点，接续低速段的解，内力最终趋于零。高速段和低速段的局部松弛时间分别为 $`c_2/k`$ 和 $`c/k`$。

### 3.2 恒定伸缩速度与线性特例

若 $`\dot l=u_0`$ 恒定，稳态时 $`\dot F=0`$，阻尼器承担全部长度变化，故

```math
F_\infty=g(u_0).
```

当 $`c=c_2`$ 时，$`g(v_d)=c\,v_d`$，从而 $`\dot F=k\dot l-(k/c)F`$。这一标量方程与[串联弹簧—黏性阻尼力元](SERIES_SPRING_VISCOUS_DAMPER.md)的内力方程形式相同。两者的区别在于作用方向。这里的力沿两点连线，后者沿参考端坐标系的指定轴施力，通常还需要附加力矩。

### 3.3 连续性与适用范围

$`g`$ 与 $`g^{-1}`$ 在拐点连续，$`c\ne c_2`$ 时左右导数不同。内力方程的右端关于 $`F`$ 满足 Lipschitz 条件。因此，在两安装点分离且给定的伸缩速度连续的区间内，初值确定唯一的内力历程，内力及其导数连续。

互换两端时，$`l`$、$`\dot l`$ 和 $`F`$ 不变，$`\mathbf e_I`$ 反向，故作用在各刚体上的载荷不变。两安装点重合时，连线方向无定义。

## 4. 源码映射

| 理论对象 | 实现 |
|---|---|
| 力元的类型、两端与四个参数 | `PointToPointSeriesSpringBilinearDamper`、`PointToPointSeriesSpringBilinearDamperParameters`，见 [vehicle_force_elements.h](../../../libs/forces/include/orvd/forces/vehicle_force_elements.h) |
| 长度 $`l`$ 与伸缩速度 $`\dot l`$ | `CalcPointToPointMotion`，见 [vehicle_force_plan.cc](../../../libs/forces/src/vehicle_force_plan.cc) |
| 阻尼律 $`g`$ 及其反函数 | `BilinearDamping`、`InverseBilinearDamping`，见 [vehicle_force_plan.cc](../../../libs/forces/src/vehicle_force_plan.cc) |
| 惯性系中参考端所受的力 $`F\mathbf e_I`$ 与内力导数 $`\dot F`$ | `CalcForce`，见 [vehicle_force_plan.cc](../../../libs/forces/src/vehicle_force_plan.cc) |
| 作用于两端的扳手 | `VehicleForcePlan::CalcAppliedForces`，见 [vehicle_force_plan.cc](../../../libs/forces/src/vehicle_force_plan.cc) |
| 初始内力 | `PointToPointSeriesSpringBilinearDamperForceState`，见 [resolved_startup_state.h](../../../libs/configuration/include/orvd/configuration/resolved_startup_state.h) |
| 内力在系统状态中的位置 | `SystemInstance::series_spring_damper_force_state_range`，见 [system_instance.h](../../../libs/system_assembly/include/orvd/system_assembly/system_instance.h) |
