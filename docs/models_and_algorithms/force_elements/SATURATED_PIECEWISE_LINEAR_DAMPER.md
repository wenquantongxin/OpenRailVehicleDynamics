[English](SATURATED_PIECEWISE_LINEAR_DAMPER.en.md)

# 奇对称饱和分段线性阻尼力元

奇对称饱和分段线性阻尼力元适用于拉伸与压缩特性对称、高速时阻尼力趋于恒定的减振器。沿参考端坐标系的一条轴给定力与速度的关系，只需给出非负速度下的曲线，反向运动时力也反向。

本篇从曲线节点构造力律，推导两端的扳手与耗散功率，并说明曲线局部下降时元件为何仍能耗散能量。两端的运动学与功率关系见[力元连接运动学与空间扳手](FORCE_ELEMENT_KINEMATICS_AND_WRENCHES.md)。

## 1. 对象与记号

### 1.1 两端与作用轴

参考端坐标系 A 与对端坐标系 C 分别固定在刚体 $`\mathcal A`$ 与 $`\mathcal C`$ 上。阻尼力沿 A 的第 $`j`$ 轴作用，$`j=1,2,3`$ 依次为 A 的 x、y、z 轴，即纵向、横向、垂向作用轴。这条轴随 A 转动，一般与两安装点的连线不平行。

### 1.2 记号

两端坐标系、相对运动、扳手与功率的记号沿用《力元连接运动学与空间扳手》。矩阵元和标准基向量的记法见[坐标与记号约定](../CONVENTIONS_AND_NOTATION.md)。

| 记号 | 含义 |
|---|---|
| $`u`$、$`w`$ | 沿作用轴的相对速度及其绝对值 $`w=\lvert u\rvert`$ |
| $`(u_i,g_i)`$ | 非负速度半轴上的第 $`i`$ 个节点，速度以 m/s 计，力以 N 计 |
| $`c_i`$ | 第 $`i`$ 段的斜率，即该段的切线阻尼系数 |
| $`g(w)`$、$`F(u)`$ | 速率 $`w`$ 对应的力值与参考端所受力的有符号分量 |

### 1.3 速度与力的正向

$`u>0`$ 表示对端相对参考端沿所选轴正向运动，$`F>0`$ 表示参考端沿同一正向受力。对端所受的力与之相反，因此 $`F`$ 与 $`u`$ 同号时，阻尼力阻碍相对运动。

## 2. 模型与推导

### 2.1 非负速度半轴上的曲线 $`g`$

用 $`n+1`$ 个节点 $`(u_i,g_i)`$ 给定曲线。各节点的速度与力值均须有限，并满足

```math
0=u_0< u_1<\cdots< u_n,
\qquad
g_i\ge0\ (i=0,\dots,n),
\qquad
g_0=0,
\qquad n\ge1.
```

相邻节点间的斜率为

```math
c_i=\frac{g_i-g_{i-1}}{u_i-u_{i-1}},\qquad i=1,\dots,n.
```

在各段内作线性插值，超过末节点后保持末节点的力值，得到

```math
g(w)=
\begin{cases}
g_{i-1}+c_i\left(w-u_{i-1}\right),& u_{i-1}\le w\le u_i,\quad i=1,\dots,n,
\\ g_n,& w>u_n.
\end{cases}
```

相邻两段在公共节点处的取值均为 $`g_i`$。曲线在末节点处也连续，右侧斜率为零。

### 2.2 奇延拓与零速附近的力律

将正半轴的曲线关于原点作中心对称，得到整个速度轴上的力律

```math
F(u)=\mathop{\mathrm{sgn}}(u)\,g(|u|),
\qquad
F(0)=0,
\qquad
F(-u)=-F(u).
```

由于 $`g_0=0`$，两侧在原点连续相接。将首段代入上式，得到

```math
F(u)=c_1\,u,\qquad |u|\le u_1,
```

因此 $`F'(0)=c_1`$，原点没有折角。若首节点的力大于零，奇延拓就会在原点产生大小为 $`2g_0`$ 的跳变。

### 2.3 力值的界与切线阻尼

每段内插值是两端力值的凸组合，故 $`0\le g(w)\le\max_i g_i`$，并且 $`F(u)u=|u|g(|u|)\ge0`$。当 $`|u|\ge u_n`$ 时，力的大小恒为 $`g_n`$。

这些条件允许节点力值随速率增大而下降。下降段上 $`c_i<0`$，力仍与速度同号或为零。饱和值 $`g_n`$ 也可以小于曲线的最大值。

### 2.4 轴向相对速度与参考端所受的力

在 A 中，令 $`\mathbf d_A`$ 为从参考端安装点到对端安装点的向量。取其导数 $`\mathbf u_A=\dot{\mathbf d}_A`$ 沿作用轴的分量作为速度输入，沿同一轴施力，得

```math
u=\mathbf e_j\cdot\mathbf u_A=u_{A,j},
\qquad
\mathbf f_A=F(u)\,\mathbf e_j .
```

$`\mathbf u_A`$ 已减去 A 转动引起的牵连项。作用轴沿两安装点的连线时，牵连项在该轴上的投影为零。一般情况下这一投影不为零，若直接投影两安装点的绝对速度之差，求得的阻尼力就有误。

### 2.5 两端的扳手

将参考端所受的力变换到惯性系 I。记 $`\mathbf d_I`$ 为从安装点 $`A_o`$ 指向 $`C_o`$ 的向量。两安装点所受的力大小相等、方向相反，参考端还承受附加力矩，故

```math
\mathbf f_I=R_{IA}\mathbf f_A=F(u)\,R_{IA}\mathbf e_j,
\qquad
\mathcal W_{A_o}^{I}[\mathcal A]=\left(\mathbf d_I\times\mathbf f_I,\ \mathbf f_I\right),
\qquad
\mathcal W_{C_o}^{I}[\mathcal C]=\left(\mathbf 0,\ -\mathbf f_I\right).
```

关于 $`A_o`$ 取矩，对端的力产生力矩 $`-\mathbf d_I\times\mathbf f_I`$，恰与附加力矩抵消。因此合力与关于任意点的合力矩均为零。

### 2.6 功率一致性条件

附加力矩的功率与速度中的牵连项相对应。计入这一力矩，两端扳手对两刚体的总功率为

```math
\mathcal P=-\mathbf f_A\cdot\mathbf u_A=-F(u)\,\mathbf e_j\cdot\mathbf u_A=-F(u)\,u=-|u|\,g(|u|)\le0 .
```

它等于阻尼器吸收的功率 $`F(u)u`$ 的相反数，满足《力元连接运动学与空间扳手》第 4.5 节的功率一致性条件。只有 $`u=0`$ 或 $`g(|u|)=0`$ 时耗散率才为零。这一结论只用到 $`g`$ 的非负性，与各段斜率的符号无关。

## 3. 计算过程

### 3.1 速度输入

由两端的相对运动求 $`u=u_{A,j}`$，以 $`w=|u|`$ 确定曲线上的位置。力只取决于当前的轴向相对速度，无须内变量。

### 3.2 插值与饱和

若 $`w\ge u_n`$，取 $`g_n`$。否则从 $`i=1`$ 起找出第一个满足 $`w\le u_i`$ 的节点，令 $`\lambda=(w-u_{i-1})/(u_i-u_{i-1})`$，算得 $`g(w)=g_{i-1}+\lambda(g_i-g_{i-1})`$。

内部节点取左段的终值，末节点取饱和值，两处都与相邻一段的取值相同。最后，$`u<0`$ 时令 $`F=-g(w)`$，否则令 $`F=g(w)`$，故零速时力也为零。

### 3.3 两端的载荷

参考端的力为 $`F`$ 乘以 $`R_{IA}`$ 的第 $`j`$ 列。根据两安装点的相对位置求附加力矩，即可按第 2.5 节得到两端的扳手。

## 4. 数学性质与适用条件

**适用范围。** 奇对称性要求拉伸与压缩共用一条曲线。作用轴固定在参考端，互换两端通常会改变阻尼力。元件只耗散能量，没有储能、名义力与迟滞。需要考虑串联柔度引起的松弛时，可用[串联弹簧—黏性阻尼力元](SERIES_SPRING_VISCOUS_DAMPER.md)。

**线性化。** 在首段内，元件等效于沿所选轴作用的线性黏性阻尼器。其他各段的切线阻尼为相应的 $`c_i`$，饱和区为零。若工作点落在下降段，速度增加时力的增量为负，元件对小扰动起负阻尼作用；但两端扳手的总功率仍不为正，元件依然耗散能量。

**耗散势。** 由 $`\Phi(u)=\int_0^u F(\xi)\,d\xi=\int_0^{|u|}g(w)\,dw`$ 可知，$`\Phi`$ 是非负的偶函数，分段二次且连续可微，满足 $`\Phi'=F`$。它为凸函数当且仅当所有 $`c_i\ge0`$。

**光滑性。** 力律在整个速度轴上连续，Lipschitz 常数可取 $`\max_i|c_i|`$。只有左右斜率不同的节点及其镜像处才有折角。跨过这样的节点时，力连续，运动方程右端对速度的导数却可能跳变。

**特殊情形。** $`n=1`$ 时，线性阻尼力在 $`|u|=u_1`$ 处达到饱和。若所有节点的力均为零，则元件对运动没有影响。

## 5. 源码映射

| 理论对象 | 主要实现 |
|---|---|
| 力元的类型、两端与曲线节点 | `SaturatedPiecewiseLinearDamper`、`SaturatedPiecewiseLinearDamperParameters`、`SaturatedPiecewiseLinearDamperPoint`，见 [`vehicle_force_elements.h`](../../../libs/forces/include/orvd/forces/vehicle_force_elements.h) |
| 作用轴 | `ForceElementAxis`，见 [`vehicle_force_elements.h`](../../../libs/forces/include/orvd/forces/vehicle_force_elements.h) |
| 曲线节点的取值条件 | `ValidateSaturatedDamperCurve`，见 [`vehicle_force_plan.cc`](../../../libs/forces/src/vehicle_force_plan.cc) |
| 相对速度、参考端姿态与两安装点的相对位置 | `CalcRelativeMotion`，见 [`vehicle_force_plan.cc`](../../../libs/forces/src/vehicle_force_plan.cc) |
| 线性插值、饱和与奇延拓 | `EvaluateValidatedSaturatedDamperCurve`，见 [`vehicle_force_plan.cc`](../../../libs/forces/src/vehicle_force_plan.cc) |
| 标量力律 $`F(u)`$ 的公开函数 | `VehicleForcePlan::SaturatedPiecewiseLinearDamperForce`，见 [`vehicle_force_plan.h`](../../../libs/forces/include/orvd/forces/vehicle_force_plan.h) |
| 参考端所受的力 $`\mathbf f_A`$ | `CalcForce`，见 [`vehicle_force_plan.cc`](../../../libs/forces/src/vehicle_force_plan.cc) |
| 惯性系中的力、参考端的附加力矩与两端的扳手 | `VehicleForcePlan::CalcAppliedForces`，见 [`vehicle_force_plan.cc`](../../../libs/forces/src/vehicle_force_plan.cc) |
| 扳手的表示与作用点的体坐标 | `AppliedBodyWrench`、`BodyFixedPoint`，见 [`multibody_applied_forces.h`](../../../libs/multibody_model/include/orvd/multibody_model/multibody_applied_forces.h) |
