[English](KALKER_COEFFICIENTS.en.md)

# Kalker 线性蠕滑系数

本篇说明 ORVD 切向接触模型使用的三个 Kalker 系数，以及它们如何由泊松比与接触椭圆半轴比得到。有限表、插值与细长椭圆渐近式实现在 [`kalker_coefficient_table.cc`](../../../libs/wheel_rail_contact/src/kalker_coefficient_table.cc)；这些系数随后进入 [FASTSIM 切向接触](TANGENTIAL_CONTACT_FASTSIM.md)。

## 1. 记号与作用

接触椭圆沿滚动方向和横向的半轴分别为 $`a`$、$`b`$，定义

```math
\kappa=\frac{a}{b},\qquad \kappa>0,
```

下文只讨论正有限半轴比；系数函数对表域外正有限数是否有定义，由第 3 节的表外规则决定。本篇局部用 $`\kappa`$ 表示接触椭圆半轴比；它与线路几何文档中表示平面曲率的同形符号无关。材料参数为杨氏模量 $`E`$ 与泊松比 $`\nu`$，剪切模量为

```math
G=\frac{E}{2(1+\nu)}.
```

实现提供三个无量纲系数：纵向系数 $`C_{11}`$、横向系数 $`C_{22}`$ 和横向—自旋耦合系数 $`C_{23}`$。切向求解器把它们换成三个柔度尺度：

```math
L_x=\frac{8a}{3C_{11}G},\qquad
L_y=\frac{8a}{3C_{22}G},\qquad
L_{sp}=\frac{\pi a\sqrt{\kappa}}{4C_{23}G}.
```

$`C_{11}`$ 和 $`C_{22}`$ 分别控制平动蠕滑引起的纵向、横向应力积累；$`C_{23}`$ 控制自旋与两方向应力积累之间的耦合。此实现不使用 $`C_{33}`$：自旋效应通过斑内条带推进处理，并且结果不包含接触斑绕法向的直接自旋力矩。

$`\xi_x`$、$`\xi_y`$ 与 $`\xi_{sp}`$ 分别为纵向、横向与自旋蠕滑率，其中自旋蠕滑率的单位为 $`\mathrm{m}^{-1}`$，三者的定义见[蠕滑率与接触坐标系](CREEPAGE_AND_CONTACT_FRAME.md)。记 $`V`$ 为托底后带符号的蠕滑参考速度。按 [FASTSIM 条带推进](TANGENTIAL_CONTACT_FASTSIM.md)第 2.1 节的方向约定，求解时取 $`\widetilde{\xi}_{sp}=\mathop{\mathrm{sgn}}(V)\,\xi_{sp}`$。在连续、全黏着的小蠕滑极限下，相应线性合力为

```math
F_x=-G\,a\,b\,C_{11}\xi_x,
\qquad
F_y=-G\,a\,b\,C_{22}\xi_y
-G\,(ab)^{3/2}C_{23}\widetilde{\xi}_{sp},
```

纵向应力积累率中的自旋项对斑内横向坐标 $`y`$ 为奇函数，接触斑又关于纵轴（滚动方向轴）镜像对称，因此该项在纵向合力中积分为零；横向合力保留 $`C_{23}`$ 控制的自旋耦合。`FASTSIM` 的离散条带求积会在有限分辨率下引入其自身的求积因子；无自旋离散表达见 [FASTSIM 条带推进的 §4.3](TANGENTIAL_CONTACT_FASTSIM.md#43-小蠕滑极限)。

## 2. 有限表与双轴插值

### 2.1 表格结构

源码中的 `kLongitudinal`、`kLateral` 与 `kLateralSpin` 是三张 $`3\times20`$ 的常量表。泊松比节点为

```math
(\nu_0,\nu_1,\nu_2)=(0,\,0.25,\,0.5),
```

半轴比节点为

```math
\begin{aligned}
\{\kappa_i\}_{i=0}^{19}={}&\{0.1,0.2,0.3,0.4,0.5,0.6,0.7,0.8,0.9,1.0,
\\ &1/0.9,1/0.8,1/0.7,1/0.6,1/0.5,1/0.4,1/0.3,1/0.2,1/0.1,11\}.
\end{aligned}
```

前 19 个节点及其系数取自 Kalker 的 [Three-Dimensional Elastic Bodies in Rolling Contact](https://doi.org/10.1007/978-94-015-7889-9) 附录 E 表 E3。区间 $`[0.1,10]`$ 内的节点按 $`\kappa\mapsto1/\kappa`$ 成对，系数及其折线插值一般没有倒数对称性。

$`\kappa=11`$ 是本模型为延伸有限表而取的端点，表 E3 不含这一列。三个系数在该处的节点值为

| $`\nu`$ | $`C_{11}(11;\nu)`$ | $`C_{22}(11;\nu)`$ | $`C_{23}(11;\nu)`$ |
|---:|---:|---:|---:|
| 0 | 11.08 | 11.08 | 13.72 |
| 0.25 | 12.01 | 13.38 | 16.34 |
| 0.5 | 13.1 | 16.9 | 20.2 |

### 2.2 泊松比方向的坍缩

材料的泊松比在模型构造后保持不变，因此实现先用三个节点上的二次 Lagrange 插值消去这一维。权重为

```math
\ell_j(\nu)=\prod_{k\ne j}\frac{\nu-\nu_k}{\nu_j-\nu_k},
\qquad j,k\in\{0,1,2\},
```

每个半轴比节点上的坍缩值为

```math
\bar C(\kappa_i;\nu)=\sum_{j=0}^{2}\ell_j(\nu)C(\kappa_i;\nu_j),
\qquad i=0,\ldots,19.
```

同一组三个权重用于 $`C_{11}`$、$`C_{22}`$ 与 $`C_{23}`$ 的全部列。在泊松比节点上，权重退化为 Kronecker delta，原表行被精确选中。实现只在 $`0\le\nu\le0.5`$ 的材料范围内使用这项插值。

### 2.3 半轴比方向的插值

当 $`\kappa_i\le\kappa<\kappa_{i+1}`$ 时，查询沿 $`\kappa`$ 本身作分段线性插值：

```math
\bar C(\kappa;\nu)=\bar C(\kappa_i;\nu)
+\left[\bar C(\kappa_{i+1};\nu)-\bar C(\kappa_i;\nu)\right]
\frac{\kappa-\kappa_i}{\kappa_{i+1}-\kappa_i}.
```

最后一段 $`10\le\kappa<11`$ 同样按上式插值，$`\kappa=11`$ 时直接取末列的坍缩值。插值自变量为 $`\kappa`$，不取 $`\ln\kappa`$ 或 $`\min(\kappa,1/\kappa)`$。前 19 个节点的倒数配对也不能用来把 $`\kappa>1`$ 的查询改写成 $`1/\kappa`$ 的查询。

## 3. 细长椭圆渐近式

有限表覆盖闭区间 $`0.1\le\kappa\le11`$。系数表在构造时选定一种表外规则，此后各接触斑查询沿用同一选择：一种规则把仍为正有限数的半轴比续延到下面的细长椭圆渐近式，另一种规则把系数函数的定义域限定在有限表本身。下面给出渐近续延生效时的表达式。先定义

```math
\sigma=\min\left(\kappa,\frac{1}{\kappa}\right),
\qquad
\Lambda=\ln\frac{16}{\sigma^2}.
```

### 3.1 $`0<\kappa<0.1`$

当接触椭圆沿滚动方向较短时，源码使用

```math
\begin{aligned}
C_{11}&=\frac{\pi^2}{4(1-\nu)},
\\ C_{22}&=\frac{\pi^2}{4},
\\ C_{23}&=\frac{\pi\sqrt{\sigma}}{3(1-\nu)}
\left[1+\nu\left(\frac{\Lambda}{2}+\ln4-5\right)\right].
\end{aligned}
```

前两个系数在这一渐近表达中不再依赖形状；耦合系数仍依赖细长度。

### 3.2 $`\kappa>11`$

当接触椭圆沿滚动方向较长时，令

```math
S=\Lambda-2\nu,
\qquad
W=(1-\nu)\Lambda+2\nu.
```

则源码使用

```math
\begin{aligned}
C_{11}&=\frac{2\pi}{S\sigma}\left(1+\frac{3-\ln4}{S}\right),
\\ C_{22}&=\frac{2\pi}{\sigma W}\left(1+\frac{(1-\nu)(3-\ln4)}{W}\right),
\\ C_{23}&=\frac{2\pi}{3\sigma^{3/2}\left[(1-\nu)\Lambda-2+4\nu\right]}.
\end{aligned}
```

两个渐近区域不是彼此简单交换纵横方向后的镜像。

### 3.3 拼接与适用性

采用渐近续延时，$`\kappa=0.1`$ 与 $`\kappa=11`$ 均取有限表的端点值，表外直接接渐近式。表内的折线在节点处连续，斜率可以改变。两个端点处的函数值则可能跳变。

在上端，左极限与端点值同为 $`\bar C(11;\nu)`$，右极限由第 3.2 节取 $`\sigma=1/11`$ 得到。对任一系数 $`C`$，记从左到右的跳量为

```math
\Delta C(\nu)=\lim_{\kappa\to11^+} C(\kappa;\nu)-\bar C(11;\nu).
```

三个泊松比节点上的跳量如下，保留六位小数。

| $`\nu`$ | $`\Delta C_{11}`$ | $`\Delta C_{22}`$ | $`\Delta C_{23}`$ |
|---:|---:|---:|---:|
| 0 | −0.000808 | −0.000808 | +0.002045 |
| 0.25 | +0.000384 | +0.003214 | −0.000201 |
| 0.5 | +0.007507 | −0.017041 | −0.008213 |

末列的九个数是独立给定的插值数据，与渐近式在该处的取值接近。其余泊松比处，左极限按第 2.2 节用末列作二次插值，右极限直接按该泊松比计算。跳量反映两种近似的拼接，不能据此推断接触力学本身存在突变。

渐近式用于有限表无法描述的细长椭圆。随着 $`\sigma\to0`$，对数项和幂次项体现了细长极限的奇异尺度；该表达不应外推为退化线接触或零面积接触的模型。

## 4. 数值算法

构造阶段先计算三个 $`\ell_j(\nu)`$，再逐列形成三张一维坍缩表。每次斑求解只计算一次 $`\kappa=a/b`$：表域内用有序节点定位相邻列并共享同一个插值分数；表域外按系数表的既定规则，或续延到第 3 节的渐近表达，或让系数函数在有限表之外不再有定义。

两个端点 $`\kappa=0.1`$ 与 $`\kappa=11`$ 直接返回首、末节点值。对严格内点 $`0.1<\kappa<11`$，算法可写为

```text
high = first index with kappa_node[high] > kappa
low = high - 1
t = (kappa - kappa_node[low]) / (kappa_node[high] - kappa_node[low])
C = C_collapsed[low] + (C_collapsed[high] - C_collapsed[low]) * t
```

三个系数共享 `high`、`low` 与 $`t`$。该结构保留了原始节点值，也使对 $`\kappa`$ 的导数在一般节点处不连续；下游切向力可能继承这些折点以及表—渐近拼接处的跳跃。零蠕滑等退化状态可以把系数变化完全遮蔽。

## 5. 源码映射

| 理论对象 | 主要实现 |
|---|---|
| 三个系数、表对象与表外规则 | `KalkerCoefficients`、`KalkerCoefficientTable`、`OutsideTableRule`，见 [`kalker_coefficient_table.h`](../../../libs/wheel_rail_contact/include/orvd/wheel_rail_contact/kalker_coefficient_table.h) |
| 有限表与节点 | `kLongitudinal`、`kLateral`、`kLateralSpin`、`kPoissonNodes`、`kSemiAxisRatioNodes`、`kC11AtEleven`、`kC22AtEleven`、`kC23AtEleven`，见 [`kalker_coefficient_table.cc`](../../../libs/wheel_rail_contact/src/kalker_coefficient_table.cc) |
| 泊松比坍缩 | `KalkerCoefficientTable::ForPoissonRatio`，内部用 `PoissonInterpolationWeights` 与 `CollapsePoissonAxis` |
| 半轴比查询 | `KalkerCoefficientTable::At` |
| 细长椭圆表达 | `AsymptoticCoefficients`，在渐近续延规则下由 `KalkerCoefficientTable::At` 调用 |
| 柔度消费者 | `TangentialContactSolver::Solve`，见 [`tangential_contact_force.cc`](../../../libs/wheel_rail_contact/src/tangential_contact_force.cc) |
