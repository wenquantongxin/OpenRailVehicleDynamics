[English](NORMAL_CONTACT_FORCE.en.md)

# 法向接触力

本篇说明 ORVD 如何把单个接触斑的几何量转成法向载荷：由重叠截面构造等效穿透，由椭圆 Hertz 关系得到弹性力与最大压力，再按当前割线刚度加入速度阻尼。核心实现是 [normal_contact_force.cc](../../../libs/wheel_rail_contact/src/normal_contact_force.cc) 中的 `NormalContactLaw::Solve`，其在完整接触链中的消费在 [wheel_rail_contact_model.cc](../../../libs/wheel_rail_contact/src/wheel_rail_contact_model.cc) 的 `WheelRailContactModel::Evaluate`。

## 1. 范围

法向律读取三个几何量：横截面重叠面积、互穿区间沿轨面的宽度与最深处的纵向弦长；另读取法向接近速度。它的主要力学输出是法向总力、弹性与阻尼分量、纵横半轴、等效穿透和最大压力。

几何量的构造见[接触几何](CONTACT_GEOMETRY.md)，接近速度与接触坐标系见[蠕滑率与接触坐标系](CREEPAGE_AND_CONTACT_FRAME.md)，半轴与法向力的切向消费见[切向接触](TANGENTIAL_CONTACT_FASTSIM.md)。

模型采用两个都可变形、材料相同的弹性体（轮与轨）和常数穿透等效系数。它不是完整三维弹性自由边界求解，也不是 [Hunt–Crossley](https://doi.org/10.1115/1.3423596) 型穿透幂次阻尼律。

## 2. 记号

| 记号 | 含义 | 实现量 |
|---|---|---|
| $`A`$ | 平面横截面重叠面积 | `cross_section_area_square_meters` |
| $`W`$ | 互穿区间沿轨面的宽度，接触几何篇记为 $`W_a`$ | `arc_width_meters` |
| $`L`$ | 接触几何给出的最深处纵向弦长 | `longitudinal_length_meters` |
| $`h`$ | 由 $`(A,W)`$ 按截面关系确定的等效高度 | `EquivalentHeight` 的返回值 |
| $`f`$ | 穿透等效系数 | `penetration_equivalence_factor` |
| $`\delta_{\mathrm{eq}}`$ | 等效穿透 | `equivalent_penetration_meters` |
| $`E,\nu`$ | 两体共同的杨氏模量与泊松比 | `ContactMaterial` |
| $`E^*`$ | 两同材料体的等效接触模量 | `equivalent_modulus_pascals` |
| $`a,b`$ | 纵向与横向半轴 | `longitudinal_semi_axis_meters`、`lateral_semi_axis_meters` |
| $`K(m)`$ | 以参数 $`m`$ 表示的第一类完全椭圆积分 | `CompleteEllipticIntegralFirstKind` |
| $`p_0^{\mathrm H}`$ | Hertz 椭圆接触的峰值压力 | `maximum_pressure_pascals` |
| $`F_e,F_d,N`$ | 弹性力、阻尼力与法向总力 | `elastic_force_newtons`、`damping_force_newtons`、`normal_force_newtons` |
| $`v_n`$ | 接近为正的法向相对速度 | `approach_speed_meters_per_second` |
| $`k_s`$ | 当前割线刚度 $`F_e/\delta_{\mathrm{eq}}`$ | `secant_stiffness` |
| $`c_{\mathrm{ref}},k_{\mathrm{ref}}`$ | 阻尼缩放所用的参考阻尼与参考刚度 | `reference_damping_newton_seconds_per_meter`、`reference_stiffness_newtons_per_meter` |
| $`\delta_{\mathrm{act}}`$ | 形成阻尼项所需的等效穿透阈值 | `damping_activation_penetration_meters` |

## 3. 模型

### 3.1 从几何互穿到等效穿透

接触几何给出的 $`A`$ 描述两条未变形型面的几何互穿；Hertz 理论中的趋近量描述两弹性体远端的相对接近。两者不是同一个量。模型先由 $`A`$ 与 $`W`$ 定义一个等效高度，再以常数系数把它换算为趋近量。

等效高度 $`h`$ 由面积与宽度按截面关系确定：

```math
A=\frac23Wh+\frac{h^3}{2W}.
```

这是本模型用来定义等效高度的关系，源码称之为 EEC 关系；式中 $`A`$ 是平面面积，$`W`$ 是沿轨面量取的宽度。右端在 $`h=0`$ 处为零，对 $`h>0`$ 严格递增且无上界，因此任何 $`A>0`$、$`W>0`$ 都对应唯一的正根 $`h`$，不存在面积上界。浅接触即 $`A\ll W^2`$ 时

```math
h=\frac{3A}{2W}\left[1-\frac{27}{16}\left(\frac{A}{W^2}\right)^2+O\!\left(\left(\frac{A}{W^2}\right)^4\right)\right].
```

首项 $`\tfrac23Wh`$ 是底为 $`W`$、高为 $`h`$ 的抛物线弓形的面积，所以浅接触极限下的 $`h`$ 是底为 $`W`$、面积为 $`A`$ 的抛物线弓形的高。弦长为 $`c`$、高为 $`h`$ 的圆弓形，其面积按 $`h/c`$ 展开为 $`\tfrac23ch+\tfrac{8}{15}h^3/c+\cdots`$；把第二项的系数取为 $`\tfrac12`$，就是圆弓形面积的一个常见近似式（见 MathWorld 的 [Circular Segment](https://mathworld.wolfram.com/CircularSegment.html) 条目，该条目引自 Harris 与 Stocker 的《Handbook of Mathematics and Computational Science》），模型的右端与它同形。模型中充当弦长的是沿轨面量取的宽度，这个关系只作为 $`h`$ 的定义使用。

等效穿透再由常数系数给出：

```math
\delta_{\mathrm{eq}}=f h.
```

$`f`$ 是 Hertz 趋近量与等效高度之比。模型取它为不随斑形状变化的常数，这是本法向律的主要模型近似。本模型的默认参数为 $`f=1/0.55\approx1.818`$，工程可以指定别的值。对固定半轴，弹性力与 $`\delta_{\mathrm{eq}}`$ 成正比（第 3.3 节），因此以 $`h`$ 直接充当趋近量会把弹性力缩小到 $`1/f`$。

### 3.2 半轴

两个半轴直接取自接触几何的两个长度：

```math
b=\frac W2,
\qquad
a=\frac L2.
```

$`L`$ 是互穿最深处的纵向弦长，其闭式见[接触几何](CONTACT_GEOMETRY.md)第 3.8 节。法向律不另行估计纵向尺度：$`L`$ 非有限或不为正的斑不产生法向力。

### 3.3 椭圆 Hertz 关系

对两体具有相同的 $`E,\nu`$，

```math
\frac1{E^*}=
\frac{2(1-\nu^2)}{E}.
```

输出半轴始终保持固定语义：$`a`$ 为纵向，$`b`$ 为横向，不因大小关系而交换。法向律内部另取一对排序副本，排序不改变输出半轴的语义；这对副本同时进入椭圆参数、$`p_0^{\mathrm H}`$ 与 $`F_e`$：

```math
a_{\max}=\max(a,b),
\qquad
a_{\min}=\min(a,b),
```

```math
\rho=\frac{a_{\min}}{a_{\max}},
\qquad
m=1-\rho^2.
```

这里 $`m`$ 是偏心率的平方，即椭圆积分的参数，而不是模数。第一类完全椭圆积分定义为

```math
K(m)=
\int_0^{\pi/2}
\frac{d\varphi}
{\sqrt{1-m\sin^2\varphi}}.
```

本式中的 $`\varphi`$ 是积分哑变量，与位姿滚转无关。

半轴为 $`a_{\max}\ge a_{\min}`$ 的椭圆 Hertz 接触具有半椭球形的压力分布，其峰值 $`p_0`$ 与两体趋近量 $`\delta`$、载荷 $`P`$ 之间有

```math
\delta=\frac{p_0\,a_{\min}K(m)}{E^*},
\qquad
P=\frac23\pi a_{\max}a_{\min}p_0 .
```

理论出自 Hertz 的 [Ueber die Berührung fester elastischer Körper](https://doi.org/10.1515/crll.1882.92.156)，这两条关系见 Johnson《Contact Mechanics》[第 4 章](https://doi.org/10.1017/CBO9781139171731.005)。模型只取用这两条关系：趋近量取 $`\delta_{\mathrm{eq}}`$，半轴取自第 3.2 节的几何长度，而不由曲率与载荷解出。于是最大压力与弹性法向力为

```math
p_0^{\mathrm H}=
\frac{\delta_{\mathrm{eq}}E^*}
     {a_{\min}K(m)},
```

```math
F_e=
\frac23\pi a_{\max}a_{\min}p_0^{\mathrm H}.
```

等价地，

```math
F_e=
\frac{2\pi}{3}
\frac{a_{\max}E^*\delta_{\mathrm{eq}}}{K(m)}.
```

由 $`F_e=\frac23\pi a_{\max}a_{\min}p_0^{\mathrm H}`$ 反解得 $`p_0^{\mathrm H}=3F_e/(2\pi ab)`$。[切向接触](TANGENTIAL_CONTACT_FASTSIM.md)篇把 FASTSIM 抛物面压力峰值另记为 $`p_0^{\mathrm F}=2N/(\pi ab)`$；在同一对半轴上，两者之比为

```math
\frac{p_0^{\mathrm F}}{p_0^{\mathrm H}}=\frac{4N}{3F_e},
```

仅当 $`N=F_e`$ 时等于 $`4/3`$。两个上标把两种压力形状的峰值明确分开。

圆斑极限 $`a=b`$ 时 $`m=0`$、$`K(0)=\pi/2`$，于是

```math
F_e=\frac43E^*a\,\delta_{\mathrm{eq}}.
```

对固定半轴，$`F_e`$ 与 $`\delta_{\mathrm{eq}}`$ 线性；完整轮轨系统还会因接触几何随状态改变斑形状和尺度而呈现非线性。

### 3.4 阻尼与不可受拉条件

当前割线刚度为

```math
k_s=\frac{F_e}{\delta_{\mathrm{eq}}}.
```

阻尼系数按其平方根缩放：

```math
c=c_{\mathrm{ref}}
\sqrt{\frac{k_s}{k_{\mathrm{ref}}}},
\qquad
F_d=cv_n.
```

这一项只在 $`\delta_{\mathrm{eq}}>\delta_{\mathrm{act}}`$ 时形成，否则 $`F_d=0`$；$`\delta_{\mathrm{act}}`$ 是一个小的正阈值，用来避免在趋近零穿透处形成割线刚度。总法向力满足不可受拉条件：

```math
N=\max(0,F_e+F_d).
```

若分离速度足以使未裁剪总和为负，局部法向律令 $`N=0`$，并把所报告的阻尼分量改写为 $`F_d=-F_e`$，保持

```math
F_e+F_d=N.
```

从局部法向律看，这仍是具有有效几何但法向载荷为零的单边接触结果。完整物理链只让 $`N>0`$ 的斑进入蠕滑与切向接触阶段；因此 $`N=0`$ 表示几何候选在力学装配处失活，而不是一个仍具库仑摩擦容量的接触斑。

### 3.5 数学定义域

法向律的准入几何域要求

```math
A>0,\qquad W>0,\qquad L>0,
```

且这三个量有限。任一条件不满足时结果为空：该斑不处于接触，全部输出为零。等效穿透还须为正，这要求 $`f>0`$：构造时只要求 $`f`$ 有限，$`f\le0`$ 时每个斑的结果为空；材料域要求 $`E`$ 为正有限数、$`0\leq\nu<1/2`$；阻尼尺度要求 $`c_{\mathrm{ref}}>0`$、$`k_{\mathrm{ref}}>0`$。

在准入域内，$`a,b,\delta_{\mathrm{eq}},K(m),p_0^{\mathrm H},F_e`$ 均为正。

## 4. 数值算法

### 4.1 等效高度的闭式

截面关系是 $`h`$ 的三次方程 $`h^3+\tfrac43W^2h-2WA=0`$，其一次项系数为正，只有一个实根。代入 $`h=\tfrac43W\sinh t`$ 并利用 $`\sinh3t=3\sinh t+4\sinh^3t`$，得

```math
\sinh3t=\frac{27A}{8W^2},
\qquad
h=\frac43W\sinh\!\left(\frac13\mathop{\mathrm{arsinh}}\frac{27A}{8W^2}\right).
```

`EquivalentHeight` 直接按此式求值，没有迭代，也没有容差。

### 4.2 第一类完全椭圆积分

实现先把 $`m`$ 限制在 $`[0,1)`$ 的有限闭子区间，以避开 $`m\to1`$ 的对数发散。随后采用算术几何平均（[DLMF 式 19.8.5](https://dlmf.nist.gov/19.8.E5)）：

```math
a_0=1,\qquad g_0=\sqrt{1-m},
```

```math
a_{j+1}=\frac{a_j+g_j}{2},
\qquad
g_{j+1}=\sqrt{a_jg_j},
```

```math
K(m)=
\frac{\pi}
{2\,\mathop{\mathrm{AGM}}(1,\sqrt{1-m})}.
```

算术几何平均二次收敛，以算术、几何均值之差作为停止量，并设置有限迭代上限。

### 4.3 单斑求值顺序

`NormalContactLaw::Solve` 的理论顺序为：

1. 检查几何量是否位于准入几何域。
2. 由宽度与纵向弦长形成 $`b`$ 与 $`a`$。
3. 由闭式求等效高度并形成 $`\delta_{\mathrm{eq}}`$。
4. 局部排序半轴，计算 $`m`$ 与 $`K(m)`$。
5. 计算 $`p_0^{\mathrm H}`$、$`F_e`$ 与割线刚度。
6. 在激活区间内加入阻尼，并对总力施加不可受拉裁剪。
7. 完整接触模型仅对 $`N>0`$ 的斑继续计算蠕滑与切向力。

每斑的工作由一次闭式求根、一次有界算术几何平均和常数次标量运算组成。

## 5. 非光滑性与理论适用条件

- $`A`$、$`W`$ 或 $`L`$ 跨越准入几何域的边界时，法向接触状态发生分支切换。
- 互穿区间随位姿出现、消失、分裂或合并时，逐斑的 $`A`$、$`W`$ 与 $`L`$ 跳变；法向律对每个斑各自求值，不在斑之间作平滑。
- 阻尼在 $`\delta_{\mathrm{eq}}=\delta_{\mathrm{act}}`$ 处分段定义：割线刚度不随穿透趋于该阈值而消失，因此 $`v_n\neq0`$ 时 $`F_d`$ 与 $`N`$ 在该处跳跃间断，而不只是不可导。
- 不可受拉裁剪在 $`F_e+F_d=0`$ 处连续但导数不连续；组装层同时在这里改变接触斑数。
- $`a=b`$ 时局部主、次轴排序换支，但对称的椭圆积分与力值连续。
- 模型假设每个互穿区间可由半轴 $`(a,b)`$ 的等效椭圆代表，并用横截面的等效高度代理弹性趋近量。强共形接触、多点耦合、塑性、粗糙度与材料非线性不在该理论中。
- 阻尼是以当前割线刚度缩放的线性速度项。它适合表示接触耗散的低阶闭合关系，不应解释为由材料黏弹性推导出的唯一规律。

## 6. 实现映射

| 理论对象 | 主要实现 |
|---|---|
| 截面关系的闭式反解 | `EquivalentHeight`，见 [normal_contact_force.cc](../../../libs/wheel_rail_contact/src/normal_contact_force.cc) |
| 第一类完全椭圆积分 | `CompleteEllipticIntegralFirstKind`，见同一文件 |
| 等效模量、Hertz 力与阻尼 | `NormalContactLaw` 的构造与 `NormalContactLaw::Solve`，见 [normal_contact_force.cc](../../../libs/wheel_rail_contact/src/normal_contact_force.cc) |
| 几何量的来源 | `ContactGeometrySolver::Solve`，见 [contact_geometry.cc](../../../libs/wheel_rail_contact/src/contact_geometry.cc) |
| 接近速度、正载荷门与切向衔接 | `WheelRailContactModel::Evaluate`，见 [wheel_rail_contact_model.cc](../../../libs/wheel_rail_contact/src/wheel_rail_contact_model.cc) |
