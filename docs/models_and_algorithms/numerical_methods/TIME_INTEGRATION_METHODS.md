[English](TIME_INTEGRATION_METHODS.en.md)

# BDF、Radau5、Newmark 与 Zhai 时间积分方法

同一组动力学方程可以有两种积分形式。BDF 和三阶段五阶 Radau IIA（Radau5）直接推进一阶状态方程。Newmark 平均加速度法和 Zhai 简单显式法把机械运动写成坐标的二阶方程，与内变量的一阶方程联立推进。

本篇先说明两种形式之间的变换，再分别讨论各方法的离散、精度与稳定性，然后说明步内采样、输入改变后的处理，以及系统带有约束时怎样修正每一步的末端。第 4.1、5.1 节中 ORVD 未采用的经典形式标为 **仅理论**。

## 1. 方程形态与共同记号

### 1.1 一阶状态方程

沿用[坐标与记号约定](../CONVENTIONS_AND_NOTATION.md)第 5.1 节的连续状态 $`x`$，本篇按一阶初值问题的惯例将它记为 $`y`$，维数记为 $`n_x`$。

BDF 和 Radau5 直接作用于一阶初值问题

```math
\dot y=f(t,y),
\qquad
y(t_0)=y_0,
\qquad
y\in\mathbb R^{n_x}.
```

ORVD 的连续状态写成

```math
y=
\begin{bmatrix}
q\\v\\z
\end{bmatrix},
\qquad
\dot y=
\begin{bmatrix}
N(q)v\\a(t,q,v,z)\\g(t,q,v,z)
\end{bmatrix}.
```

$`q`$ 是广义位置，$`v`$ 是广义速度。自由体以四元数表示姿态时，二者维数不同，位置导数由 $`\dot q=N(q)v`$ 给出。其余连续状态 $`z`$ 满足一阶方程 $`\dot z=g(t,q,v,z)`$。

加速度 $`a`$ 与内变量导数 $`g`$ 在同一时刻、同一试算状态上求值。以[线性 Maxwell 元件](../force_elements/SERIES_SPRING_VISCOUS_DAMPER.md)为例，当前内力 $`F`$ 影响机械加速度，而 $`F`$ 和两端沿作用轴的相对速度 $`v_{\mathrm{rel}}`$ 共同决定内力的变化率

```math
\dot F=k\,v_{\mathrm{rel}}-\frac{k}{c}F.
```

这里 $`k>0`$ 和 $`c>0`$ 分别是弹簧刚度和黏性阻尼系数。两端相对静止时，$`F`$ 以时间常数 $`c/k`$ 衰减。第 4.6、5.3 节将用这个例子说明两种方法如何处理快速衰减。[双斜率阻尼元件](../force_elements/POINT_TO_POINT_SERIES_SPRING_BILINEAR_DAMPER.md)的内力方程虽为非线性，仍以同样的方式与机械运动耦合。

### 1.2 二阶机械方程

经典 Newmark 和 Zhai 方法通常从二阶机械方程出发：

```math
M(u)a+C(u,v)v+f_{\mathrm{int}}(u,v,z)=p(t),
\qquad
\dot u=v.
```

这里 $`u`$ 是欧氏位移，与第 4.1、5.1 节的用法一致，不是第 1.1 节的广义位置 $`q`$；$`a`$ 是加速度，$`p`$ 是外载荷。$`M`$ 是系统质量矩阵；$`C(u,v)v`$ 汇集科氏、离心等速度相关惯性项以及黏性阻尼；$`f_{\mathrm{int}}`$ 是其余内力，含弹性恢复力与依赖内变量 $`z`$ 的力元力。

这一形式天然适合位移、速度和加速度同维的欧氏坐标。把它用于含四元数与 Ball-RPY 的多体位形有两条途径：一是在切空间中形成位形增量，再经 retraction 回到位形流形；二是改用位形坐标本身的二阶方程，在存储坐标中积分，再把端点投影回约束集。ORVD 采用第二条，见第 1.3 节；第一条在本文中为 **仅理论**。无论哪条途径，一阶内变量 $`z`$ 都需要单独指定离散方法。

### 1.3 坐标二阶形式

ORVD 的 Newmark 与 Zhai 求解器要求系统具有机械坐标。变换只涉及机械运动，$`z`$ 的各分量仍按第 1.1 节的一阶方程演化。

定义坐标速度与坐标加速度

```math
s=\dot q=N(q)v,
\qquad
b=\ddot q=N(q)\dot v+\dot N(q,v)\,v,
```

其中 $`\dot N(q,v)`$ 是 $`N(q)`$ 沿运动的时间导数。对自由体的四元数块，$`s`$ 的对应四个分量是存储四元数的时间导数，与物理角速度不同维；对单轴关节、Ball-RPY 与平动坐标，$`s`$ 就是对应坐标的时间导数。

用坐标状态 $`(q,s,z)`$ 代替物理状态 $`(q,v,z)`$，完整右端改写为

```math
\dot q=s,
\qquad
\dot s=B(t,q,s,z),
\qquad
\dot z=G(t,q,s,z),
```

```math
B(t,q,s,z)=N(q)\,a\left(t,q,N^{+}(q)s,z\right)+\dot N\left(q,N^{+}(q)s\right)N^{+}(q)s,
\qquad
G(t,q,s,z)=g\left(t,q,N^{+}(q)s,z\right).
```

这里 $`a`$、$`g`$ 是第 1.1 节右端的 $`\dot v`$ 与 $`\dot z`$ 分量，$`N^{+}(q)`$ 是速率映射的左伪逆，见[多体动力学方程](../multibody_dynamics/MULTIBODY_EQUATIONS_OF_MOTION.md)第 3.1 节。在精确解上 $`s`$ 位于 $`N(q)`$ 的值域内，$`N^{+}`$ 恰好还原物理速度。Newton 试算和显式预测会产生不在该值域内的 $`s`$，例如四元数块带有沿 $`q`$ 方向的径向分量；此时 $`N^{+}`$ 先把 $`s`$ 投到值域上再还原速度。这一延拓允许在合法位形域内使用非切向的坐标速度试算，并在精确解上与原方程一致；它不扩大速率映射、接触几何或其他物理求值的定义域。

实际求值时，先由 $`s`$ 还原 $`v`$，再用第 1.1 节的完整右端同时求得 $`\dot v`$ 和 $`\dot z`$。将 $`\dot v`$ 代入坐标加速度公式得到 $`B`$，而 $`\dot z`$ 直接给出 $`G`$。质量矩阵只出现在前向动力学内部，见多体篇第 6 节的铰接体算法。积分公式本身无需形成质量矩阵或以它为系数求解线性方程。

坐标形式的代价是四元数的存储范数不再由离散方程保证。对每个四元数块，精确流满足 $`q^{\mathsf T}s=0`$，存储范数守恒；离散更新一般会使范数漂移。ORVD 在每个接受端点把四元数投影回参考范数，见第 4.4 节。零范数四元数以及 Ball-RPY 俯仰奇异域由几何与速率映射的定义域检查拒绝，积分器不作修复。

### 1.4 误差尺度

不同状态分量具有不同量纲。自适应方法可由相对容差和逐分量绝对容差形成权重

```math
w_i=\frac{1}{\mathop{\mathrm{rtol}}|y_i|+\mathop{\mathrm{atol}}\nolimits_i},
\qquad
\lVert e\rVert_{\mathrm{WRMS}}
=\sqrt{\frac{1}{n_x}\sum_{i=1}^{n_x}(w_i e_i)^2}.
```

局部误差估计在这种加权范数下决定步长调整。不同方法使用的误差估计器与控制器并不相同，因此相同的 `rtol` 和 `atol` 不代表相同的全局误差。

BDF 和 Radau5 对全部分量使用同一个相对容差，绝对容差逐分量给出。

## 2. BDF：隐式线性多步法

[CVODE 的数学说明](https://sundials.readthedocs.io/en/latest/cvode/Mathematics_link.html)给出了其变步长、变阶 BDF 形式。$`k`$ 阶 BDF 用当前未知状态和若干历史状态逼近新端点导数；固定等步长时可写成

```math
\sum_{j=0}^{k}\alpha_j y_{n+1-j}
=h f(t_{n+1},y_{n+1}).
```

### 2.1 固定等步长公式

BDF1–BDF5 的等步长公式为

```math
\begin{aligned}
\text{BDF1:}\quad
&y_{n+1}-y_n=h f_{n+1},
\\ \text{BDF2:}\quad
&\frac{3}{2}y_{n+1}-2y_n+\frac{1}{2}y_{n-1}=h f_{n+1},
\\ \text{BDF3:}\quad
&\frac{11}{6}y_{n+1}-3y_n+\frac{3}{2}y_{n-1}-\frac{1}{3}y_{n-2}=h f_{n+1},
\\ \text{BDF4:}\quad
&\frac{25}{12}y_{n+1}-4y_n+3y_{n-1}-\frac{4}{3}y_{n-2}+\frac{1}{4}y_{n-3}=h f_{n+1},
\\ \text{BDF5:}\quad
&\frac{137}{60}y_{n+1}-5y_n+5y_{n-1}-\frac{10}{3}y_{n-2}+\frac{5}{4}y_{n-3}-\frac{1}{5}y_{n-4}=h f_{n+1}.
\end{aligned}
```

这些系数只适用于固定等步长。变步长 BDF 必须根据最近的步长历史重新形成差分系数；“最大二阶”或“最大五阶”只限制可选阶数，不表示每一步都采用该阶数。

### 2.2 隐式端点与步长控制

把历史项收集后，新端点可表示为非线性残差

```math
\mathcal F_{\mathrm{BDF}}(y_{n+1})
=y_{n+1}-\gamma_{\mathrm{BDF}}f(t_{n+1},y_{n+1})
-y_{n+1}^{\mathrm{hist}}=0,
```

其中历史向量 $`y_{n+1}^{\mathrm{hist}}`$ 由已接受的状态决定，$`\gamma_{\mathrm{BDF}}`$ 由当前步长和 BDF 系数决定。Newton 或 modified Newton 迭代求解

```math
\left(I_{n_x}-\gamma_{\mathrm{BDF}}J\right)\delta
=-\mathcal F_{\mathrm{BDF}},
\qquad
J=\frac{\partial f}{\partial y},
\qquad
y^{(m+1)}=y^{(m)}+\delta.
```

一个自适应 BDF 步依次完成历史外推、非线性求解、局部误差估计以及步长和阶数选择。只有接受新端点后，方法历史才滚动到下一步；状态方程或外部保持量改变后，旧历史不再表示同一初值问题，必须从当前端点重建。

### 2.3 差分 Jacobian 的形成

第 2.2 节的迭代矩阵 $`I_{n_x}-\gamma_{\mathrm{BDF}}J`$ 需要 $`J=\partial f/\partial y`$，ORVD 以差分形成它。差分对象是第 1.1 节的完整右端 $`f(t,\cdot)`$，即整个映射 $`[q;v;z]\mapsto[N(q)v;\dot v;\dot z]`$：多体前向动力学与全部载荷源都在被差分的函数之内。差分在求解器请求线性化的试算点 $`(t,y)`$ 上进行，$`t`$ 与全部不属于连续状态的输入（例如保持输入与力律的参数）在整批列求值中保持不变，每次只改动连续状态的一个存储分量，逐列取单边差商

```math
J_{:,j}\approx\frac{f(t,\,y+\Delta_j\mathbf e_j)-f(t,\,y)}{\Delta_j},
\qquad j=1,\dots,n_x,
```

其中 $`\mathbf e_j`$ 是第 $`j`$ 个坐标单位向量，$`f(t,y)`$ 是该点的基线导数。扰动按存储值施加：$`q`$ 中每个四元数的四个分量也各自作为普通标量加上 $`\Delta_j`$，不作单位球面投影，右端按被扰动后的存储值求值（位置导数映射同样按存储值使用四元数，见[多体动力学方程](../multibody_dynamics/MULTIBODY_EQUATIONS_OF_MOTION.md)第 3.1 节）。所得的列因此是实现所定义的 $`f`$ 对该存储分量的偏导数，其中包含右端对非单位四元数的延拓方式，而不是单位四元数流形上的切向导数；对 $`v`$、$`z`$ 以及非四元数的位置坐标，两种理解一致。

增量 $`\Delta_j`$ 沿用 CVODE 内建稠密差商的尺度规则（见前引的 [CVODE 数学说明](https://sundials.readthedocs.io/en/latest/cvode/Mathematics_link.html)）：

```math
\Delta_j=\max\left(\sqrt U\,\lvert y_j\rvert,\ \frac{\Delta_{\min}}{w_j}\right),
\qquad
\Delta_{\min}=
\begin{cases}
\mu\,\lvert h\rvert\,U\,n_x\,\lVert f(t,y)\rVert_{\mathrm{WRMS}}, & \lVert f(t,y)\rVert_{\mathrm{WRMS}}\neq0,
\\ 1, & \lVert f(t,y)\rVert_{\mathrm{WRMS}}=0.
\end{cases}
```

这里 $`U`$ 是 CVODE 的单位舍入，双精度下为 `DBL_EPSILON`；$`w_j`$ 是求解器本步持有、在本批差分中固定的误差权重，按第 1.4 节由 `rtol` 与 `atol` 对本步的参考状态 $`y^{(w)}`$ 形成，该参考状态不必是差分所在的试算点，$`\lVert\cdot\rVert_{\mathrm{WRMS}}`$ 是同节的加权范数；$`h`$ 是当前内部步长；$`\mu=1000`$ 是定义增量下限 $`\Delta_{\min}`$ 的无量纲常数。第一项使增量正比于分量自身的量级，是单边差商在截断误差与舍入误差之间的常规折中；第二项防止 $`y_j`$ 接近零时增量随之消失：$`\Delta_{\min}`$ 以 $`\lvert h\rvert\,\lVert f\rVert_{\mathrm{WRMS}}`$ 度量一步内状态变化的加权量级，再经 $`1/w_j=\mathop{\mathrm{rtol}}\lvert y^{(w)}_j\rvert+\mathop{\mathrm{atol}}\nolimits_j`$ 换算到第 $`j`$ 个分量的量纲。差商的分母是名义增量 $`\Delta_j`$，不是浮点求和后实际实现的增量；这一点与第 3.5 节 Radau5 核的做法不同。

上面的差商默认基线与扰动点的导数出自同一个求值过程。右端含有迭代求解的子问题时，例如接触问题，同一个数学函数可以有不止一种求值过程：迭代方法不同，或者同一方法运行在不同的硬件上。各过程都在自己的停止条件下结束，所得的值彼此接近，却不逐位相同；它们之间的差不由迭代的容差直接给出，一般远大于舍入。记求解器推进时所用的求值过程为 $`f`$，各列扰动点所用的为 $`g`$。基线取自 $`f`$ 而扰动点取自 $`g`$ 时，差商分解为

```math
\frac{g(t,\,y+\Delta_j\mathbf e_j)-f(t,\,y)}{\Delta_j}
=\frac{g(t,\,y+\Delta_j\mathbf e_j)-g(t,\,y)}{\Delta_j}
+\frac{g(t,\,y)-f(t,\,y)}{\Delta_j}.
```

右端第一项是 $`g`$ 自身的差商。第二项是两种过程在同一点的差除以增量，与偏导数无关。把各列合起来，混用给差分矩阵添上一项

```math
\bigl[g(t,y)-f(t,y)\bigr]
\begin{bmatrix}1/\Delta_1&\cdots&1/\Delta_{n_x}\end{bmatrix},
```

它的秩至多为一：同一个向量 $`g(t,y)-f(t,y)`$ 按 $`1/\Delta_j`$ 进入每一列。增量按前述规则取得很小，对量级为一的分量，其第一项在双精度下约为 $`1.5\times10^{-8}`$；两种过程之间的差即使很小，除以增量之后也可能被放大到与偏导数相当，甚至更大。因此每一列差商的两端取自同一个过程，即对相同的输入给出相同浮点结果的求值，这一附加项随之消失：

- $`g`$ 与 $`f`$ 是同一过程时，求解器在该点已经算出的 $`f(t,y)`$ 就是基线，形成一次 $`J`$ 需要 $`n_x`$ 次额外的右端求值；
- $`g`$ 与 $`f`$ 不同时，先用 $`g`$ 在未扰动点求出基线 $`g(t,y)`$，各列再对它取差商，形成一次 $`J`$ 需要 $`n_x+1`$ 次额外的右端求值。

后一种情形得到的是 $`g`$ 的差分近似，它与 $`f`$ 的差分近似一般不相同。BDF 的残差仍按 $`f`$ 求值，$`J`$ 只进入 modified Newton 的迭代矩阵，影响的是迭代的收敛，不是残差方程。两种情形下，增量 $`\Delta_j`$ 都按前述规则由求解器的基线导数 $`f(t,y)`$ 形成，它只提供尺度。第 3.5 节的 Radau5 核与第 4.3 节的 Newmark 迭代各自在同一个求值过程内取差分，两端本来同法。

在实现上，这一差分有两条组织方式，二者使用同一增量规则与同一分母；各列与基线都由求解器自己的右端求值时，二者给出同一个差分矩阵。一是 CVODE 稠密线性求解器的内建差商，扰动点与基线都由求解器自己的右端求值。二是 ORVD 的自有列提供者：[`dense_finite_difference_jacobian_provider.h`](../../../libs/integrators/src/dense_finite_difference_jacobian_provider.h) 的 `DenseFiniteDifferenceJacobianProvider` 求各列的扰动导数；各列所用的求值过程与求解器的不同时，它先在未扰动点求出自己的基线，与各列一并交回。其系统实现是 [`system_continuous_state_backend.cc`](../../../libs/integrators/src/system_continuous_state_backend.cc) 的 `CalcPerturbedDerivatives`，它在独立的试算上下文中对每一列复制 $`y`$、加上 $`\Delta_j`$ 并调用第 1.1 节的完整右端。增量 $`\Delta_j`$ 与差商本身由 [`cvode_continuous_state_advancer.cc`](../../../libs/integrators/src/cvode_continuous_state_advancer.cc) 的 `EvaluateDenseJacobian` 按上式持有，基线取提供者交回的那一份，没有交回时取求解器的 $`f(t,y)`$；提供者内不含任何差分公式。

差分 Jacobian 不改变 BDF 非线性残差方程本身：$`\mathcal F_{\mathrm{BDF}}`$ 始终用求解器的右端 $`f`$ 求值，不经差分；但 $`J`$ 的误差会影响 modified Newton 迭代的收敛行为，有限精度、有限停止条件下得到的端点不保证完全相同，它也决定同一个 $`J`$ 可以复用多久。形成后的 $`J`$ 进入第 2.2 节的迭代矩阵，可在同一步的多次迭代以及相邻步之间复用，$`\gamma_{\mathrm{BDF}}`$ 改变时只需重新形成并分解 $`I_{n_x}-\gamma_{\mathrm{BDF}}J`$；何时重新差分由求解器的刷新策略决定，属于求解器设置。

### 2.4 精度与稳定性

- 对足够光滑的问题，$`k`$ 阶 BDF 的局部截断误差为 $`O(h^{k+1})`$，全局误差为 $`O(h^k)`$。
- BDF1 和 BDF2 是 A-stable；BDF3–BDF5 不再覆盖整个左半平面，但仍可用于刚性问题。
- BDF 是多步法，需要启动历史；接触切换或力律折点会削弱高阶收敛。
- 稠密输出来自最近内部步的历史多项式，其定义域不能超出该内部步。

### 2.5 ORVD 中的实现

[`cvode_continuous_state_advancer.cc`](../../../libs/integrators/src/cvode_continuous_state_advancer.cc) 的 `CvodeContinuousStateAdvancer` 以 `CV_BDF` 构造 CVODE 后端，并把最大阶数固定为 2 或 5；最大阶数 2 与 5 分别对应公共配置中的两个方法选项。完整 $`[q;v;z]`$ 状态到系统右端的映射见第 1.1 节所引的 `SystemRhsBridge::CalcTimeDerivatives`。稠密输出由 CVODE 在最近一个内部步上的历史多项式给出。系统带有约束时，每个内部步的端点另作第 7 节的修正，Radau5 同样如此。

## 3. Radau5：三阶段五阶 Radau IIA

本文所称 Radau5 是[Hairer 的 RADAU5](https://www.unige.ch/~hairer/software.html)所采用的三阶段五阶 Radau IIA 配点法。令

```math
c_1=\frac{4-\sqrt6}{10},
\qquad
c_2=\frac{4+\sqrt6}{10},
\qquad
c_3=1.
```

### 3.1 Butcher 表与阶段方程

方法的 Butcher 表由上述节点 $`c_i`$、系数矩阵 $`A=(a_{ij})`$ 与权重 $`b`$ 组成：

```math
A=
\begin{bmatrix}
\frac{88-7\sqrt6}{360} & \frac{296-169\sqrt6}{1800} & \frac{-2+3\sqrt6}{225}
\\ \frac{296+169\sqrt6}{1800} & \frac{88+7\sqrt6}{360} & \frac{-2-3\sqrt6}{225}
\\ \frac{16-\sqrt6}{36} & \frac{16+\sqrt6}{36} & \frac{1}{9}
\end{bmatrix},
\qquad
b^{\mathsf T}=
\begin{bmatrix}
\frac{16-\sqrt6}{36} & \frac{16+\sqrt6}{36} & \frac{1}{9}
\end{bmatrix}.
```

三个阶段同时满足

```math
Y_i=y_n+h\sum_{j=1}^{3}a_{ij}f(t_n+c_jh,Y_j),
\qquad i=1,2,3.
```

权重等于 $`A`$ 的最后一行，因此方法 stiffly accurate：

```math
y_{n+1}=y_n+h\sum_{i=1}^{3}b_i f(t_n+c_i h,Y_i)=Y_3.
```

### 3.2 耦合 Newton 求解

由于 $`A`$ 不是下三角矩阵，三个阶段构成耦合非线性系统。将三个阶段残差堆叠为 $`\mathcal F_{\mathrm{stage}}`$，简化 Newton 的原始线性化为

```math
\left(I_3\otimes I_{n_x}-hA\otimes J\right)\Delta
=-\mathcal F_{\mathrm{stage}}.
```

直接分解该 $`3n_x\times3n_x`$ 系统并非必要。利用 $`A^{-1}`$ 的一个实特征值和一对共轭复特征值，可以把它变换为一个实 $`n_x\times n_x`$ 系统与一个复 $`n_x\times n_x`$ 系统。阶段状态仍分别求值右端，Jacobian 与线性分解则可在若干 Newton 迭代或相邻步骤间复用。

### 3.3 误差控制与稠密输出

Radau5 主公式为五阶，stage order 为 3。完整求解器还必须规定阶段初值、局部误差估计、步长控制以及配点多项式稠密输出；这些算法共同决定实际的 Radau5 推进，而不只是一张 Butcher 表。高阶结论要求解足够光滑，接触状态切换处不能假定仍观察到五阶收敛。

### 3.4 稳定性

对线性测试方程 $`y'=\lambda y`$，令 $`\zeta=h\lambda`$，稳定函数为

```math
\mathcal R(\zeta)=
\frac{1+\frac{2}{5}\zeta+\frac{1}{20}\zeta^2}
{1-\frac{3}{5}\zeta+\frac{3}{20}\zeta^2-\frac{1}{60}\zeta^3}.
```

该方法是 A-stable，并且当左半平面的 $`|\zeta|\to\infty`$ 时有 $`\mathcal R(\zeta)\to0`$，所以也是 L-stable。L-stability 使强衰减刚性模态在大步长极限下被压低，但不消除非光滑点带来的阶数退化。

### 3.5 ORVD 中的实现

[`radau5_core.cc`](../../../external/radau5/src/radau5_core.cc) 的 `radau5::Core::AdvanceOneAcceptedStepToward` 只实现常微分方程形式 $`y'=f(t,y)`$：经典 RADAU5 接口意义上的 ODE 质量矩阵取单位阵，源码中不设该项，也不支持一般质量矩阵形式；此处与第 1.2 节的机械质量矩阵 $`M(u)`$ 无关。该核心使用稠密 Jacobian、三阶段五阶 Radau IIA、自适应误差控制和最近成功步的配点稠密输出，并用一个实线性系统和一个复线性系统完成简化 Newton 迭代。[`radau5_continuous_state_advancer.cc`](../../../libs/integrators/src/radau5_continuous_state_advancer.cc) 的 `Radau5ContinuousStateAdvancer` 把该核心接到与 BDF 相同的完整一阶状态右端。Radau5 同样作为公共配置中的一个方法选项。

Radau5 核自行形成第 3.2 节所需的稠密 Jacobian，不借用第 2.3 节的列提供者：`radau5::Core` 的 `ComputeJacobian` 在当前已接受端点 $`(t_n,y_n)`$ 上对同一完整右端逐列取单边差商，扰动同样按存储分量施加，$`t_n`$ 与不属于连续状态的输入保持不变。第 $`j`$ 列的名义增量为

```math
\Delta_j=\sqrt{U_R\max\left(10^{-5},\lvert y_j\rvert\right)},
\qquad
U_R=10^{-16},
```

其中 $`U_R`$ 是该核的舍入单位常量，与第 2.3 节 CVODE 的 $`U`$ 含义不同，两者不可互相代入；常数 $`10^{-5}`$ 给根号内的量级设下限，使 $`\lvert y_j\rvert`$ 很小时增量不随之消失。与第 2.3 节不同，分母不取名义增量，而取实际可表示增量：同文件的 `SelectRepresentablePerturbation` 先在浮点算术中形成扰动值 $`\hat y_j=y_j+\Delta_j`$，若该和未改变存储值则改取与 $`y_j`$ 相邻的可表示数，再令 $`\tilde\Delta_j=\hat y_j-y_j`$，于是

```math
J_{:,j}\approx\frac{f(t_n,\hat y)-f(t_n,y_n)}{\tilde\Delta_j},
```

其中 $`\hat y`$ 只在第 $`j`$ 个分量上与 $`y_n`$ 不同。这样分母与实际施加的扰动一致，避免名义分母与实际扰动不匹配；右端求值本身的舍入误差仍在差商之中。所得 $`J`$ 进入第 3.2 节的实系统与复系统，并按该节所述在 Newton 迭代与相邻步之间复用。

## 4. Newmark：平均加速度法

### 4.1 参考理论：Newmark 家族

本节给出经典理论，作为第 4.2 至 4.6 节的出处。ORVD 只实现其中 $`\beta=1/4`$、$`\gamma=1/2`$ 的平均加速度成员；一般参数族、以有效刚度表达的线性解法和 $`\beta=0`$ 的显式分支为 **仅理论**。

[Newmark 方法](https://doi.org/10.1061/JMCEA3.0000098)以端点加速度参数化位移和速度更新。给定 $`u_n`$、$`v_n`$、$`a_n`$ 与两个无量纲参数 $`\beta`$、$`\gamma`$，其基本公式为

```math
u_{n+1}=u_n+h v_n+h^2\left[\left(\frac12-\beta\right)a_n+\beta a_{n+1}\right],
```

```math
v_{n+1}=v_n+h\left[(1-\gamma)a_n+\gamma a_{n+1}\right].
```

隐式 Newmark 还要求新端点满足动力学平衡

```math
\mathbf r^{\mathrm{eq}}_{n+1}
=p_{n+1}-M a_{n+1}-C v_{n+1}
-f_{\mathrm{int}}(u_{n+1},v_{n+1},z_{n+1})=0,
```

初始加速度由初始动力学平衡 $`M a_0=p_0-Cv_0-f_{\mathrm{int}}(u_0,v_0,z_0)`$ 确定。

对常量 $`M,C,K`$、$`f_{\mathrm{int}}=Ku`$ 且 $`\beta>0`$ 的系统，定义 $`\kappa_0=1/(\beta h^2)`$、$`\kappa_1=\gamma/(\beta h)`$，则以 $`u_{n+1}`$ 为未知量的有效刚度为

```math
K_{\mathrm{eff}}=K+\kappa_1C+\kappa_0M.
```

非线性系统以端点平衡残差迭代；若 $`M`$、$`C`$ 或载荷依赖状态，一致切线还要包含这些项对 $`u_{n+1}`$ 的导数。$`\beta=0`$ 属于显式分支，不能使用含 $`1/\beta`$ 的有效刚度公式。

参数、精度与稳定性：

- $`\gamma=1/2`$ 时，标准 Newmark 家族为二阶；$`\gamma>1/2`$ 引入算法耗散并通常降为一阶。
- 对线性无阻尼系统，$`2\beta\ge\gamma\ge1/2`$ 是常用的无条件稳定条件。
- $`\beta=1/4,\gamma=1/2`$ 是平均加速度法；它对线性无阻尼振子无条件稳定且没有算法耗散。
- $`\beta=1/6,\gamma=1/2`$ 是线性加速度法，其稳定性受步长限制。

### 4.2 ORVD 的坐标形式

把第 1.3 节的坐标系统代入 $`\beta=1/4`$、$`\gamma=1/2`$ 的更新式，并对 $`z`$ 采用梯形离散：

```math
q_1=q_0+h s_0+\frac{h^2}{4}(b_0+b_1),
\qquad
s_1=s_0+\frac h2(b_0+b_1),
\qquad
z_1=z_0+\frac h2(g_0+g_1).
```

其中下标 0 表示已接受端点，$`b_0`$、$`g_0`$ 是在该端点求得的 $`B`$、$`G`$；$`b_1`$、$`z_1`$ 为未知量。把 $`s_1`$ 代回 $`q_1`$ 可得

```math
q_1=q_0+\frac h2\,(s_0+s_1),
```

因此，在端点方程精确求解且尚未执行投影时，这一格式等价于对一阶系统 $`(q,s,z)`$ 使用梯形法则；该代数等价不限于线性系统。内变量与机械变量使用同一个离散规则。有限的求解残差和端点投影对实际发布状态的影响，须与基础格式的精度和稳定性质分开考虑，见第 4.4、4.6 节。

端点方程写成未知量 $`x=(b_1,z_1)`$ 的残差

```math
\mathcal R(x)=
\begin{bmatrix}
b_1-B(t_1,q_1,s_1,z_1)
\\ z_1-z_0-\frac h2\left(g_0+G(t_1,q_1,s_1,z_1)\right)
\end{bmatrix}
=0,
```

其中 $`q_1`$、$`s_1`$ 按上式由 $`b_1`$ 给出，$`t_1`$ 是第 6.1 节确定的端点时刻。与有效刚度形式不同，这里不把动力学拆成 $`M`$、$`C`$、$`K`$ 的线性结构，而是对完整残差做 Newton 迭代；接触、力元与主动载荷的全部非线性都保留在 $`B`$、$`G`$ 之内。

### 4.3 带尺度的 Newton 迭代

迭代从预测值 $`b_1^{(0)}=b_0`$、$`z_1^{(0)}=z_0+h\,g_0`$ 开始。每个残差分量配一个尺度 $`\rho_i`$，每个未知量配一个参考量级 $`r_j`$，残差用缩放最大范数度量：

```math
\lVert\mathcal R\rVert_{\rho}=\max_i\frac{\lvert\mathcal R_i\rvert}{\rho_i}.
```

若预测值满足 $`\lVert\mathcal R\rVert_{\rho}\le1`$，则直接接受。此时修正量为零，收紧修正尺度不会改变这一判断。

否则每次迭代都在当前迭代点重新形成 $`\partial\mathcal R/\partial x`$ 的前向差分。第 $`j`$ 列的名义增量为

```math
\Delta_j=\sqrt{U}\,\max\left(\lvert x_j\rvert,\,r_j\right),
```

$`U`$ 取双精度常量 `DBL_EPSILON`。与第 3.5 节 Radau5 核相同，分母取浮点加法后实际实现的增量；若加法不改变存储值，则改取相邻的可表示数。缩放后的线性系统为

```math
\hat J_{ij}=\frac{r_j}{\rho_i}\,\frac{\partial\mathcal R_i}{\partial x_j},
\qquad
\hat J\,\hat\delta=-\left(\frac{\mathcal R_i}{\rho_i}\right)_i,
\qquad
\delta_j=r_j\,\hat\delta_j,
```

以全主元 LU 求解后令 $`x\leftarrow x+\delta`$。加速度修正 $`\delta b`$ 通过第 4.2 节的更新式改变端点位置和坐标速度，内变量修正 $`\delta z`$ 直接改变端点内变量。三者合成修正范数

```math
\lVert\delta\rVert_{\mathrm{corr}}=
\max\left(
\max_i\frac{h^2\lvert\delta b_i\rvert}{4\,\pi_i},\;
\max_i\frac{h\,\lvert\delta b_i\rvert}{2\,\sigma_i},\;
\max_k\frac{\lvert\delta z_k\rvert}{\zeta_k}
\right),
```

$`\pi_i`$、$`\sigma_i`$、$`\zeta_k`$ 分别为位置修正、坐标速度修正与内变量修正尺度。迭代在 $`\lVert\mathcal R\rVert_{\rho}\le1`$ 且 $`\lVert\delta\rVert_{\mathrm{corr}}\le1`$ 时接受。

各尺度的量纲由它所度量的量决定。机械部分的修正尺度对应 $`q`$ 和 $`s=\dot q`$，残差尺度和参考量级对应坐标加速度 $`b`$。平动、角度、四元数分别取值，四元数的尺度还要乘以最近一次成功初始化时该块的存储范数。对于内变量，残差是第 4.2 节中状态增量与梯形积分值之差，因此每个 $`z_k`$ 的修正尺度、残差尺度和参考量级都与 $`z_k`$ 同量纲。

迭代达到上限仍未接受时，本次尝试被拒绝并交给第 4.5 节处理。差分矩阵奇异、出现非有限值、右端或投影求值失败都不属于可恢复情形；带约束的系统有例外，见第 7.3 节。

### 4.4 端点投影

候选状态满足接受判据后，对每个自由体的四元数块做位置与坐标速度的配对投影

```math
\hat q=\frac{q_1}{\lVert q_1\rVert}\,\lVert q_{\mathrm{ref}}\rVert,
\qquad
\hat s=N(\hat q)\,N^{+}(q_1)\,s_1.
```

位置按比例缩放回参考范数；坐标速度先在投影前的位形上还原为物理角速度，再在投影后的位形上映回坐标速度，所以物理角速度不变，且 $`\hat s`$ 与 $`\hat q`$ 正交。其他坐标块不参与投影。$`q_{\mathrm{ref}}`$ 是最近一次成功初始化时的存储四元数。

若投影改变了候选状态，就在投影后的端点重新求 $`B`$、$`G`$，否则沿用最后一次残差求值时得到的导数。下一步使用的 $`b_1`$、$`g_1`$ 始终是接受端点的 $`B`$、$`G`$。加速度未知量与 $`B`$ 之差只在投影前受残差尺度约束，$`G`$ 则由端点状态直接求得。

系统带有约束时，端点投影还包括第 7 节的修正：四元数恢复参考范数之后，先把位置与广义速度修正到约束上，再把速度映回坐标速度。这时各坐标块都可能改变。

### 4.5 有界缩步恢复

设名义步长 $`H`$ 同时是最大步长。一次尝试在核自身的 Newton 迭代达到上限时被拒绝，没有约束的系统只有这一种情形，带约束的系统另有第 7.3 节所列的几种。处理规则为：

- 被拒绝的尝试步长为 $`h`$ 时，从同一接受端点以 $`h/2`$ 重试；接受态、端点导数、投影参考与尺度都不变。
- 重试步长不得小于 $`H/1024`$；若下一次重试会低于该下限，本次推进失败。
- 每连续接受并发布两个子步，计划步长加倍，最多回到 $`H`$。
- 步长改变后，时间网格以当前接受端点为新起点重建，见第 6.1 节。
- 真实停止边界造成的短步按实际剩余时间首次尝试，可以小于下限；它的成功计入连续成功数，但不把计划步长改为该短步。
- 成功同步把计划步长恢复为 $`H`$。

每次重试都以实际步长求解第 4.2 节的同一端点方程，收敛后执行同样的端点投影；恢复不更换离散公式。第 4.6 节的性质仍须在各自的适用条件下理解。这一机制只在一次尝试不能完成时作出反应，不估计局部截断误差，也不据此调整步长；它不是误差自适应，也不提供全局精度保证。

### 4.6 数学性质与适用条件

**基础格式。** 端点方程精确求解且不作投影时，梯形法则为二阶、A 稳定、非 L 稳定。对线性无阻尼振子 $`\ddot u=-\omega^2u`$、$`\omega>0`$，放大矩阵的谱半径对任意 $`h\omega`$ 都等于 1，因而无条件稳定且没有算法耗散。相对相位误差在 $`h\omega\to0`$ 时为 $`O((h\omega)^2)`$。

第 1.1 节中两端相对静止的 Maxwell 元件满足 $`\dot z=-\lambda z`$，其中 $`z=F`$、$`\lambda=k/c`$。梯形法则的单步放大因子为 $`(1-h\lambda/2)/(1+h\lambda/2)`$。当 $`h\lambda\gg1`$ 时它趋于 $`-1`$，快速衰减的模态在数值解中可能交替变号而迟迟不消失。

**求解精度。** 同一衰减方程的预测值为 $`z_1^{(0)}=(1-h\lambda)z_0`$。代入第 4.2 节的端点方程，残差绝对值为 $`(h\lambda)^2\lvert z_0\rvert/2`$。减小步长会使预测值更容易通过固定的残差判据。若每步都直接接受预测值，内变量就按显式 Euler 公式递推，通常只有一阶精度。由于第 4.3 节取 $`b_1^{(0)}=b_0`$，直接接受预测值时，投影前的坐标速度也按显式 Euler 公式更新为 $`s_1=s_0+h b_0`$。

要在光滑区间观察到二阶收敛，非线性求解误差也须随步长减小而得到相应控制。分析多体系统的实际误差时，还要考虑端点投影、接触切换、力律折点与缩步后的实际步长。

### 4.7 与经典形式的对照

| 项目 | 经典 Newmark | ORVD 采用 |
|---|---|---|
| 变量 | 欧氏位移、速度、加速度 $`u,v,a`$ | 存储坐标 $`q`$、坐标速度 $`s`$、坐标加速度 $`b`$ |
| 参数 | 一般 $`\beta,\gamma`$ | 固定 $`\beta=1/4`$、$`\gamma=1/2`$ |
| 加速度 | 由 $`Ma=p-Cv-f_{\mathrm{int}}`$ 给出 | 由前向动力学与坐标二阶映射给出 $`B`$ |
| 端点方程 | 平衡残差；线性情形用有效刚度 | 完整残差 $`\mathcal R(b_1,z_1)`$，每次迭代重建差分 Jacobian |
| 内变量 | 通常不含 | $`z`$ 用梯形离散，与端点方程联立 |
| 四元数 | 需另行规定 | 存储分量积分，端点配对投影 |
| 步长 | 更新式使用本步的 $`h`$，不规定恢复策略 | 名义步长加有界缩步恢复 |

## 5. Zhai 简单显式二步法

### 5.1 参考理论

本节给出经典理论，作为第 5.2、5.3 节的出处。ORVD 只采用常规步 $`\varphi=\psi=1/2`$ 与启动步 $`\varphi=\psi=0`$ 两组参数；其他参数取值为 **仅理论**。

[Zhai 简单显式法](https://doi.org/10.1002/(SICI)1097-0207(19961230)39:24%3C4199::AID-NME39%3E3.0.CO;2-Y)使用当前和前一端点的加速度，并引入两个无量纲参数 $`\varphi`$、$`\psi`$：

```math
u_{n+1}=u_n+h v_n+\left(\frac12+\psi\right)h^2a_n-\psi h^2a_{n-1},
```

```math
v_{n+1}=v_n+(1+\varphi)h a_n-\varphi h a_{n-1}.
```

随后由动力学方程显式求新加速度：

```math
a_{n+1}=M^{-1}\left[p_{n+1}-C v_{n+1}-f_{\mathrm{int}}(u_{n+1},v_{n+1})\right].
```

这里的“显式”表示在求 $`a_{n+1}`$ 之前，$`u_{n+1}`$ 与 $`v_{n+1}`$ 已由历史量确定。原文要求对角质量矩阵，目的是逐自由度直接算出加速度、不求解联立方程；这是计算组织方式的要求，不是物理假设。

二步法在初始时没有 $`a_{-1}`$。常用自启动取 $`\varphi=\psi=0`$：

```math
u_1=u_0+h v_0+\frac12h^2a_0,
\qquad
v_1=v_0+h a_0,
```

其中 $`a_0`$ 由初始动力学平衡给出。正常步骤常取 $`\varphi=\psi=1/2`$。只有新端点成为方法历史后，$`a_n`$ 与 $`a_{n-1}`$ 才向前滚动；改变步长或状态方程时，等步长二步系数不能继续沿用。

精度与稳定性：

- $`\varphi=\psi=1/2`$ 的常用形式为二阶。对无阻尼线性振子，放大矩阵的谱半径在 $`h\omega<2`$ 时等于 1，没有数值耗散但存在相位误差；$`h\omega>2`$ 时不稳定。这是原文针对无阻尼单自由度问题给出的结论。
- 对常量线性系统 $`M\ddot u+Ku=0`$，若 $`M`$、$`K`$ 均对称正定，可经实模态变换解耦为无阻尼标量振子，逐模态应用上式得到 $`h\omega_{\max}<2`$。这是该界推广到多自由度的一组充分条件。含陀螺项、非保守力或内变量耦合时，不能直接套用这一解耦结论。
- 有阻尼时稳定域另有限制。对孤立标量衰减 $`\dot v=-\mu v`$、$`\mu>0`$，速度更新等同于二阶 Adams–Bashforth，衰减稳定区间为 $`0<h\mu<1`$；强阻尼时间尺度也可能限制步长。
- 对一般耦合系统的线性稳定性分析，应从实际两步递推构造增广放大矩阵，检查其谱半径及单位圆上的根条件。位置行与速度行的离散系数不同，不能仅把一阶物理 Jacobian 的特征值代入统一的标量稳定域。接触刚度、阻尼和一阶内变量都可能影响这一判据。
- 原始公式是固定等步长方法；变步长、缩短末步和稠密输出都需要另行定义。

### 5.2 ORVD 的坐标形式

对第 1.3 节的坐标系统，常规步取 $`\varphi=\psi=1/2`$，内变量采用二阶 Adams–Bashforth：

```math
q_1=q_0+h s_0+h^2\left(b_0-\frac12 b_{-1}\right),
\qquad
s_1=s_0+h\left(\frac32 b_0-\frac12 b_{-1}\right),
\qquad
z_1=z_0+h\left(\frac32 g_0-\frac12 g_{-1}\right).
```

初始化或同步后的第一步采用自启动式。若本步与上一步的实际步长不同，也按此式推进

```math
q_1=q_0+h s_0+\frac{h^2}{2}\,b_0,
\qquad
s_1=s_0+h\,b_0,
\qquad
z_1=z_0+h\,g_0,
```

即 $`\varphi=\psi=0`$ 与内变量的显式 Euler。形成 $`q_1`$、$`s_1`$ 后先做第 4.4 节的端点投影，再在投影后的端点求一次 $`B`$、$`G`$，作为下一步的历史。每个成功步求一次完整右端，不进行 Newton 迭代，也不形成差分 Jacobian。

前向动力学直接给出加速度，因此质量矩阵即使非对角，时间递推仍是显式的。前向动力学本身仍需做线性代数运算。

### 5.3 数学性质与适用条件

**有限时间内的精度。** 在光滑区间上，常规步的局部状态误差为 $`O(h^3)`$，启动步的速度与内变量误差为 $`O(h^2)`$。在固定时间窗内逐渐减小步长时，若启动次数有界、误差传播稳定且各次事件处理一致，整体仍可达到二阶。固定的事件日程满足这一计数条件。若每步都因同步或步长改变而重新启动，速度和内变量持续使用 Euler 更新，通常只剩一阶精度。端点投影、接触切换与力律折点也会影响实际误差。

**等步递推的稳定性。** 第 5.1 节的 $`h\omega_{\max}<2`$ 适用于可解耦的无阻尼振子。对第 1.1 节中单独衰减的 Maxwell 内力，二阶 Adams–Bashforth 递推要求 $`0<h<c/k`$ 才能保证衰减。机械运动与内变量耦合时，应对包含历史量的完整递推分析稳定性。

**周期性重启。** 即使物理状态没有跳变，清除历史也会改变长期稳定性。考虑无阻尼振子 $`\ddot q=-\omega^2q`$，步长恒为 $`h`$，每隔 $`m\ge1`$ 步清除历史，保持方程与状态不变，且不作投影。记 $`r=\omega h>0`$、$`w_n=h s_n`$。由第 5.2 节，启动步满足

```math
\begin{bmatrix}q_1\\w_1\end{bmatrix}
=\begin{bmatrix}1-r^2/2&1\\-r^2&1\end{bmatrix}
\begin{bmatrix}q_0\\w_0\end{bmatrix}.
```

将位置更新式减去 $`w`$ 的更新式。启动步与常规步都满足 $`q_{n+1}-w_{n+1}=(1+r^2/2)q_n`$。因此在启动之后，可用 $`(q_n,q_{n-1})`$ 等价地表示 $`(q_n,w_n)`$。常规步化为 $`q_{n+1}=(2-r^2)q_n-q_{n-1}`$，其递推矩阵的行列式为 1。从 $`(q_0,w_0)`$ 到 $`(q_m,w_m)`$ 的周期映射 $`P_m`$ 的行列式因此等于启动矩阵的行列式。它也是两个特征值的乘积，由此可得谱半径的下界。

```math
\det P_m=1+\frac{r^2}{2},\qquad
\rho(P_m)\ge\sqrt{1+\frac{r^2}{2}}>1.
```

即使 $`0<r<2`$，以固定步长反复重启也存在增长模态。若固定重启周期 $`mh`$ 和终止时刻，减小步长时重启次数保持不变，每个周期的相平面面积放大因子为 $`1+O(h^2)`$。因此，长期存在增长模态与有限时间内的二阶收敛可以同时成立。

### 5.4 与经典形式的对照

| 项目 | 经典 Zhai | ORVD 采用 |
|---|---|---|
| 变量 | 欧氏位移、速度、加速度 $`u,v,a`$ | 存储坐标 $`q`$、坐标速度 $`s`$、坐标加速度 $`b`$ |
| 参数 | 一般 $`\varphi,\psi`$ | 常规步 $`1/2`$，启动步 $`0`$ |
| 加速度 | $`M^{-1}(\cdots)`$，宜用对角 $`M`$ | 前向动力学与坐标二阶映射 |
| 内变量 | 通常不含 | $`z`$ 用 AB2，启动步用 Euler |
| 四元数 | 需另行规定 | 端点配对投影后再求值 |
| 启动 | 首步自启动 | 首步、步长改变后与同步后自启动 |

## 6. 坐标形式方法的共同部分

### 6.1 时间网格与停止步

两种方法都用网格起点 $`t_{\mathrm a}`$ 与整数步号 $`k`$ 构造端点时刻 $`t_k=t_{\mathrm a}+k\,h`$，以一次融合乘加计算，不累加浮点步长。若某个网格端点与外部停止时刻只相差浮点舍入的量级，端点直接取停止时刻；此时公式系数仍用 $`h`$，右端求值用该端点时刻。停止时刻落在两个网格端点之间时，最后一步取实际剩余时间。步长改变或到达停止边界后，网格以当前接受端点为新起点。

### 6.2 采样插值

采样时刻不成为积分停靠点。区间内的样本由两端已接受的物理状态逐分量线性插值；四元数块先把两端归一化，必要时翻转其中一端使两者处于同一半球，再线性插值、归一化并乘以参考范数。区间两端逐值复制。插值不求右端，也不改变方法历史或工作量。系统带有约束时，插值所得的样本一般不满足约束，见第 7.4 节。

### 6.3 初始化与同步

初始化时，四元数块的坐标速度须与存储四元数正交。每次初始化或显式同步，两种方法都用给定的四元数作投影参考，并在给定的状态和输入下重新求 $`B`$、$`G`$。Newmark 按新的参考范数展开四元数尺度，计划步长恢复为 $`H`$。Zhai 清空两步历史，下一步使用自启动式。

## 7. 带约束系统的步末修正

### 7.1 修正的内容

系统带有[闭链约束](../multibody_dynamics/CLOSED_CHAIN_CONSTRAINTS.md)（下称约束篇）时，右端中的 $`\dot v`$ 是受约束的加速度，约束与乘子都不增加状态分量。第 1.1 节的方程仍是一阶常微分方程，各方法的离散公式都不改变。但右端只维持约束的加速度方程，有冗余时只维持其中选取的独立组合，没有使位置与速度的误差衰减的项，离散引入的误差因此可能逐步积累（约束篇第 6.1 节）。所以每个内部步的端点都要修正：位置闭合到约束上，速度投影为相容的速度，内变量不变。

把这一修正记为映射 $`\mathcal P`$。方法算出的端点是 $`\tilde y_{n+1}`$，被接受的端点是

```math
y_{n+1}=\mathcal P\left(\tilde y_{n+1}\right),
\qquad
\delta_{n+1}=y_{n+1}-\tilde y_{n+1},
```

下一步从 $`y_{n+1}`$ 开始。在奇异位置之外，若这一步所用的起始状态与历史值都取自精确解，修正量 $`\delta_{n+1}`$ 便不超过局部误差的量级；它对整段运动精度的影响，见约束篇第 6.4 节。端点还须通过约束篇第 6.5 节的检查，这一步才被接受。

### 7.2 在各方法中的位置

- **BDF。** 修正在非线性求解收敛之后、误差检验之前求出，由 CVODE 的[投影步骤](https://sundials.readthedocs.io/en/latest/cvode/Mathematics_link.html#ivps-with-constraints)在每个内部步执行，误差检验仍用修正之前的估计。这一步被接受时，$`\delta_{n+1}`$ 按各阶的系数加到方法的历史多项式上，此后的预测、步长与阶数因此受到影响，这一步的稠密输出也由修正后的多项式给出。
- **Radau5。** 修正在误差检验通过之后进行。以 $`\theta\in[0,1]`$ 表示步内的位置，$`u(\theta)`$ 是以 $`\tilde y_{n+1}`$ 为终点的配点多项式，稠密输出改为 $`u(\theta)+\theta\,\delta_{n+1}`$，下一步的阶段初值也由它外推。
- **Newmark。** 修正在 Newton 迭代收敛之后进行，是第 4.4 节端点投影的一部分；端点因此改变时，重新求 $`B`$、$`G`$。
- **Zhai。** 修正在显式更新之后、求端点的 $`B`$、$`G`$ 之前进行，同样是端点投影的一部分。这两种坐标形式的方法都以修正后的端点及其导数作为下一步的历史。

### 7.3 修正不能完成时

一步走得过远，或接近约束的奇异位置时，端点可能不能闭合，或不能通过检查；试算状态远离约束时，右端也可能求不出约束力。缩短步长使试算状态靠近步首，前三种方法因此缩步重试。求差分矩阵时，扰动后的状态也可能求不出约束力。

下表限于约束力求不出、端点不能闭合或不能通过检查的情形。右端中线路投影的迭代不收敛时，BDF 与 Radau5 也按表处理，Newmark 只在系统带有约束时这样处理。力律或几何计算超出定义域等其他失败，不据此重试。

| 方法 | 试算状态或步末修正失败 | 求差分矩阵时失败 |
|---|---|---|
| BDF | 由 CVODE 缩短步长；系统带有约束时，最小内部步长取 $`10^{-12}\ \mathrm{s}`$ | 同左 |
| Radau5 | 步长减半 | 扰动减为十分之一，至多重试四次 |
| Newmark | 步长减半，下限与恢复按第 4.5 节 | 同左 |
| Zhai | 步长固定，不重试 | 不用差分矩阵 |

在已经接受的端点上求不出右端时，缩步没有用处，推进就此失败。

推进最终因约束而不能继续，并且最近一次接受的位置已经接近奇异位置时，推进在那里结束，保留已经走过的运动；判据见约束篇第 6.5 节。不重试的 Zhai 方法也是如此。因其他原因不能继续时，按推进失败处理。

### 7.4 步内的样本

方法保证的是内部步的端点满足约束。由稠密输出或第 6.2 节的插值得到的步内样本一般不满足约束，偏离取决于插值跟随运动的精度。需要满足约束的样本时，对读出的位置与速度另作同样的闭合与投影，内变量不变。这样的改动不写回方法的历史，不影响积分本身。

## 8. 方法比较与源码映射

| 方法 | 基本方程 | 主阶数 | 隐式性 | 稳定性要点 | 历史结构 |
|---|---|---:|---|---|---|
| CVODE BDF | 一阶 $`\dot y=f(t,y)`$ | 1–2 或 1–5 | 隐式 | BDF1–2 为 A 稳定 | 多步历史 |
| Radau5 | 一阶 $`\dot y=f(t,y)`$ | 5 | 三阶段全隐式 | A 稳定、L 稳定 | 单步阶段与线性化历史 |
| Newmark 平均加速度 | 坐标二阶 $`(q,s,z)`$ | 2 | 隐式，完整 Newton | 基础梯形格式 A 稳定；无阻尼振子无算法耗散 | 单步端点导数 |
| Zhai | 坐标二阶 $`(q,s,z)`$ | 2 | 显式 | 条件稳定 | 相邻两端点的 $`B`$ 与 $`G`$ |

表中阶数与稳定性指基础离散格式，适用条件见各节。ORVD 的 CVODE BDF 可选最高二阶或五阶。五种选项都推进同一组动力学方程，具体方法由[调用方显式选择](../../../libs/integrators/README.md#公共调用)。

| 理论对象 | 主要实现 |
|---|---|
| 试算状态与完整右端 | [`SystemRhsBridge::CalcTimeDerivatives`](../../../libs/integrators/src/system_rhs_bridge.cc) 将试算状态交给 [`CompiledSystemPlan::CalcStateTimeDerivatives`](../../../libs/system_assembly/src/compiled_system_plan.cc)，由后者组合[多体状态导数](../../../libs/multibody_model/include/orvd/multibody_model/multibody_model.h)与内变量导数 |
| 坐标状态与物理状态的互换、$`B`$ 与 $`G`$ 的求值、端点投影、采样插值 | `SystemCoordinateProblem` 的 `MakeCoordinateState`、`CopyPhysicalState`、`Evaluate`、`ProjectEndpoint`、`CopyLinearlyInterpolatedPhysicalState`，见 [`system_coordinate_problem.cc`](../../../libs/integrators/src/system_coordinate_problem.cc) |
| 速率映射、左伪逆与坐标二阶导 | `MultibodyModel` 的 `MapGeneralizedVelocitiesToPositionDerivatives`、`MapGeneralizedPositionDerivativesToVelocities`、`MapGeneralizedVelocityDerivativesToPositionSecondDerivatives`，见 [`multibody_model.h`](../../../libs/multibody_model/include/orvd/multibody_model/multibody_model.h) |
| 接受态、候选态、投影参考与端点提交 | `CoordinateCoreState`，见 [`coordinate_core_state.h`](../../../libs/integrators/src/coordinate_core_state.h) |
| Newmark 残差、预测值、差分 Jacobian、缩放 Newton 与修正范数 | `NewmarkCore` 实现中的 `Residual`、`Solve`、`CorrectionNorm`、`Advance`，见 [`newmark_core.cc`](../../../libs/integrators/src/newmark_core.cc) |
| Newmark 机械坐标尺度的展开与内变量尺度的装配 | [`NewmarkCoordinateLayout::Expand`](../../../libs/integrators/src/newmark_coordinate_layout.cc) |
| 有界缩步恢复 | `NewmarkRecoveryStepPolicy`，见 [`coordinate_step_policy.h`](../../../libs/integrators/src/coordinate_step_policy.h) |
| Zhai 常规步与自启动式 | `ZhaiCore` 实现中的 `AdvanceOneStep`，见 [`zhai_core.cc`](../../../libs/integrators/src/zhai_core.cc) |
| 时间网格、停止步、发布、采样与同步 | `BasicCoordinateAdvancerImplementation` 的 `ChooseStep`、`Advance`、`CopyDenseState`、`Reinitialize`，见 [`basic_coordinate_advancer.h`](../../../libs/integrators/src/basic_coordinate_advancer.h)；端点时刻判据见 [`coordinate_step_time.h`](../../../libs/integrators/src/coordinate_step_time.h) |
| 步末修正及其失败的处理 | `CompiledSystemPlan::CorrectStepEnd`，见 [`compiled_system_plan.cc`](../../../libs/system_assembly/src/compiled_system_plan.cc)；`SystemRhsBridge` 的 `CalcStepEndCorrection`、`IsRecoverableFailure`，见 [`system_rhs_bridge.cc`](../../../libs/integrators/src/system_rhs_bridge.cc)；Radau5 核的 `StepEndCorrector`，见 [`radau5_core.cc`](../../../external/radau5/src/radau5_core.cc) |
| 公共方法配置 | `NewmarkConfiguration`、`ZhaiConfiguration`，见 [`mechanical_integration_configuration.h`](../../../libs/integrators/include/orvd/integrators/mechanical_integration_configuration.h)；`SystemIntegrationConfiguration`，见 [`system_integration_configuration.h`](../../../libs/integrators/include/orvd/integrators/system_integration_configuration.h) |
