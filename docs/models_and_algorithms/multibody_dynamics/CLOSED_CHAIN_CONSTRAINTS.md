[English](CLOSED_CHAIN_CONSTRAINTS.en.md)

# 闭链约束

关节把刚体连成树，关节所允许的相对运动已经体现在坐标的选取之中，树的广义速度彼此独立，[多体动力学方程](MULTIBODY_EQUATIONS_OF_MOTION.md)（下称多体篇）因此不含约束方程。机构中有回路时，选取若干连接处切开，使其余的连接构成树，再用代数方程闭合各个切口。只要切口的方程与原来的连接等价，切在哪里就不改变机构的运动，只改变描述它所用的坐标与方程。关节之间的传动关系也由这样的方程表达。本篇说明这些方程怎样写出，维持它们的力怎样求得，方程彼此重复或在个别位置失去独立性时解有什么性质，以及数值解怎样留在约束上。

第 2 节写出三种约束及其速度、加速度形式。第 3 节由理想约束的假设导出受约束的运动方程，说明它就是 Gauss 最小约束原理。第 4 节讨论独立性：冗余与奇异位置各是什么，怎样度量、怎样分辨，冗余时取哪一组解。第 5 节给出约束反力，并说明冗余时哪些反力仍然唯一。第 6、7 节说明怎样在每一步末和起动时使状态满足约束。

## 1. 范围与记号

### 1.1 对象

对象是多体篇的刚体树，加上一组关于广义位置的代数方程

```math
g(q)=0,
\qquad
g(q)\in\mathbb R^{m}.
```

加入约束之后，仍沿用树的广义位置、广义速度与质量矩阵，约束只限制位置与速度可以取的值。约束有四个前提：只含位置，不含速度；不显含时间；双向，即在两个方向上都起作用；理想，即约束力在约束所允许的运动上不做功。随时间给定的运动、单侧接触、摩擦与非完整约束不在本篇范围内。

满足 $`g(q)=0`$ 的位置称为闭合位置。

### 1.2 记号表

| 记号 | 含义 | 来源 |
|---|---|---|
| $`q`$、$`v`$、$`N(q)`$、$`n_v`$ | 广义位置、广义速度、位置导数映射、$`v`$ 的维数 | 基座 §4.2、§4.5 |
| $`m`$、$`g`$ | 标量约束方程的个数；约束方程，它在一个位置上的值称为误差 | 本篇 §1.1 |
| $`J`$、$`\gamma`$ | 约束 Jacobian；加速度偏置 $`\gamma=\dot Jv`$ | 本篇 §2.5 |
| 下标 1、2 | 一条约束的第一端与第二端 | 本篇 §2.1 |
| $`\mathbf p_k`$；$`\mathbf x_k`$、$`\mathbf y_k`$、$`\mathbf z_k`$ | 第 $`k`$ 端坐标系的原点与单位轴，在世界系表达 | 本篇 §2.1 |
| $`\mathbf d`$、$`l`$、$`\mathbf e`$ | $`\mathbf p_2-\mathbf p_1`$、它的模与方向 | 本篇 §2.1、§2.3 |
| $`\mathbf u`$、$`\boldsymbol\omega_{\mathrm r}`$ | 第二原点相对第一端刚体的速度；第二端相对第一端的角速度 | 本篇 §2.1 |
| $`(\mathbf n_i;\mathbf f_i)`$ | 第 $`i`$ 个方程的单位扳手 | 本篇 §2.1 |
| $`\lambda`$ | 乘子组成的向量 | 本篇 §3.1 |
| $`M`$、$`L`$ | 质量矩阵及其 Cholesky 因子，$`M=LL^{\mathsf T}`$ | 多体篇 §5；本篇 §3.4 |
| $`a_0`$ | 没有约束力时的广义加速度 | 本篇 §3.1 |
| $`\Pi`$ | 到相容速度的投影，按 $`M`$ 正交 | 本篇 §3.3 |
| $`\bar q`$、$`r`$ | 所考察的一个闭合位置；$`J`$ 在那里的秩，即独立方程数 | 本篇 §4.1 |
| $`\mathcal Z`$ | $`\bar q`$ 附近 $`r`$ 个独立组合的公共零点 | 本篇 §4.1 |
| $`G`$、$`U`$ | 速度的几何度量，$`G=U^{\mathsf T}U`$ | 本篇 §4.2 |
| $`w_i`$、$`D`$、$`\widehat J`$ | 方程的尺度；$`D=\mathop{\mathrm{diag}}(1/w_i)`$；定标后的 Jacobian | 本篇 §4.3 |
| $`\sigma_k`$、$`K`$、$`Y`$ | $`\widehat J`$ 的奇异值，由大到小排列；前 $`r`$ 个左奇异向量；其余的左奇异向量 | 本篇 §4.3 |
| $`\varepsilon_\sigma`$ | 奇异值在计算中可以视为零的限度 | 本篇 §4.3 |

### 1.3 与他篇记号的关系

本篇沿用[坐标与记号约定](../CONVENTIONS_AND_NOTATION.md)（下称基座）与多体篇的记号，扳手按“力矩、力”的次序书写。以下符号在本篇另有所指：$`J`$ 是约束的 Jacobian，与多体篇的刚体 Jacobian $`J_B`$、$`J_Q`$ 以及[时间积分方法](../numerical_methods/TIME_INTEGRATION_METHODS.md)中的 $`\partial f/\partial y`$ 都不同；$`\lambda`$ 是乘子，不是四元数的分量；$`g(q)`$ 是约束方程，不是重力加速度的大小；$`G`$ 是速度度量，不是单位惯量；$`K`$ 是左奇异向量，不是复合体惯量。

## 2. 约束方程

### 2.1 方程的一般形式

坐标系对约束与定距约束各联系两个坐标系，称为约束的两端。它们固定在不同的刚体上，其中一个也可以固定在世界上。本节写出这两类方程共同的形式，直接联系关节坐标的方程留到第 2.4 节。

记 $`\mathbf d=\mathbf p_2-\mathbf p_1`$。两端的相对运动由两个向量描述：

```math
\mathbf u=\mathbf v^{(2)}(\mathbf p_2)-\mathbf v^{(1)}(\mathbf p_2),
\qquad
\boldsymbol\omega_{\mathrm r}=\boldsymbol\omega_2-\boldsymbol\omega_1,
```

$`\mathbf v^{(k)}(\mathbf p_2)`$ 是第 $`k`$ 端所在刚体在空间点 $`\mathbf p_2`$ 处的材料速度，$`\boldsymbol\omega_k`$ 是它的角速度；属于世界的一端，两者都为零。$`\mathbf u`$ 是第二原点相对第一端刚体的速度，已减去该刚体在这一点的牵连速度，见[力元连接运动学与空间扳手](../force_elements/FORCE_ELEMENT_KINEMATICS_AND_WRENCHES.md)第 2.3 节。

两端一同作刚体运动时，它们之间的约束不受影响。方程的变化率因此只取决于相对运动，并且是它的线性函数：

```math
\dot g_i=\mathbf f_i\cdot\mathbf u+\mathbf n_i\cdot\boldsymbol\omega_{\mathrm r},
```

$`\mathbf f_i`$ 与 $`\mathbf n_i`$ 只依赖位置。$`\mathbf u`$ 与 $`\boldsymbol\omega_{\mathrm r}`$ 又是 $`v`$ 的线性函数，代入便得到 Jacobian 的第 $`i`$ 行。

同一对向量也给出约束力。按多体篇第 4.4 节的功率共轭，乘子 $`\lambda_i`$ 与 $`\dot g_i`$ 共轭，对应于一对等大反向的扳手：$`\lambda_i(\mathbf n_i;\mathbf f_i)`$ 关于 $`\mathbf p_2`$ 作用于第二端，相反的一条关于同一点作用于第一端。$`(\mathbf n_i;\mathbf f_i)`$ 因此称为第 $`i`$ 个方程的**单位扳手**，写出它就同时确定了方程的变化率与乘子的力学含义。

### 2.2 坐标系对约束

**原点方程**使两原点沿第一坐标系的一个轴 $`\mathbf e_1\in\{\mathbf x_1,\mathbf y_1,\mathbf z_1\}`$ 保持重合，$`g=\mathbf e_1\cdot\mathbf d`$。由 $`\dot{\mathbf e}_1=\boldsymbol\omega_1\times\mathbf e_1`$，

```math
\dot g
=\mathbf e_1\cdot\left(\dot{\mathbf d}-\boldsymbol\omega_1\times\mathbf d\right)
=\mathbf e_1\cdot\mathbf u,
```

单位扳手是 $`(\mathbf 0;\mathbf e_1)`$，乘子是第二端沿该轴所受的力。

**转动方程**由两个坐标系各取一轴的点积构成。设 $`\mathbf a`$ 是第一坐标系的轴，$`\mathbf b`$ 是第二坐标系的轴，

```math
\frac{d}{dt}(\mathbf a\cdot\mathbf b)
=(\boldsymbol\omega_1\times\mathbf a)\cdot\mathbf b+\mathbf a\cdot(\boldsymbol\omega_2\times\mathbf b)
=\boldsymbol\omega_{\mathrm r}\cdot(\mathbf b\times\mathbf a),
```

单位扳手是 $`(\mathbf b\times\mathbf a;\mathbf 0)`$。限制的程度分三档：

| 限制 | 方程 | $`\mathbf n_i`$ |
|---|---|---|
| 第一 x 轴垂直于第二 y 轴 | $`-\mathbf x_1\cdot\mathbf y_2=0`$ | $`\mathbf x_1\times\mathbf y_2`$ |
| 两 z 轴平行 | $`-\mathbf y_1\cdot\mathbf z_2=0`$，$`\mathbf x_1\cdot\mathbf z_2=0`$ | $`\mathbf y_1\times\mathbf z_2`$，$`\mathbf z_2\times\mathbf x_1`$ |
| 全部相对转动 | $`\tfrac12(\mathbf z_1\cdot\mathbf y_2-\mathbf y_1\cdot\mathbf z_2)=0`$ 及其轮换 | $`\tfrac12(\mathbf y_2\times\mathbf z_1-\mathbf z_2\times\mathbf y_1)`$ 及其轮换 |

符号的取法使两坐标系重合时，第一档的 $`\mathbf n_i`$ 是 $`\mathbf z_1`$，第二档依次是 $`\mathbf x_1`$、$`\mathbf y_1`$，第三档依次是 $`\mathbf x_1`$、$`\mathbf y_1`$、$`\mathbf z_1`$；误差在小转角下就是绕该轴的相对转角。

第三档的三个方程有明确的几何含义。记 $`R_{12}`$ 是第二坐标系相对第一坐标系的姿态，它的转角为 $`\theta`$、转轴为单位向量 $`\mathbf k`$，三个误差恰是 $`\tfrac12(R_{12}-R_{12}^{\mathsf T})`$ 对应的向量 $`\mathbf s=\sin\theta\,\mathbf k`$。以第一坐标系的分量计，由 $`\dot R_{12}=[\boldsymbol\omega_{\mathrm r}]_\times R_{12}`$ 与恒等式 $`[\boldsymbol\omega]_\times A+A^{\mathsf T}[\boldsymbol\omega]_\times=\left[(\mathop{\mathrm{tr}}(A)\mathbf 1-A)\boldsymbol\omega\right]_\times`$ 得

```math
\dot{\mathbf s}=\tfrac12\left(\mathop{\mathrm{tr}}(R_{12})\,\mathbf 1-R_{12}\right)\boldsymbol\omega_{\mathrm r}.
```

$`\theta=0`$ 时右端的矩阵是单位阵，相对角速度的三个分量都受限制。$`\theta=\pi`$ 也使 $`\mathbf s=\mathbf 0`$，这时 $`R_{12}=2\mathbf k\mathbf k^{\mathsf T}-\mathbf 1`$，矩阵退化为 $`-\mathbf k\mathbf k^{\mathsf T}`$，只限制绕 $`\mathbf k`$ 的一个分量。相差半周的位置满足方程，却不是所要的闭合位置，起动时须把它排除，见第 7.1 节。第二档同样不区分两 z 轴同向与反向，这两种都是可能的装配，取哪一种由起动位置决定。

两组方程的不同组合给出常见的运动副。三个原点方程构成球铰，再加第一、二、三档的转动方程，依次得到万向节、回转副与刚性连接；回转副与刚性连接去掉沿公共 z 轴的原点方程，分别成为圆柱副与移动副。

### 2.3 定距约束

两原点保持给定的距离 $`l_0>0`$。记 $`l=\lVert\mathbf d\rVert`$、$`\mathbf e=\mathbf d/l`$，

```math
g=l-l_0,
\qquad
\dot g=\mathbf e\cdot\dot{\mathbf d}=\mathbf e\cdot\mathbf u,
```

后一等号来自 $`\mathbf d\cdot(\boldsymbol\omega_1\times\mathbf d)=0`$。单位扳手是 $`(\mathbf 0;\mathbf e)`$，作用线通过两个原点。这相当于一根两端为球铰的无质量刚性杆，$`\lambda>0`$ 时杆把两端推开，即杆受压。方程以长度而不以长度的平方写出，误差因此以 m 计，乘子就是杆力。$`l=0`$ 时方向 $`\mathbf e`$ 没有定义。

### 2.4 坐标耦合

坐标耦合是单轴关节坐标之间的线性方程，例如一对齿轮的转角按固定的比例变化。先以绝对值最大的系数连同它的正负号除整个方程，有几个时取最先声明的一个。以 $`c_j`$、$`c_0`$ 表示归一之后的系数与常数，

```math
g=\sum_jc_j\,q_j-c_0,
\qquad
\dot g=\sum_jc_j\,v_j .
```

各系数的绝对值不超过 1，误差以所选关节的单位计。这个方程不属于某一对刚体，它的乘子在每个关节坐标上给出广义力 $`c_j\lambda`$，转角坐标上是力矩，位移坐标上是力；这些广义力与方程怎样归一无关。只有一项时，方程把这个坐标固定。

### 2.5 速度形式与加速度形式

把各方程的变化率合在一起，

```math
\dot g=Jv,
\qquad
J=\frac{\partial g}{\partial q}\,N(q),
\qquad
\ddot g=J\dot v+\gamma,
\qquad
\gamma=\dot Jv .
```

$`Jv=0`$ 的速度称为与约束**相容**。从闭合位置与相容速度出发，加速度始终满足 $`J\dot v+\gamma=0`$ 的运动一直闭合。

$`\gamma`$ 是 $`\dot v=0`$ 时的 $`\ddot g`$。令 $`\mathbf a^{(k)}`$ 与 $`\boldsymbol\alpha_k`$ 为 $`\dot v=0`$ 时第 $`k`$ 端刚体在 $`\mathbf p_2`$ 处的材料加速度与角加速度。对原点方程，$`\mathbf u`$ 的变化率是 $`\mathbf a^{(2)}-\mathbf a^{(1)}-\boldsymbol\omega_1\times\mathbf u`$，其中末项来自 $`\mathbf p_2`$ 相对第一端刚体的移动；再加上轴 $`\mathbf e_1`$ 自身的转动，得

```math
\gamma=\mathbf e_1\cdot\left(\mathbf a^{(2)}-\mathbf a^{(1)}-2\,\boldsymbol\omega_1\times\mathbf u\right).
```

对点积 $`\mathbf a\cdot\mathbf b`$，

```math
\gamma=(\boldsymbol\alpha_2-\boldsymbol\alpha_1)\cdot(\mathbf b\times\mathbf a)
+\boldsymbol\omega_{\mathrm r}\cdot\left[(\boldsymbol\omega_2\times\mathbf b)\times\mathbf a+\mathbf b\times(\boldsymbol\omega_1\times\mathbf a)\right].
```

对定距约束，记 $`\ddot{\mathbf d}_0`$ 为 $`\dot v=0`$ 时两原点加速度之差，$`\dot{\mathbf d}_\perp`$ 为 $`\dot{\mathbf d}`$ 垂直于连线的分量，

```math
\gamma=\mathbf e\cdot\ddot{\mathbf d}_0+\frac{\lVert\dot{\mathbf d}_\perp\rVert^2}{l},
```

末项来自连线方向的变化：保持定距的运动满足 $`\mathbf e\cdot\ddot{\mathbf d}=-\lVert\dot{\mathbf d}_\perp\rVert^2/l`$，右端正是连线转动的向心加速度。坐标耦合的 $`J`$ 是常量，$`\gamma=0`$。

## 3. 受约束的运动方程

### 3.1 理想约束与乘子

设约束力的广义力为 $`\tau_{\mathrm c}`$。理想约束在一切相容速度上不做功：凡 $`Jv=0`$，便有 $`\tau_{\mathrm c}^{\mathsf T}v=0`$。$`\tau_{\mathrm c}`$ 与 $`J`$ 的零空间正交，所以在 $`J^{\mathsf T}`$ 的值域之内，可以写成 $`\tau_{\mathrm c}=J^{\mathsf T}\lambda`$。把它加入多体篇第 5 节的运动方程，并要求加速度满足约束，得到

```math
M\dot v+C(q,v)v=\tau_{\mathrm g}+\tau_{\mathrm d}+\tau_{\mathrm{app}}+J^{\mathsf T}\lambda,
\qquad
J\dot v+\gamma=0 .
```

记没有约束力时的广义加速度为 $`a_0`$，即多体篇第 6 节的前向动力学在同样的载荷之下给出的加速度。前一式成为

```math
\dot v=a_0+M^{-1}J^{\mathsf T}\lambda ,
```

代入后一式，得到求乘子的方程

```math
JM^{-1}J^{\mathsf T}\lambda=-(Ja_0+\gamma).
```

乘子随时由状态与载荷求出，不是状态的一部分，约束也不增加 $`[q;v;z]`$ 的分量。

### 3.2 解的存在、唯一与最小性

设 $`M`$ 正定。若 $`J^{\mathsf T}\mu\ne0`$，则 $`\mu^{\mathsf T}JM^{-1}J^{\mathsf T}\mu>0`$，所以对称矩阵 $`JM^{-1}J^{\mathsf T}`$ 与 $`J^{\mathsf T}`$ 有相同的零空间，与 $`J`$ 有相同的值域。由此得到三点：

- **存在。** 求乘子的方程有解，当且仅当 $`\gamma`$ 在 $`J`$ 的值域之内，也就是存在满足全部约束的加速度。$`J`$ 的各行独立时总是如此。
- **唯一。** 两个解之差 $`\mu`$ 满足 $`J^{\mathsf T}\mu=0`$，它们的 $`J^{\mathsf T}\lambda`$ 相同。只要有解，加速度 $`\dot v`$ 就是唯一的；乘子只在 $`J`$ 的各行独立时唯一。
- **最小。** 对任一满足 $`Ja+\gamma=0`$ 的加速度 $`a`$，差 $`a-\dot v`$ 在 $`J`$ 的零空间内，$`(\dot v-a_0)^{\mathsf T}M(a-\dot v)=\lambda^{\mathsf T}J(a-\dot v)=0`$，于是

```math
(a-a_0)^{\mathsf T}M(a-a_0)
=(\dot v-a_0)^{\mathsf T}M(\dot v-a_0)
+(a-\dot v)^{\mathsf T}M(a-\dot v).
```

$`\dot v`$ 是约束所容许的加速度中，按质量度量离 $`a_0`$ 最近的一个。约束对运动的改变不多于维持方程所必需的，这就是 [Gauss 最小约束原理](https://doi.org/10.1515/crll.1829.4.232)；[Udwadia 与 Kalaba](https://doi.org/10.1098/rspa.1992.0158) 用广义逆给出了它的显式。

### 3.3 投影形式

以 $`(\cdot)^{+}`$ 表示 Moore–Penrose 广义逆，令

```math
\Pi=\mathbf 1-M^{-1}J^{\mathsf T}\left(JM^{-1}J^{\mathsf T}\right)^{+}J .
```

它把任意速度投影到相容速度上，即 $`J\Pi=0`$，且 $`Jv=0`$ 时 $`\Pi v=v`$；投影按 $`M`$ 正交，即 $`M\Pi=\Pi^{\mathsf T}M`$。加速度方程有解时，受约束的加速度写成

```math
\dot v=\Pi\,a_0-M^{-1}J^{\mathsf T}\left(JM^{-1}J^{\mathsf T}\right)^{+}\gamma .
```

位置与速度给定时，$`a_0`$ 是载荷的一次函数。载荷的广义力改变 $`\Delta\tau`$，加速度就改变 $`\Pi M^{-1}\Delta\tau`$，各项载荷的影响因此可以分别求出，再相加。由运动产生的偏置，即 $`a_0`$ 中的 $`-M^{-1}C(q,v)v`$ 与上式的第二项，只依赖位置与速度，静止时为零。求预载时用到这两点，见[预载与起动状态的求解](PRELOAD_AND_RUNNING_START.md)。

### 3.4 数值求解

$`a_0`$ 由多体篇的铰接体算法给出，不需要质量矩阵；约束的响应则要用到 $`M`$。先设 $`J`$ 满行秩。分解 $`M=LL^{\mathsf T}`$，令 $`W=L^{-1}J^{\mathsf T}`$，再作正交三角分解 $`W=QR`$，其中 $`Q`$ 的各列标准正交，$`R`$ 是非奇异的上三角矩阵，则 $`JM^{-1}J^{\mathsf T}=W^{\mathsf T}W=R^{\mathsf T}R`$。记 $`\rho=-(Ja_0+\gamma)`$，

```math
\lambda=R^{-1}R^{-\mathsf T}\rho,
\qquad
\dot v-a_0=L^{-\mathsf T}Q\,R^{-\mathsf T}\rho .
```

求解只用到 $`L`$、$`Q`$ 与 $`R`$，不形成乘积 $`W^{\mathsf T}W`$。按谱范数计，它的条件数是 $`W`$ 的条件数的平方，部件的惯量相差悬殊时，例如两个重的部件之间夹一个很轻的部件，形成它可能严重损害精度。有冗余时，先按第 4.5 节取出独立的组合，再作同样的分解。

质量矩阵不耦合不同的运动树，按树分块。约束没有触及的树，$`J`$ 的相应各列为零，它的加速度不因约束而改变，也不参加分解。

方程在几何上独立，仍可能因惯量悬殊而不能可靠地求解。分解时因此还要核对，$`R`$ 的每个对角元的绝对值大于 $`W`$ 相应一列的模的 $`10^{-12}`$ 倍；没有冗余时，$`J`$ 的每一行的模也须大于第 7.3 节给该方程定标所用除数的 $`10^{-12}`$ 倍。下一节讨论的独立方程数，则只由几何决定。

## 4. 独立性、冗余与奇异位置

### 4.1 闭合位置附近的几何

以下在位形空间中讨论，它的维数是 $`n_v`$；姿态以四元数表示时，取定四元数的模。设 $`\bar q`$ 是闭合位置，$`J`$ 在那里的秩为 $`r`$，称为独立方程数。从 $`m`$ 个方程中取 $`r`$ 个线性组合，使它们的 Jacobian 在 $`\bar q`$ 满秩，再用 $`m-r`$ 个组合补成一组基。由隐函数定理，前 $`r`$ 个组合的公共零点在 $`\bar q`$ 附近组成 $`n_v-r`$ 维的光滑流形 $`\mathcal Z`$，它在 $`\bar q`$ 处的切空间正是全体相容速度。闭合位置都在 $`\mathcal Z`$ 上。其余 $`m-r`$ 个组合在 $`\bar q`$ 处沿 $`\mathcal Z`$ 的变化率都为零，但它们在 $`\mathcal Z`$ 上是否恒为零，取决于机构的构造：

- **恒为零。** 附近的闭合位置就是 $`\mathcal Z`$，机构在那里有 $`n_v-r`$ 个自由度，每个相容速度都能延续为闭合的运动。$`r=m`$ 时各方程独立；$`r<m`$ 时多出的方程是其余方程的推论，称为**冗余**。
- **不恒为零。** 本篇的约束方程都是位形的解析函数，定距约束以两原点不重合为条件。在 $`\mathcal Z`$ 上不恒为零的组合，在 $`\bar q`$ 处的展开式因此有一个最低次的非零齐次项，次数不小于二；相容速度若不使这一项为零，沿它出发的运动就不能一直闭合。有些相容速度于是不能延续，$`\bar q`$ 称为**奇异位置**。在下面的四杆机构中，两支运动在 $`\bar q`$ 相交，沿任一支离开交点，独立方程数便增加；但也有这样的奇异位置，附近各闭合位置上的独立方程数都相同。

其余的组合也可以一部分恒为零、另一部分不是，冗余与奇异位置因此可以同时出现。

冗余是闭合位置上的性质。平面内三根等长且平行的曲柄支承同一根连杆，曲柄与连杆不共线，机构有一个自由度，树有四个；两个切口共给出四个方程，在闭合位置上只有三个独立，稍微偏离闭合位置，四个就可能全都独立。判断冗余因此要考察闭合位置，不能只看试算中的位置。

奇异位置的一个例子是各杆共线的平行四边形四杆机构。设机架与连杆长 $`a`$，两曲柄长 $`b`$，$`a\ne b`$；$`\alpha`$、$`\beta`$ 是两曲柄的转角，$`\theta`$ 是连杆的转角，都从共线位置算起。切口的两个闭合方程是

```math
b\sin\alpha+a\sin\theta-b\sin\beta=0,
\qquad
b\cos\alpha+a\cos\theta-b\cos\beta-a=0 .
```

在共线位置，后一个方程的变化率恒为零，秩从 2 降为 1，相容速度只须满足 $`b\dot\alpha+a\dot\theta-b\dot\beta=0`$，组成二维空间。由两式消去 $`\theta`$，闭合条件恰好分解为

```math
\sin\frac{\alpha-\beta}2\left[a\sin\frac{\alpha+\beta}2+b\sin\frac{\alpha-\beta}2\right]=0 .
```

在共线位置附近，闭合位置因此是两支相交的曲线。第一个因子为零时 $`\beta=\alpha`$，是平行四边形；第二个因子为零时 $`(a-b)\tan\frac\beta2=-(a+b)\tan\frac\alpha2`$，是反平行四边形。两支在交点处的方向分别是 $`\dot\beta=\dot\alpha`$ 与 $`\dot\beta=-\dot\alpha\,(a+b)/(a-b)`$，其他相容速度都不能延续。约束方程本身不能决定机构走哪一支。

### 4.2 速度的度量

秩是精确算术中的概念，数值上要由奇异值判断，而 $`J`$ 的各行、各列量纲不同，须先定标。运动是否受限只取决于几何，质量不应参与：若以 $`M`$ 度量，很轻的刚体会使与它有关的方程显得异常强。

为每个刚体 $`b`$ 选定 $`n_b`$ 个代表点：坐标系对约束在两端的刚体上都取第二原点，定距约束在每端取本端的原点，没有受约束的刚体取体原点。设 $`\mathbf v_{b,p}`$ 是代表点的速度，取

```math
v^{\mathsf T}Gv=\sum_b\left(\lVert\boldsymbol\omega_b\rVert^2+\frac1{n_b}\sum_p\lVert\mathbf v_{b,p}\rVert^2\right),
\qquad
G=U^{\mathsf T}U,
```

其中 1 rad 折合 1 m。只有全部刚体静止时它才为零，$`G`$ 因此正定。它由刚体的速度定义，与广义速度的取法无关：换用 $`v'=Tv`$ 时，$`J'=JT^{-1}`$，$`G'=T^{-\mathsf T}GT^{-1}`$，$`J'G'^{-1}J'^{\mathsf T}=JG^{-1}J^{\mathsf T}`$ 不变。

### 4.3 方程的尺度与独立方程数

第 $`i`$ 个方程的尺度 $`w_i`$，是它所约束的相对运动在 $`v^{\mathsf T}Gv=1`$ 时的最大速率：原点方程与定距方程取两端代表点速度之差的模，转动方程取 $`\lVert\boldsymbol\omega_{\mathrm r}\rVert`$，坐标耦合取归一后方程的变化率。对坐标系对与定距约束，这个速率不超过 $`10^{-8}`$ 时取 1，以免放大几乎不存在的相对运动。定标后的 Jacobian 是

```math
\widehat J=D\,J\,U^{-1},
\qquad
D=\mathop{\mathrm{diag}}(1/w_i).
```

在取定尺度的位置上，它的每一行的模不超过 1。尺度取相对运动的速率而不取该行自身的模，是因为后者会把几乎不起作用的方程放大到与其他方程同样强。

$`\widehat J`$ 与 $`J`$ 同秩。它的奇异值 $`\sigma_1\ge\sigma_2\ge\cdots`$ 有两重含义：$`\sigma_k`$ 是以第 $`k`$ 个左奇异向量为系数组合定标后的方程，这个组合在单位速度下的最大变化率；要使秩不超过 $`k-1`$，$`\widehat J`$ 所需的最小改变按谱范数计也是 $`\sigma_k`$。$`\sigma_r`$ 因此衡量 $`r`$ 个独立组合中最弱的一个。

以 $`K`$ 表示前 $`r`$ 个左奇异向量组成的矩阵，$`Y`$ 表示其余的。$`K^{\mathsf T}DJ`$ 满行秩，给出 $`r`$ 个独立的组合；$`Y^{\mathsf T}DJ=0`$，按 $`Y`$ 组合的方程在这个位置上没有变化率，它们就是第 4.1 节的其余组合。

以上是精确算术中的关系。计算中，本应为零的奇异值通常表现为很小的数。独立方程数由前往后数出，满足下列任一条件时，$`\sigma_k`$ 及其后各项不计入：

- $`\sigma_k\le10^{-8}`$；
- $`\sigma_k<10^{-3}`$，并且 $`\sigma_k<10^{-2}\sigma_{k-1}`$，其中 $`\sigma_0`$ 取 1。

很长的机构里，有效的限制也可能给出较小的奇异值。只看大小会把它们舍去，所以第二条同时要求比前一项骤降。这样数出的 $`r`$ 小于 $`m`$ 时，还须核对舍去的部分确实可以忽略。取机器精度的 64 倍、分解给出的奇异值个数与 $`\sigma_1`$ 三者之积，限制在 $`10^{-12}`$ 与 $`10^{-8}`$ 之间，作为数值零的限度 $`\varepsilon_\sigma`$，要求

```math
\sigma_r>\varepsilon_\sigma,
\qquad
\sigma_{r+1}\le\varepsilon_\sigma,
\qquad
\sigma_{r+1}<0.1\,\sigma_r .
```

方程多于速度的分量时，分解没有给出的奇异值按零计。这些条件不满足时，独立方程数不能判定。$`r=0`$ 时只要求 $`\sigma_1\le\varepsilon_\sigma`$。

### 4.4 冗余与奇异位置的分辨

$`r<m`$ 时可能是冗余，也可能是奇异位置。单看 $`\bar q`$ 一处不能区分，区别在于其余的组合在 $`\mathcal Z`$ 上是否恒为零。多出的方程若全是冗余，必有以下两个性质，它们都可以用计算检验。

**加速度相容。** 每个相容速度 $`v`$ 都能延续，因此都有满足 $`J\dot v+\gamma(v)=0`$ 的加速度。$`Y`$ 的各列张成 $`DJ`$ 的左零空间，所以这等价于

```math
Y^{\mathsf T}D\,\gamma(v)=0 .
```

在 $`\mathcal Z`$ 上取一条以 $`v`$ 为初速度的曲线，左端就是其余各组合沿这条曲线的二阶导数，由它们在 $`\mathcal Z`$ 上展开式的二次项决定，每个分量都是 $`v`$ 的二次型。二次型可以在两个基向量上分别为零，在它们的和上却不为零，第 4.1 节的四杆机构正是如此：两支各自的方向满足条件，其余方向都不满足。只检查相容速度的一组基因此不够，还要检查它们的组合。

**独立方程数不变。** 冗余的方程在邻近的闭合位置上仍是其余方程的推论，那里的独立方程数因此也是 $`r`$。这一条不能代替前一条，因为有的奇异位置附近，独立方程数也处处相同。

检验取至多三个相容的基向量及其反方向，相容空间多于一维时，再取全部基向量的两种组合。对每个方向，先检查加速度相容；再沿它移动一小段，按第 4.2 节的度量为 $`0.05`$，闭合之后重新定标与计数，须仍得 $`r`$，并再次满足第 4.3 节的要求。这样大的一步不能闭合，或闭合时又几乎退回原处，就改用 $`0.005`$；仍到不了邻近的闭合位置时，不作为冗余接受。有限个方向与有限的距离只提供局部的证据，不能证明整个邻域内都是冗余。

有两种情形不必作这样的检验：全部约束都是坐标耦合时，方程是线性的，彼此的依赖关系不随位置改变；$`r=n_v`$ 时，相容速度只有零，闭合位置是孤立的。

冗余也可能出于疏忽，所以还要求参与重复的每条约束都事先声明容许冗余。第 $`i`$ 个方程参与重复，当且仅当 $`Y`$ 的第 $`i`$ 行不为零，计算中以该行的模超过 $`10^{-10}`$ 为准。

### 4.5 冗余时的解

先看闭合位置上的精确方程。$`r<m`$ 且加速度方程有解时，乘子有无穷多组解。只取 $`r`$ 个独立的组合，令

```math
\lambda=DK\mu,
\qquad
\left(K^{\mathsf T}DJ\right)M^{-1}\left(K^{\mathsf T}DJ\right)^{\mathsf T}\mu=-K^{\mathsf T}D(Ja_0+\gamma).
```

$`K^{\mathsf T}DJ`$ 满行秩，$`\mu`$ 唯一，仍按第 3.4 节求解。这样得到的 $`\lambda`$ 也满足全部 $`m`$ 个方程，因为 $`Y^{\mathsf T}DJ=0`$，而有解又使 $`Y^{\mathsf T}D\gamma=0`$。

这组解在一切解中使

```math
\sum_i(w_i\lambda_i)^2=\lVert D^{-1}\lambda\rVert^2
```

最小。乘子的任意改变 $`\mu'`$ 须满足 $`J^{\mathsf T}\mu'=0`$，即 $`\widehat J^{\mathsf T}D^{-1}\mu'=0`$，$`D^{-1}\mu'`$ 因此在 $`Y`$ 的列空间内，而 $`D^{-1}\lambda=K\mu`$ 与它正交。

载荷在重复的约束之间怎样分担，刚体力学不能回答，它取决于各连接的弹性。上述取法相当于给第 $`i`$ 个方程配上与 $`w_i^2`$ 成正比的柔度，再使余能最小。只要秩不变，它随位置、速度与载荷连续变化，却不是对实际分担的预测。

积分器的试算状态往往稍微偏离约束。原来重复的方程这时会显得独立，全部加速度方程也可能没有共同的解。此时仍沿用闭合位置上的 $`r`$，在当前位置重新取前 $`r`$ 个组合，右端因此仍有定义。只要 $`\sigma_r>\sigma_{r+1}`$，这些组合张成的空间就是唯一的；计算中为使它可靠，要求 $`\sigma_r>\varepsilon_\sigma`$ 与 $`\sigma_{r+1}<0.1\,\sigma_r`$，否则这个状态不能求值。回到闭合位置之后，再按第 4.3 节核对舍去的部分。全部约束都是坐标耦合时，组合始终不变。$`r=0`$ 时没有可用的组合，约束力取零，这时在试算状态上也要求 $`\sigma_1\le\varepsilon_\sigma`$。

## 5. 约束反力

### 5.1 约束反力与铰反力

一条坐标系对约束或定距约束的反力，是第一端作用于第二端的扳手，关于第二原点取矩，由它的各个方程合成：

```math
\mathcal R=\sum_i\lambda_i\,(\mathbf n_i;\mathbf f_i),
```

第一端承受关于同一点的 $`-\mathcal R`$。这与多体篇第 5.4 节铰反力的约定相同：父端对应第一端，子端对应第二端。坐标耦合没有空间扳手，它在各关节坐标上施加广义力 $`c_j\lambda`$。

有约束时，关节也传递约束力。求铰反力时，先求出乘子，再把约束的扳手与耦合的广义力当作已知的外加载荷，与其余载荷一起作多体篇第 5.4 节的前向与逆动力学。这时前向动力学给出的正是受约束的加速度，因为载荷中已经含有约束力 $`J^{\mathsf T}\lambda`$。

### 5.2 冗余时反力分量的唯一性

冗余时乘子不唯一，个别反力分量仍可以是唯一的。乘子可以有的改变正是 $`DY`$ 的列空间。在给定的状态与其余载荷下，约束反力与耦合的广义力是乘子的线性函数，铰反力另含与乘子无关的部分。一个分量因此是唯一的，当且仅当乘子沿 $`DY`$ 的每一列改变时它都不变。

## 6. 使数值解留在约束上

### 6.1 漂移

设质量矩阵正定，$`r>0`$。在奇异位置之外，取定 $`r`$ 个彼此独立的方程 $`g(q)=0`$，它们的公共零点就是附近的全部闭合位置。运动方程与它们合在一起，是微分指标为 3 的微分代数方程：位置约束求导一次得到速度约束，再求导一次得到含有加速度的方程，乘子由此确定；要得到乘子的导数，还须再求导一次。

第 3 节用加速度方程消去乘子，得到的是 $`[q;v;z]`$ 的常微分方程。位置约束与速度约束已经不在其中，右端所维持的只是 $`J\dot v+\gamma=0`$，即 $`\frac{d}{dt}(Jv)=0`$。由 $`\dot g=Jv`$，它的精确解满足

```math
\dot g(t)=\dot g(t_0),
\qquad
g(t)=g(t_0)+(t-t_0)\,\dot g(t_0).
```

从闭合位置与相容速度出发，两式的右端都为零，运动一直满足约束，与微分代数方程的解相同。闭合位置与相容速度组成这个常微分方程的一个不变流形。状态一旦离开这个流形，方程却不会使它回来：速度约束的误差保持不变，位置约束的误差以它为斜率，随时间线性变化。数值积分的每一步都可能引入新的误差，它们不断积累，这就是约束的漂移。

有冗余时，右端所维持的只是 $`K^{\mathsf T}D(J\dot v+\gamma)=0`$，独立的组合在各试算状态上重新选取（第 4.5 节）。状态偏离约束时，原来每个方程的二阶导数未必都为零，上述公式不再逐个成立，但同样没有使误差消失的作用。全部约束都是坐标耦合时组合不变，上述公式对原来的每个方程仍然成立。$`r=0`$ 时没有独立的位置方程，运动方程本身就是常微分方程。

[Baumgarte 稳定化](https://doi.org/10.1016/0045-7825(72)90018-7)在加速度方程中加入 $`\dot g`$ 与 $`g`$ 的反馈使误差衰减，代价是引入须由使用者选定的参数，它们还给方程增加了新的时间尺度。本库不改动运动方程，而在每一步末把位置与速度修正到约束上。

### 6.2 位置的闭合

先设各约束方程独立。用广义速度的分量表示位移增量 $`\delta`$。每次在当前位置把方程线性化，在满足它的增量中取质量度量下最小的一个：

```math
\min_\delta\ \tfrac12\,\delta^{\mathsf T}M\delta
\quad\text{满足}\quad
J\delta=-g(q)
\qquad\Longrightarrow\qquad
\delta=-M^{-1}J^{\mathsf T}\left(JM^{-1}J^{\mathsf T}\right)^{-1}g,
```

随后 $`q\leftarrow q+N(q)\delta`$，四元数恢复更新前的模。所需的线性代数与第 3.4 节相同。这是 Newton 迭代：在奇异位置之外，线性化消去了误差的一阶项，剩下的误差是原误差的二次量。有冗余时，每次修正只用独立的组合，是否已经闭合则按全部方程判断。迭代进行到各方程的误差都在舍入的范围之内，并且最大的误差已经极小或不再明显减小为止。某次修正有分量超过 0.5 m 或 rad，或 20 次修正之后仍不闭合时，这次闭合失败。

终点未必是离起点最近的闭合位置，因为每次修正只在当时的位置上最小。不过在奇异位置之外，两者相差很小。设 $`\bar q`$ 是附近的一个闭合位置，$`\xi`$ 是起点相对它的位移，以广义速度的分量表示，并用 $`M(\bar q)`$ 度量距离。反复修正与取最近点，所得的位移都是 $`\Pi(\bar q)\,\xi+O(\lVert\xi\rVert^2)`$，即 $`\xi`$ 在约束面切空间上的投影加上二阶小量；两者因此只相差二阶小量。

### 6.3 速度的投影

位置闭合之后，速度取 $`\Pi v`$，它是与 $`v`$ 按质量度量最近的相容速度。投影在同一位置上进行，有两个性质。它按 $`M`$ 正交，动能因此不会增加：

```math
\tfrac12(\Pi v)^{\mathsf T}M(\Pi v)
=\tfrac12v^{\mathsf T}Mv-\tfrac12\bigl(v-\Pi v\bigr)^{\mathsf T}M\bigl(v-\Pi v\bigr).
```

对任一相容速度 $`w`$ 又有 $`w^{\mathsf T}M\Pi v=w^{\mathsf T}Mv`$，即沿约束所允许的每个运动方向，动量都不改变。

有冗余时，还核对投影后的速度满足全部方程，并且第 4.4 节的加速度条件成立。

以上只涉及每一步的末端。步内由插值读出的状态一般不满足约束，需要时另作同样的闭合与投影，见时间积分篇第 7.4 节。

### 6.4 对积分精度的影响

设一步所用的起始状态与历史值都取自精确解，积分方法的局部误差为 $`O(h^{p+1})`$。精确解满足约束，所以步末的 $`g(q)`$ 与 $`J(q)v`$ 也是 $`O(h^{p+1})`$。在奇异位置之外，位置的修正不超过 $`g`$ 的量级，随后速度的修正不超过 $`g`$ 与 $`Jv`$ 的量级。两次修正之后，局部误差因此仍是 $`O(h^{p+1})`$。

从局部误差到整段运动的误差，还须看误差怎样在各步之间传播。多步法的后续各步要用到此前多个时刻的解，这一点不能由局部误差直接得出。对 BDF，[Eich](https://doi.org/10.1137/0730076) 证明了如下结果：每步把解在欧氏范数下正交投影到约束流形上，并以投影后的值继续推进，1 至 6 阶的方法就保持原来的收敛阶。条件是方程充分光滑，约束在解的邻域内正则，并且 $`k`$ 阶方法的起始误差为 $`O(h^k)`$，位于约束流形的切空间之内。证明没有用到步长与阶数不变，因此只要未投影的方法稳定，结论也适用于变步长与变阶的情形。对常系数的线性系统，还可以进一步证明，只有沿约束流形的误差分量向后传播。

本库按质量度量先后修正位置与速度，与上述定理中的投影并不相同。修正量的阶仍如第一段所述，它怎样进入 BDF 的积分历史，以及其他方法在什么时刻修正，见时间积分篇第 7 节。

### 6.5 步末与途中的检查

修正使步末闭合，却不说明这一步是否可信：步末可能已在奇异位置附近，步内也可能越过了奇异位置，而单看步末不能发现。每一步因此另作两项检查。记 $`q_0`$ 为起动位置；$`G`$、$`w_i`$ 与 $`r`$ 都取自 $`q_0`$，在整个运动中不变，不同位置的 $`\sigma_r`$ 因此可以比较。以下设 $`r>0`$，并且约束不全是坐标耦合。

**步末的独立性。** 位置闭合之后，最弱的独立组合不得比起动时弱得太多，要求

```math
\sigma_r(q)>10^{-3}\,\sigma_r(q_0).
```

**途中保持独立的条件。** 把广义位置从步首到步末作线性插值，参数 $`s=-1`$、$`0`$、$`1`$ 对应步首、中点与步末，$`A(s)`$ 表示这些位置上的 $`\widehat J`$。有冗余时，先按第 4.5 节在中点取定独立的组合 $`K_{\mathrm m}`$，再以 $`A(s)`$ 表示 $`K_{\mathrm m}^{\mathsf T}\widehat J`$，各处用同一组组合。记 $`A_{\mathrm m}=A(0)`$，它须满行秩，因而 $`A_{\mathrm m}A_{\mathrm m}^{+}=\mathbf 1`$。若有 $`y\ne0`$ 使 $`y^{\mathsf T}A(s)=0`$，则 $`y^{\mathsf T}\left(\mathbf 1-A(s)A_{\mathrm m}^{+}\right)=y^{\mathsf T}`$，所以只要在某个算子范数下

```math
\left\lVert A(s)A_{\mathrm m}^{+}-\mathbf 1\right\rVert<1,
```

$`A(s)`$ 就满行秩。以 $`A_{\mathrm I}(s)`$ 表示过步首、中点与步末三处的二次插值，范数中的矩阵分为两部分：

```math
A(s)A_{\mathrm m}^{+}-\mathbf 1
=\left(A_{\mathrm I}(s)A_{\mathrm m}^{+}-\mathbf 1\right)
+\left(A(s)-A_{\mathrm I}(s)\right)A_{\mathrm m}^{+}.
```

**二次插值**的部分可以精确判断。令 $`E_\pm=\left(A(\pm1)-A_{\mathrm m}\right)A_{\mathrm m}^{+}`$，它等于

```math
\frac{s(s-1)}2E_-+\frac{s(s+1)}2E_+ ,
```

两个系数的绝对值之和是 $`\lvert s\rvert\le1`$。$`E_-`$ 与 $`E_+`$ 在同一个算子范数下都小于 $`\tfrac12`$ 时，这一部分在整步中也小于 $`\tfrac12`$。没有冗余时，取加权的最大行和范数。以 $`\overline E`$ 表示 $`\lvert E_-\rvert`$ 与 $`\lvert E_+\rvert`$ 逐元素取大所得的非负矩阵，若有各分量为正的向量 $`\zeta`$ 使 $`\overline E\,\zeta<\tfrac12\zeta`$，两端在由 $`\zeta`$ 加权的同一个范数下就都小于 $`\tfrac12`$；这样的 $`\zeta`$ 存在，当且仅当 $`\overline E`$ 的谱半径小于 $`\tfrac12`$。有冗余时，$`K_{\mathrm m}`$ 在重复的奇异值之内可以任意旋转，判断不应依赖这一选择，因此取在正交变换下不变的谱范数。

**余项**的部分只能估计。二次插值的余项含有因子 $`(s+1)s(s-1)/3!`$，它在 $`[-1,1]`$ 上的绝对值最大为 $`1/(9\sqrt3)`$，其余取决于 $`A`$ 在整段路径上的三阶导数。$`A`$ 的变化有两个来源，各取一个简化的模型：

- **刚体的转动。** 把 $`\widehat J`$ 中大小约为 1 的一行，看作至多三个匀速转动的单位方向的乘积。各方向在整步内转过的角度不超过 $`\vartheta`$ 时，三阶导数不超过 $`(3\vartheta/2)^3`$，余项不超过 $`\tfrac{\sqrt3}8\vartheta^3`$。计算时，把步首到步末的位置差按步末的运动学关系换算成各刚体的角位移，以其中最大的模为 $`\vartheta`$，取 $`0.22\,\vartheta^3`$ 作为转动的估计。
- **定距约束的作用线。** 设两原点之差沿弦 $`\mathbf c+s\,\mathbf h`$ 变化，而两原点的相对速度对 $`v`$ 的 Jacobian 保持起动时的值。连线方向的三阶导数不超过 $`3\eta^3`$，这一行的余项就不超过 $`\eta^3/(3\sqrt3)`$，$`\eta`$ 是半弦长 $`\lVert\mathbf h\rVert`$ 与原点到弦的最近距离之比；弦过原点时方向没有定义，这一步不能通过。几条定距约束的估计取平方和的平方根。实际的路径可能偏离直弦，所以另在余项系数最大的 $`s=\pm1/\sqrt3`$ 两处，算出 $`\widehat J`$ 的全部定距行与插值之差，取 Frobenius 范数。三个数中最大的一个，作为定距约束的估计。

两个估计各须不超过 $`0.4\,\sigma_{\min}(A_{\mathrm m})`$。这一限度的来历如下。假如整段路径上的余项确实满足

```math
\left\lVert A(s)-A_{\mathrm I}(s)\right\rVert_2\le0.4\,\sigma_{\min}(A_{\mathrm m}),
```

那么由 $`\lVert A_{\mathrm m}^{+}\rVert_2=1/\sigma_{\min}(A_{\mathrm m})`$，折算到中点的余项在谱范数下不超过 $`0.4`$。插值的部分若在同一范数下也小于 $`\tfrac12`$，两者相加仍小于 1，$`A(s)`$ 便在整段路径上满行秩。

**实际的检查没有达到这样的证明。** 转动的估计只考察一行的简化模型，定距的估计只涉及定距方程，两者分别比较，没有合成整个余项的界；没有冗余时，插值的部分所用的又不是谱范数。因此，二次插值的部分有严格的界，余项只有估计。况且广义位置的线性插值，未必就是运动实际经过的路径。途中的检查能够识别可能越过奇异位置的步，不能排除一切越过奇异位置的情形。

$`r=0`$ 时没有最弱的组合可以比较，途中只核对中点的最大奇异值仍不超过 $`\varepsilon_\sigma`$。全部约束都是坐标耦合时 $`J`$ 恒定，两项检查都不需要。

任一项不通过，这一步被拒绝。缩短步长可以减小步内的变化，却不能使已经越过步末限度的位置通过检查。积分因约束不能满足而无法继续时，若最近一次接受的位置上 $`\sigma_r(q)\le10^{-2}\sigma_r(q_0)`$，便认为机构已经接近奇异位置，推进到此为止，保留已经走过的运动。这个较宽的限度只用来判断无法继续的原因。两个限度都只说明最弱的组合比起动时减弱了多少，不是到奇异位置的距离。

## 7. 起动

运动须从闭合位置与相容速度开始。给定的初始量往往与约束差少许，差别可能只是书写时的舍入，也可能是机构的一部分尚未给准。前者可以代为修正，后者须由使用者指明哪些部分可以移动。以下称可以移动的坐标为跟随坐标，其余为保持坐标。

### 7.1 闭合起动位置

先只移动跟随坐标。以 $`J_F`$、$`M_{FF}`$ 表示 $`J`$ 与 $`M`$ 中属于跟随坐标的块，每次取 $`J_F\delta_F=-g`$ 的最小二乘解中 $`\delta_F^{\mathsf T}M_{FF}\delta_F`$ 最小的一个；分量超过 $`0.1`$ m 或 rad 时按比例缩短，误差没有减小时减半。跟随坐标不能使约束闭合时，剩下的误差再由全部坐标按第 6.2 节一起消除。这最后一步属于舍入：有保持坐标时，剩下的误差与保持坐标的改动都不得超过 $`10^{-4}`$ m 或 rad，否则拒绝起动。自由体姿态的改动以角位移的模计，第 7.3 节中角速度的改动也是如此。

限制全部相对转动的方程，在这里改以旋转向量 $`\theta\,\mathbf k`$ 度量误差。它在 $`\theta=\pi`$ 处不为零，相差半周的位置因此不会被当作已经闭合。它的变化率近似取为第一坐标系中的相对角速度，两者在 $`\theta=0`$ 处相同。

有约束容许冗余时，全部坐标的修正还要避免多余的移动。离开闭合位置，重复的方程也可能显得独立，按全部方程修正会使机构沿自由的方向移动。因此记下跟随坐标修正之后的位置，先按全部方程试作一次闭合，在所到的位置上数出独立方程数；试作不能闭合时，就在记下的位置上数。所得的数少于 $`m`$ 时，从记下的位置重新闭合，每次只用独立的组合。

同一组尺寸可以有几种装配构型。迭代从给定的位置出发，到达的不一定是最近的一种。

### 7.2 起动基准

在闭合的起动位置 $`q_0`$ 上求出 $`G`$、$`w_i`$ 与 $`r`$，$`r>0`$ 时还有 $`\sigma_r(q_0)`$，此后一直沿用。$`r<m`$ 时，参与重复的约束须都容许冗余，并通过第 4.4 节的检验。检验不能通过，或独立方程数不能判定时，不能从这个位置起动。

### 7.3 相容的起动速度

给定的速度先在闭合后的位姿上换基，见[起动状态装配](STARTUP_STATE_ASSEMBLY.md)第 4.5 节，换基之后一般仍不相容。修正时要先分清，哪些方程的组合可以由跟随坐标有效地改变。

为使各方程可以比较，先给它们定标。各方程独立时，每个方程除以它所约束的相对运动对 $`v`$ 的 Jacobian 的 Frobenius 范数：原点方程与定距方程取相对速度，转动方程取相对角速度，坐标耦合取系数向量的模。有冗余时，改取 $`K^{\mathsf T}DJ`$ 行空间的一组标准正交基，使重复的声明不至于放大跟随坐标的作用。记所得的矩阵为 $`H`$，它属于跟随坐标的各列为 $`H_F`$。

对 $`H_F`$ 作奇异值分解。奇异值大于 $`10^{-6}`$ 的左奇异向量，给出跟随坐标能够有效改变的组合；对于其余的组合，跟随坐标的作用很弱，甚至没有。先由保持坐标修正后一类，再由跟随坐标修正前一类，最后以全部坐标消去剩余的误差，每次都取所选坐标的质量度量下最小的改动。没有指明跟随坐标时，全部方程都由保持坐标修正。保持坐标的改动同样只容许舍入，不得超过 $`10^{-3}`$ m/s 或 rad/s。有冗余时，最后还要作第 6.3 节的核对。

## 8. 数学性质与适用条件

- **约束的类型。** 约束只含位置、不显含时间、双向且理想。输入转角改变坐标系的姿态，若因此改变约束两端的相对位姿，方程便随时间改变；带约束的系统所以不容许在运动中改变输入转角。
- **运动与载荷。** 质量矩阵正定、加速度方程有解时，约束的广义力与加速度是唯一的。乘子只在各方程独立时唯一；有冗余时，所给的分担由第 4.5 节的取法决定，不是对实际分担的预测。
- **能量。** 约束力在相容速度上不做功，多体篇第 8 节的能量关系不变。在数值解中，步末的速度投影不改变位置，也不增加动能，减小的量是速度改动的二次量。
- **质量矩阵。** 求解以树的质量矩阵正定为前提，条件见多体篇第 8 节；约束不能弥补树自身缺少的惯量。部件的质量或惯量相差悬殊时，$`M`$ 的分解与约束响应的求解都可能失去所需的精度。
- **度量的约定。** 几何度量以 1 rad 折合 1 m，机构的尺寸与 1 m 相差很大时，转动与平动的相对权重随之改变。它影响独立方程数的判断、冗余时的分担与第 6.5 节的检查，不改变方程独立时的加速度与反力。
- **奇异位置。** 几支运动相交时，约束方程不能决定机构走哪一支。独立性减弱到使积分无法继续时，按第 6.5 节识别这种情形，保留此前的运动，不替机构选择。
- **局部性。** 闭合、分辨冗余与途中的检查都只用到邻近的位置。步长有限时，它们不能严格保证整个运动停留在同一种装配构型上。

## 9. 源码映射

| 理论对象 | 主要实现 |
|---|---|
| 三种约束的声明 | `FramePairConstraint`、`DistanceConstraint`、`CoordinateCouplingConstraint`，见 [`constraint.h`](../../../libs/multibody_constraints/include/orvd/multibody_constraints/constraint.h) 所含的各头文件 |
| 误差、$`J`$ 与 $`\gamma`$ | `MultibodyConstraints::CalcEquations`，见 [`multibody_constraints.cc`](../../../libs/multibody_constraints/src/multibody_constraints.cc)；各种约束的方程见 [`frame_pair_equations.cc`](../../../libs/multibody_constraints/src/frame_pair_equations.cc)、[`distance_equations.cc`](../../../libs/multibody_constraints/src/distance_equations.cc) 与 [`coordinate_coupling_equation.cc`](../../../libs/multibody_constraints/src/coordinate_coupling_equation.cc) |
| 乘子与受约束的加速度 | `MultibodyConstraints::ApplyConstraintForces`、`FactorResponse`、`SolveResponse`，见 [`multibody_constraints.cc`](../../../libs/multibody_constraints/src/multibody_constraints.cc) |
| $`G`$、$`w_i`$ 与独立方程数 | `MultibodyConstraints::MeasureStart`，见 [`independence.cc`](../../../libs/multibody_constraints/src/independence.cc) |
| 独立的组合，冗余与奇异位置的分辨，乘子的改变量 | `EquationDirections`、`RequireCompatibleMotion`、`CheckNearbyPositions`、`ExamineIndependence`，见 [`redundancy.cc`](../../../libs/multibody_constraints/src/redundancy.cc) |
| 反力分量是否唯一 | `JudgeReactions`，见 [`reaction_uniqueness.cc`](../../../libs/vehicle_simulation/src/reaction_uniqueness.cc) |
| 约束反力与耦合载荷；含约束的铰反力 | `CalcReactions`、`CalcCouplingLoads`、`AppendAppliedLoads`，见 [`multibody_constraints.h`](../../../libs/multibody_constraints/include/orvd/multibody_constraints/multibody_constraints.h)；`CompiledSystemPlan::CalcJointReactions`，见 [`compiled_system_plan.cc`](../../../libs/system_assembly/src/compiled_system_plan.cc) |
| 位置的闭合与速度的投影 | `ClosePositions`、`CloseVelocities`，见 [`multibody_constraints.cc`](../../../libs/multibody_constraints/src/multibody_constraints.cc) |
| 步末与途中的检查，奇异位置附近的判断 | `CloseStateReachedFrom`、`DescribeSingularPosition`，见 [`independence.cc`](../../../libs/multibody_constraints/src/independence.cc)；余项的估计 `EstimateTurnRemainder`，见 [`frame_pair_equations.cc`](../../../libs/multibody_constraints/src/frame_pair_equations.cc)，`EstimateDirectionRemainder`，见 [`distance_equations.cc`](../../../libs/multibody_constraints/src/distance_equations.cc) |
| 闭合起动位置与速度 | `AssemblePositions`、`AssembleVelocities`，见 [`assemble_start.cc`](../../../libs/multibody_constraints/src/assemble_start.cc) |
| 约束并入完整右端与步末修正 | `CompiledSystemPlan::CalcStateTimeDerivatives`、`CorrectStepEnd`，见 [`compiled_system_plan.cc`](../../../libs/system_assembly/src/compiled_system_plan.cc) |
