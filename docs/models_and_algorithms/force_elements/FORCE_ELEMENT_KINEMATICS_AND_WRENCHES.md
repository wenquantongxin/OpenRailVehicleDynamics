[English](FORCE_ELEMENT_KINEMATICS_AND_WRENCHES.en.md)

# 力元连接运动学与空间扳手

力元作用于两个坐标系之间，按二者的相对运动产生载荷。本篇推导两端的相对运动、力元作用于两端的扳手以及二者之间的功率关系，作为各力元本构推导的共同基础。扳手（wrench）指作用于一个刚体的合力，连同关于某一取矩点的合力矩。

## 1. 对象与记号

### 1.1 两端、两刚体与三个坐标系

参考端坐标系 A 与对端坐标系 C 分别固定在刚体 $`\mathcal A`$ 与 $`\mathcal C`$ 上，原点为安装点 $`A_o`$ 与 $`C_o`$。两个坐标系的原点与姿态可以不同于所在刚体的体坐标系。参考端坐标系的第一、二、三轴即它的 x、y、z 轴，在车辆模型中也称为纵向、横向与垂向作用轴，它们在空间中的方向由安装姿态决定。I 为惯性系，旋转矩阵 $`R_{IA}`$ 将 A 中的分量变换到 I。

任一端也可以固定在世界上，即相对惯性系 I 静止。该端的速度与角速度为零，第 2 节的相对运动与第 4 节的功率关系照常成立；该端的载荷由世界承受，不进入多体方程。

力元的力可以沿参考端坐标系的坐标轴作用，也可以沿两安装点的瞬时连线作用，由各力元的本构律规定。模型中的一个具体力元称为元件。

若安装坐标系的姿态由输入转角给定，本篇的运动学与功率关系适用于转角保持不变的时间区间，见[多体动力学方程](../multibody_dynamics/MULTIBODY_EQUATIONS_OF_MOTION.md)第 2.1 节。

### 1.2 记号表

| 记号 | 含义 |
|---|---|
| $`\mathbf p_A,\mathbf p_C`$ | 两安装点在 I 中的位置 |
| $`\mathbf d_I,\mathbf d_A`$ | 对端安装点相对参考端安装点的位置，在 I 与 A 中表达 |
| $`R_{IA},R_{IC},R_{AC}`$ | 两端的姿态与相对姿态 |
| $`\mathbf v_{Ao},\mathbf v_{Co}`$ | 两安装点相对 I 的速度，在 I 中表达 |
| $`\boldsymbol\omega_A,\boldsymbol\omega_C`$ | 两刚体相对 I 的角速度，在 I 中表达 |
| $`\mathbf u_A,\mathbf u_I`$ | 对端安装点相对参考端坐标系的速度，在 A 与 I 中表达 |
| $`\boldsymbol\omega_{rel,A},\boldsymbol\omega_{rel,I}`$ | C 相对 A 的角速度，在 A 与 I 中表达 |
| $`l,\mathbf e_I,\mathbf e_A`$ | 两安装点的距离，以及由 $`A_o`$ 指向 $`C_o`$ 的单位向量 |
| $`\mathbf f,\mathbf m`$ | 参考端所受的力与力偶，末下标表示表达系 |
| $`\mathcal W_Q^E[\mathcal A]`$ | 作用于刚体 $`\mathcal A`$、关于点 Q 取矩、在 E 中表达的扳手 |
| $`\mathbf x_B,R_{IB},\mathbf r_Q^{B}`$ | 受力刚体的体坐标系 B 的原点位置与姿态，以及点 Q 在 B 中的坐标 |
| $`\mathbf v^{(\mathcal A)}(\mathbf x)`$ | 刚体 $`\mathcal A`$ 在空间点 $`\mathbf x`$ 处的速度 |
| $`\mathcal P,\mathcal V,\mathcal D`$ | 力元对两刚体的总功率、力元的储能与耗散率 |

### 1.3 坐标与符号

旋转、扳手与单位采用[坐标与记号约定](../CONVENTIONS_AND_NOTATION.md)。$`\mathop{\mathrm{skew}}(\mathbf w)\mathbf x=\mathbf w\times\mathbf x`$，$`\mathbf a\circ\mathbf b`$ 表示逐分量乘积，$`\mathbf e_i`$ 为第 $`i`$ 个标准基向量，$`i=1,2,3`$。力元的标量刚度和阻尼记为 $`k,c`$；矩阵或向量形式的系数由各篇定义。

按该约定的完整写法，$`\mathbf v_{Ao}=\mathbf v_{IAo\_I}`$，$`\boldsymbol\omega_A=\boldsymbol\omega_{IA\_I}`$，$`\mathbf u_A=\mathbf v_{ACo\_A}`$，$`\boldsymbol\omega_{rel,A}=\boldsymbol\omega_{AC\_A}`$。在力元各篇中，字母 C 表示对端坐标系。扳手的分量按力矩、力的次序书写；两端的扳手换算到同一取矩点后互为相反数。

## 2. 相对运动

### 2.1 相对位置与相对姿态

对端安装点相对参考端安装点的位置，以及 C 相对 A 的姿态为

```math
\mathbf d_I=\mathbf p_C-\mathbf p_A,\qquad
\mathbf d_A=R_{IA}^{\mathsf T}\mathbf d_I,\qquad
R_{AC}=R_{IA}^{\mathsf T}R_{IC}.
```

三向平动弹簧—阻尼力元与参考坐标系线性衬套以 $`\mathbf d_A`$ 的三个分量为变形；点对点力元取 $`\mathbf d_I`$ 的长度与方向；侧滚弹簧—阻尼力偶由 $`R_{AC}`$ 度量相对侧滚。

### 2.2 刚体上任一点的速度

刚体 $`\mathcal A`$ 在空间点 $`\mathbf x`$ 处的速度为

```math
\mathbf v^{(\mathcal A)}(\mathbf x)
=\mathbf v_{Ao}+\boldsymbol\omega_A\times(\mathbf x-\mathbf p_A).
```

其中 $`\mathbf x`$ 可以位于刚体的刚性延伸部分。刚体 $`\mathcal C`$ 的速度有同样的表达式，换用相应的位置与角速度即可。

### 2.3 对端安装点相对参考端坐标系的速度

由 $`\dot R_{IA}=\mathop{\mathrm{skew}}(\boldsymbol\omega_A)R_{IA}`$，对相对位置求导：

```math
\dot{\mathbf d}_A
=R_{IA}^{\mathsf T}
(\mathbf v_{Co}-\mathbf v_{Ao}-\boldsymbol\omega_A\times\mathbf d_I).
```

定义

```math
\mathbf u_I=\mathbf v_{Co}-\mathbf v_{Ao}-\boldsymbol\omega_A\times\mathbf d_I,\qquad
\mathbf u_A=R_{IA}^{\mathsf T}\mathbf u_I=\dot{\mathbf d}_A.
```

$`\mathbf v_{Ao}+\boldsymbol\omega_A\times\mathbf d_I`$ 是参考端坐标系在点 $`C_o`$ 处的牵连速度，即第 2.2 节的 $`\mathbf v^{(\mathcal A)}(\mathbf p_C)`$。因此 $`\mathbf u_I=\mathbf v_{Co}-\mathbf v^{(\mathcal A)}(\mathbf p_C)`$ 是对端安装点的绝对速度减去牵连速度，也就是它相对参考端坐标系的速度。与两安装点的速度之差 $`\mathbf v_{Co}-\mathbf v_{Ao}`$ 相比，$`\mathbf u_I`$ 还减去了 $`\boldsymbol\omega_A\times\mathbf d_I`$。这一项由参考端坐标系的转动引起，方向垂直于两安装点的连线，下文称为牵连项。

### 2.4 相对角速度与相对姿态的导数

C 相对 A 的角速度为

```math
\boldsymbol\omega_{rel,I}=\boldsymbol\omega_C-\boldsymbol\omega_A,\qquad
\boldsymbol\omega_{rel,A}=R_{IA}^{\mathsf T}\boldsymbol\omega_{rel,I}.
```

对 $`R_{AC}=R_{IA}^{\mathsf T}R_{IC}`$ 求导，并利用旋转保持叉乘的性质，得到

```math
\dot R_{AC}
=R_{IA}^{\mathsf T}\mathop{\mathrm{skew}}(\boldsymbol\omega_C-\boldsymbol\omega_A)R_{IC}
=\mathop{\mathrm{skew}}(\boldsymbol\omega_{rel,A})R_{AC}.
```

相对角速度由两刚体的运动直接确定。若用一组姿态角描述相对姿态，相对角速度一般不等于这些角的时间导数，二者由依赖姿态的线性映射联系。

### 2.5 两安装点的距离及其变化率

两安装点分离，即 $`l=\|\mathbf d_I\|>0`$ 时，连线的单位向量与距离的变化率为

```math
\mathbf e_I=\frac{\mathbf d_I}{l},\qquad
\mathbf e_A=\frac{\mathbf d_A}{l},\qquad
\dot l=\mathbf e_I\cdot(\mathbf v_{Co}-\mathbf v_{Ao})
=\mathbf e_A\cdot\mathbf u_A.
```

最后一个等号来自 $`\mathbf d_I\cdot(\boldsymbol\omega_A\times\mathbf d_I)=0`$：牵连项垂直于连线，不改变两安装点的距离。因此，距离的变化率既可由两安装点的速度之差求得，也可由对端安装点相对参考端坐标系的速度求得。在点对点力元中，$`\dot l`$ 就是元件的伸缩速度。

### 2.6 弹性变形的变化率

车辆匀速平稳行进时，各弹簧的变形应保持不变。求这种运动的速度，需要知道弹性变形怎样随两端的速度变化。由两端的相对位置或相对姿态直接决定的弹性力，各对应一个变形量。记 A 的第 $`i`$ 轴在 I 中的单位向量为 $`\mathbf a_i=R_{IA}\mathbf e_i`$，各变形量及其变化率为

| 弹性力 | 变形量 | 变化率 |
|---|---|---|
| 三向平动弹簧—阻尼力元与参考坐标系线性衬套，沿 A 的第 $`i`$ 轴 | $`d_{A,i}`$ | $`u_{A,i}=\mathbf a_i\cdot(\mathbf v_{Co}-\mathbf v_{Ao})+(\mathbf a_i\times\mathbf d_I)\cdot\boldsymbol\omega_A`$ |
| 点对点线性弹簧—阻尼力元与点对点迟滞弹簧，$`l_0`$ 为名义长度 | $`l-l_0`$ | $`\dot l=\mathbf e_I\cdot(\mathbf v_{Co}-\mathbf v_{Ao})`$ |
| 侧滚弹簧—阻尼力偶 | $`(R_{AC})_{32}=\mathbf a_3\cdot R_{IC}\mathbf e_2`$ | $`\left(R_{IC}\mathbf e_2\times\mathbf a_3\right)\cdot(\boldsymbol\omega_C-\boldsymbol\omega_A)`$ |

各变化率都是两端速度与角速度的线性函数，两端的运动又是广义速度 $`v`$ 的线性函数。表中每个为正的刚度对应一行，各行组成只依赖位形的矩阵 $`E(q)`$，$`E(q)v`$ 的各分量就是各弹簧的变形率。侧滚弹簧的变形率与该力元阻尼所用的相对角速度分量 $`\omega_{rel,A,1}`$ 一般不同；两者对任意的相对角速度都相等，当且仅当两端的 y 轴同向。

串联力元中弹簧的变形由内力决定，不能单由两端的位置确定，因此不在 $`E(q)`$ 之中。沿作用方向的伸长速度保持不变时，内力趋于使其导数为零的值，也就是阻尼器在该速度下的力：串联弹簧—黏性阻尼力元为 $`c\,u_{A,i}`$，点对点串联弹簧—双斜率阻尼力元为其阻尼律在 $`\dot l`$ 处的值。

求车辆以给定速度行进的状态时，速度的构造以满足约束为先，在此基础上尽可能使 $`E(q)v=0`$。串联力元的内力取所得运动下的稳态值。求解方法见[预载与起动状态的求解](../multibody_dynamics/PRELOAD_AND_RUNNING_START.md)第 4 节，钢轨与路面上的起动分别见该篇第 5、6 节。

## 3. 两端的扳手与取矩点的变换

### 3.1 扳手的作用点

每条扳手须指明受力刚体、作用点、表达系，以及关于作用点的力矩和力。作用点 Q 固定在受力刚体上，其空间位置为 $`\mathbf x_Q`$。以 B 表示该刚体的体坐标系，点 Q 在 B 中的坐标为

```math
\mathbf r_Q^{B}
=R_{IB}^{\mathsf T}(\mathbf x_Q-\mathbf x_B).
```

力元的扳手以两安装点为作用点，安装点的体坐标是常量；扳手在 I 中表达。

### 3.2 沿参考端坐标系各轴的力与附加力矩

记 $`\mathbf f_I=R_{IA}\mathbf f_A`$。对端刚体在安装点 $`C_o`$ 受力 $`-\mathbf f_I`$。各分力的作用轴随参考端坐标系转动，可以把力元设想为一端固接于参考端刚体、另一端在 $`C_o`$ 处与对端刚体相接的可变形构件，它在 $`C_o`$ 处传递力而不传递力矩。力元自身的惯性不计，参考端刚体所受的载荷因此等效于在同一空间点 $`C_o`$ 受力 $`\mathbf f_I`$。两端的扳手各以自己的安装点为作用点，须把后一个力由 $`C_o`$ 平移到 $`A_o`$。按力的平移定理，平移后须附加力矩 $`\mathbf d_I\times\mathbf f_I`$，两端的扳手为

```math
\mathcal W_{A_o}^{I}[\mathcal A]
=(\mathbf d_I\times\mathbf f_I,\ \mathbf f_I),\qquad
\mathcal W_{C_o}^{I}[\mathcal C]
=(\mathbf 0,\ -\mathbf f_I).
```

参考端扳手中的 $`\mathbf d_I\times\mathbf f_I`$ 称为附加力矩。两端的合力为零，关于任意点 O 的合力矩为

```math
(\mathbf p_A-\mathbf x_O)\times\mathbf f_I
+\mathbf d_I\times\mathbf f_I
-(\mathbf p_C-\mathbf x_O)\times\mathbf f_I=\mathbf 0.
```

合力矩为零只确定两端力矩之和，不能确定它们怎样分配。若把力矩 $`\boldsymbol\tau`$ 从参考端移到对端，两端扳手的总功率就增加 $`\boldsymbol\tau\cdot(\boldsymbol\omega_C-\boldsymbol\omega_A)`$。载荷给定时，要使第 4.2 节的关系对两端任意选取的速度都成立，必须有 $`\boldsymbol\tau=\mathbf 0`$，附加力矩因而全部作用于参考端。

### 3.3 力偶

参考端所受的力偶为 $`\mathbf m_A`$，对端受到大小相等、方向相反的力偶：

```math
\mathcal W_{A_o}^{I}[\mathcal A]=(\mathbf m_I,\ \mathbf 0),\qquad
\mathcal W_{C_o}^{I}[\mathcal C]=(-\mathbf m_I,\ \mathbf 0),\qquad
\mathbf m_I=R_{IA}\mathbf m_A.
```

力偶与取矩点无关，两端的合力与合力矩均为零。它可以与第 3.2 节的力同时作用。

### 3.4 沿两安装点连线的力

以拉力 $`F>0`$ 表示两端相互拉近：

```math
\mathbf f_I=F\mathbf e_I,\qquad
\mathcal W_{A_o}^{I}[\mathcal A]=(\mathbf 0,\ F\mathbf e_I),\qquad
\mathcal W_{C_o}^{I}[\mathcal C]=(\mathbf 0,\ -F\mathbf e_I).
```

由于 $`\mathbf d_I\times\mathbf e_I=\mathbf 0`$，附加力矩为零，两端的力关于任意点的合力矩也为零。

### 3.5 换算到刚体原点

将关于点 Q 的力矩换算到受力刚体的原点，即体坐标系 B 的原点 $`B_o`$：

```math
\boldsymbol\tau_{B_o}
=\boldsymbol\tau_Q+(R_{IB}\mathbf r_Q^{B})\times\mathbf f.
```

力保持不变。力因作用点偏离刚体原点而产生的力矩，与扳手中原有的力矩一起进入多体方程；力偶在换算前后不变。

## 4. 功率关系

### 4.1 单个刚体上扳手的功率

扳手对刚体 $`\mathcal A`$ 的功率，是力与作用点速度的内积加上力矩与角速度的内积：

```math
\mathcal P_{\mathcal A}
=\mathbf f\cdot\mathbf v^{(\mathcal A)}(\mathbf x_Q)
+\boldsymbol\tau_Q\cdot\boldsymbol\omega_A.
```

由第 2.2 节的速度公式、第 3.5 节的力矩换算公式以及恒等式

```math
\boldsymbol\omega\cdot(\mathbf d\times\mathbf f)
=\mathbf f\cdot(\boldsymbol\omega\times\mathbf d)
```

可知，功率与取矩点的选取无关。旋转保持点积，故功率也与表达系的选择无关。

### 4.2 沿参考端坐标系各轴的力

第 3.2 节的扳手给出

```math
\mathcal P
=\mathbf f_I\cdot\mathbf v_{Ao}
+\boldsymbol\omega_A\cdot(\mathbf d_I\times\mathbf f_I)
-\mathbf f_I\cdot\mathbf v_{Co}
=-\mathbf f_A\cdot\mathbf u_A.
```

即参考端所受的力与对端安装点相对参考端坐标系的速度功率共轭。若弹性力是储能的梯度 $`\mathbf f_{\mathrm{el}}=\partial\mathcal V/\partial\mathbf d_A`$，它对两刚体的功率为 $`-\dot{\mathcal V}`$；光滑的弹性律存在储能函数，要求 $`\partial f_{\mathrm{el},i}/\partial d_{A,j}=\partial f_{\mathrm{el},j}/\partial d_{A,i}`$。

### 4.3 力偶

第 3.3 节的扳手给出

```math
\mathcal P
=\mathbf m_I\cdot(\boldsymbol\omega_A-\boldsymbol\omega_C)
=-\mathbf m_A\cdot\boldsymbol\omega_{rel,A}.
```

即力偶与相对角速度功率共轭。若以姿态角表示功率，其变换遵循[多体动力学](../multibody_dynamics/MULTIBODY_EQUATIONS_OF_MOTION.md)第 3.2 节的速率映射与共轭力矩关系。

### 4.4 沿两安装点连线的力

由第 3.4 节与第 2.5 节，

```math
\mathcal P
=F\mathbf e_I\cdot(\mathbf v_{Ao}-\mathbf v_{Co})
=-F\dot l.
```

即轴向拉力与两安装点距离的变化率功率共轭。

### 4.5 功率一致性条件

本构律给出的力或力矩与相应的速度量作内积，得到元件吸收的功率。两端扳手对两刚体的总功率必须等于它的相反数，元件的储能与耗散才与两刚体的能量变化相符。这一要求称为功率一致性条件，它规定了每种施力方式所对应的速度输入：

| 施力方式 | 速度输入 | 对两刚体的总功率 |
|---|---|---|
| 沿参考端坐标系各轴的力，参考端另受附加力矩 | $`\mathbf u_A=\dot{\mathbf d}_A`$ | $`-\mathbf f_A\cdot\mathbf u_A`$ |
| 力偶 | $`\boldsymbol\omega_{rel,A}`$ | $`-\mathbf m_A\cdot\boldsymbol\omega_{rel,A}`$ |
| 沿两安装点连线的力 | $`\dot l`$ | $`-F\dot l`$ |

几种载荷可以叠加，对应的功率随之相加。具有储能 $`\mathcal V`$ 与耗散率 $`\mathcal D\ge0`$ 的力元满足 $`\mathcal P+\dot{\mathcal V}+\mathcal D=0`$；带内变量的力元，其内部储能一并计入 $`\mathcal V`$。

若储能还有下界，则对任一给定初态，力元到此后任一时刻为止向两刚体净输出的能量都不超过一个只取决于初态的上界。这样的力元称为无源的（[Willems, 1972](https://doi.org/10.1007/BF00276493)）。

## 5. 计算过程

### 5.1 相对运动

由两端的位姿求得 $`\mathbf d_I,\mathbf d_A,R_{AC}`$，再由两端的速度与角速度求得 $`\mathbf u_A,\boldsymbol\omega_{rel,A}`$，其中 $`\mathbf u_A`$ 已减去第 2.3 节的牵连速度。这些量由当前的位形与速度确定。固定在刚体上的安装点还给出扳手的受力刚体与作用点的体坐标。

### 5.2 两端的扳手

- **沿参考端坐标系各轴的力**：三向平动弹簧—阻尼、串联弹簧—黏性阻尼和奇对称饱和分段线性阻尼力元采用第 3.2 节的形式。
- **力偶**：侧滚弹簧—阻尼力偶采用第 3.3 节的形式。
- **沿两安装点连线的力**：点对点力元采用第 3.4 节的形式。

参考坐标系线性衬套叠加前两种形式。每个元件对每个位于刚体上的一端给出一条扳手，其中包含该端所受的全部力与力矩。

### 5.3 内变量的导数

两种串联力元的内力是内变量，由本构律同时给出载荷和内力的导数。内力以 N 计，是系统状态 $`[q;v;z]`$ 中 $`z`$ 的分量；完整的状态导数为 $`[N(q)v;\dot v;\dot z]`$。

## 6. 数学性质与适用条件

- **变形的零点。** 相对位置与相对姿态由两端坐标系的位姿确定，计算时不另行扣除自然长度或安装偏差。弹性力为零的位置由弹簧的本构律与名义力确定；力元的总载荷是否为零，还取决于相对速度与内变量。名义力是弹簧在变形为零时的力：对三向平动弹簧—阻尼力元，指两安装点重合时的力；对点对点迟滞弹簧，指两安装点的距离等于名义长度时的力。它对每个元件分别给定，在运动中保持不变。
- **端点。** 两端是两个不同的坐标系。沿两安装点连线的方向要求 $`l>0`$；沿参考端坐标系各轴的形式在两安装点重合时仍有定义。
- **参考端的选取。** 各向异性系数的方向随参考端坐标系运动。交换两端会同时改变表达系、牵连项和附加力矩所作用的刚体，因此参考端的选取是本构的一部分。
- **沿连线的运动。** 牵连项沿连线的投影为零。点对点力元交换两端后，$`l,\dot l`$ 不变，方向向量反向，作用于各刚体的力不变。
- **转动。** 相对角速度由两刚体的运动确定，直接用作输入时不产生姿态角的奇异性；若改用姿态角，其速率映射有各自的适用范围。

## 7. 源码映射

| 理论对象 | 主要实现 |
|---|---|
| 两端、元件与各种力元的集合 | `ForceElementEnd`、`BoundForceElement`、`VehicleForceElementCollection`，见 [vehicle_force_elements.h](../../../libs/forces/include/orvd/forces/vehicle_force_elements.h) |
| 两端的相对运动 | `CalcRelativeMotion`，见 [vehicle_force_plan.cc](../../../libs/forces/src/vehicle_force_plan.cc) |
| 各力元的本构律，以及串联力元内力的导数 | `CalcForce`，见 [vehicle_force_plan.cc](../../../libs/forces/src/vehicle_force_plan.cc) |
| 惯性系中的力、参考端的附加力矩与两端的扳手 | `VehicleForcePlan::CalcAppliedForces`，见 [vehicle_force_plan.cc](../../../libs/forces/src/vehicle_force_plan.cc) |
| 两端的位姿、相对速度与相对角速度，以及安装点的体坐标 | `MultibodyModel` 的相应查询，见 [multibody_model.h](../../../libs/multibody_model/include/orvd/multibody_model/multibody_model.h) |
| 弹性变形率的矩阵 $`E(q)`$ 与串联力元的稳态内力 | `VehicleForcePlan::CalcElasticDeformationJacobian`、`VehicleForcePlan::CalcSteadySeriesForces`，见 [vehicle_force_plan.cc](../../../libs/forces/src/vehicle_force_plan.cc) |
| 扳手的表示 | `AppliedBodyWrench`，见 [multibody_applied_forces.h](../../../libs/multibody_model/include/orvd/multibody_model/multibody_applied_forces.h) |
| 完整的状态导数 | `CompiledSystemPlan::CalcStateTimeDerivatives`，见 [compiled_system_plan.cc](../../../libs/system_assembly/src/compiled_system_plan.cc) |
