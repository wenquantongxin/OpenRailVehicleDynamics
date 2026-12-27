[English](TYRE_ROAD_CONTACT_PACEJKA_SIMILARITY.en.md)

# 轮胎—路面接触：Pacejka 相似模型

本篇说明 ORVD 如何由车轮的位姿与速度求出一个轮胎在平直路面上所受的力与力矩。模型是单接触点的稳态力律加一个横向松弛状态：法向力由线性弹簧与阻尼给出，纵向力与横向力由一条参考曲线经相似缩放得到，横向力经一阶松弛后与纵向力、法向力一起合成作用于轮心的扳手。

## 1. 范围

对象是一个轮胎与路面的接触。输入是车轮刚体的轮心位置、轮心速度、角速度与轮轴方向，路面的单位法向与纵、横两个摩擦系数，以及该轮胎的横向力状态；输出是作用于轮心的一条扳手和横向力状态的导数。

相似缩放的思想见 Pacejka《Tire and Vehicle Dynamics》[第 4 章](https://doi.org/10.1016/B978-0-08-097016-5.00004-8) 4.2 节，理论滑移与刷子模型见该书[第 3 章](https://doi.org/10.1016/B978-0-08-097016-5.00003-6)，单接触点的松弛见[第 7 章](https://doi.org/10.1016/B978-0-08-097016-5.00007-3)。第 6.1 节的参考曲线是本库采用的具体形式。

本篇不含路面起伏、离地、零速与锁轮，见第 10 节。载荷怎样进入多体方程见[多体动力学方程](../multibody_dynamics/MULTIBODY_EQUATIONS_OF_MOTION.md)第 7 节，状态的初值见[起动状态装配](../multibody_dynamics/STARTUP_STATE_ASSEMBLY.md)。

## 2. 记号

世界系、单位与扳手的写法沿用[坐标与记号约定](../CONVENTIONS_AND_NOTATION.md)。下表只列本篇新增的记号。

| 记号 | 含义 | 单位 |
|---|---|---|
| $`\mathbf n`$ | 路面的单位法向，指向上方 | — |
| $`\mathbf a`$ | 自转轴的单位向量，指向车轮左侧 | — |
| $`\mathbf e_x`$、$`\mathbf e_y`$ | 接触轴系在路面内的前向轴与左向轴 | — |
| $`\gamma`$ | 外倾角 | rad |
| $`h`$、$`\delta`$ | 轮心到路面的高度；径向压缩量 | m |
| $`r_0`$、$`r_e`$、$`k_r`$ | 自由半径、有效滚动半径、有效半径系数 | m、m、— |
| $`c_z`$、$`d_z`$ | 竖向刚度与竖向阻尼 | N/m、N·s/m |
| $`F_z`$ | 法向力，路面对轮胎向上为正 | N |
| $`\Omega`$ | 车轮绝对角速度沿自转轴的分量 | rad/s |
| $`v_x`$、$`v_y`$ | 轮心速度沿 $`\mathbf e_x`$、$`\mathbf e_y`$ 的分量 | m/s |
| $`\kappa`$、$`\tan\alpha`$ | 纵向滑移；侧偏角的正切 | — |
| $`\sigma_x`$、$`\sigma_y`$、$`\sigma`$ | 纵向、横向理论滑移及其合成 | — |
| $`F_{z0}`$、$`\mu_0`$、$`F_0`$ | 名义载荷、名义摩擦系数与名义摩擦力 $`F_0=\mu_0F_{z0}`$ | N、—、N |
| $`C_x`$、$`C_y`$、$`C_y'`$ | 名义载荷下的纵向、横向滑移刚度参数，横向滑移刚度对载荷的斜率 | N、N、— |
| $`\sigma_s`$、$`F_s`$、$`F_\infty`$ | 参考曲线的滑动滑移、滑动力参数与渐近力参数 | —、N、N |
| $`\mu_x`$、$`\mu_y`$ | 路面的纵向、横向摩擦系数 | — |
| $`\Phi(s)`$ | 参考曲线 | N |
| $`p`$、$`w`$、$`a`$、$`t`$ | 胎压、名义宽度、接地半长与拖距 | Pa、m、m、m |
| $`\ell`$ | 横向松弛长度 | m |
| $`c_y`$、$`f_r`$ | 胎体横向刚度；滚动阻力系数 | N/m、— |
| $`F_x^{\mathrm{ss}}`$、$`F_y^{\mathrm{ss}}`$ | 稳态纵向力与稳态横向力 | N |
| $`F_y`$ | 松弛后的横向力，本篇的内变量 | N |
| $`d`$ | 行进方向，$`d=\mathop{\mathrm{sgn}}(v_x)`$ | — |

## 3. 坐标与正号

路面是世界系中过原点的水平面。世界系的 $`+z`$ 向下，所以路面的上法向是 $`\mathbf n=-\mathbf e_z^{W}`$，路面即 $`z=0`$。

车轮刚体的体原点是轮心，体系的 $`+y`$ 轴沿轮轴指向车轮右侧。自转轴取其反向，$`\mathbf a=-\mathbf y_B`$，指向左侧；车轮向前滚动时绕 $`\mathbf a`$ 的角速度为正。接触轴系由自转轴与路面法向确定：

```math
\mathbf e_x=\frac{\mathbf a\times\mathbf n}{\lVert\mathbf a\times\mathbf n\rVert},
\qquad
\mathbf e_y=\mathbf n\times\mathbf e_x.
```

$`(\mathbf e_x,\mathbf e_y,\mathbf n)`$ 是右手系，依次指向前、左、上；$`\mathbf e_x`$ 是车轮平面与路面的交线方向。力、速度与滑移都在这个轴系中分解，力一律是路面作用于车轮的力。

外倾角是自转轴相对路面的仰角：

```math
\gamma=\arcsin(\mathbf a\cdot\mathbf n).
```

$`\gamma>0`$ 时轮轴左端抬高，车轮顶部倒向右侧。

## 4. 几何与法向力

轮心在世界系中的位置为 $`\mathbf p_c`$，速度为 $`\mathbf v_c`$。轮心高度、压缩量及其变化率为

```math
h=\mathbf p_c\cdot\mathbf n,
\qquad
\delta=r_0-h,
\qquad
\dot\delta=-\mathbf v_c\cdot\mathbf n.
```

压缩量按轮心高度计，不随外倾修正。法向力是线性弹簧与线性阻尼之和：

```math
F_z=c_z\,\delta+d_z\,\dot\delta.
```

有效滚动半径随压缩量线性变化：

```math
r_e=r_0-k_r\,\delta.
```

$`k_r=1`$ 时 $`r_e`$ 就是轮心高度。以下的滑移力使用含阻尼项的总法向力 $`F_z`$。

## 5. 滑移

自转角速度与轮心速度的两个分量为

```math
\Omega=\boldsymbol\omega\cdot\mathbf a,
\qquad
v_x=\mathbf v_c\cdot\mathbf e_x,
\qquad
v_y=\mathbf v_c\cdot\mathbf e_y,
```

其中 $`\boldsymbol\omega`$ 是车轮刚体相对世界的角速度。$`\Omega`$ 是绝对角速度的分量，不是车轮关节的相对转速。纵向滑移与侧偏角正切为

```math
\kappa=\frac{\Omega\,r_e-v_x}{v_x},
\qquad
\tan\alpha=-\frac{v_y}{v_x}.
```

驱动时 $`\kappa>0`$，制动时 $`\kappa<0`$。力律使用理论滑移：

```math
\sigma_x=\frac{\kappa}{1+\kappa},
\qquad
\sigma_y=\frac{\tan\alpha}{1+\kappa},
\qquad
\sigma=\sqrt{\sigma_x^{2}+\sigma_y^{2}}.
```

因为 $`1+\kappa=\Omega r_e/v_x`$，两个理论滑移就是滑动速度与滚动速度之比：$`\sigma_x=(\Omega r_e-v_x)/(\Omega r_e)`$，$`\sigma_y=-v_y/(\Omega r_e)`$。

## 6. 稳态力律

### 6.1 参考曲线

参考曲线 $`\Phi(s)`$ 给出名义载荷 $`F_{z0}`$ 与名义摩擦系数 $`\mu_0`$ 下，力随滑移 $`s`$ 的变化。它是奇函数，由一条基础曲线与一个摩擦因子相乘而成。记 $`y=\lvert s\rvert/\sigma_s`$，

```math
\Phi(s)=\mathop{\mathrm{sgn}}(s)\,B(y)\,m(y).
```

基础曲线在滑动滑移之内是三次多项式，之外为常数：

```math
B(y)=
\begin{cases}
F_0\left(a_1y+a_2y^{2}+a_3y^{3}\right), & y\le1,
\\ F_0, & y>1,
\end{cases}
\qquad
a_1=\frac{\bar C_y\,\sigma_s}{F_0},\quad a_2=3-2a_1,\quad a_3=a_1-2.
```

以滑移幅值 $`\lvert s\rvert`$ 为自变量时，基础曲线在原点的斜率为第 6.2 节封顶后的横向滑移刚度 $`\bar C_y`$。曲线在 $`y=1`$ 处以零斜率达到 $`F_0`$。摩擦因子 $`m(y)`$ 描述摩擦随滑移的变化，其一般形式为

```math
m(y)=\frac{P+R\,y}{P+y},
\qquad
R=\frac{F_\infty}{F_s},
\qquad
P=\frac{f-R}{1-f},
\qquad
f=\frac{F_s}{F_0}.
```

摩擦因子分三种情形：$`f=1`$ 或 $`R=1`$ 时 $`m\equiv1`$；否则 $`P=0`$ 时 $`m\equiv\lvert R\rvert`$；其余情形用上式，这时 $`m(0)=1`$、$`m(1)=f`$、$`m(\infty)=R`$。参考曲线的零点斜率、滑动滑移处的值与远处的渐近值相应为

| 情形 | $`\Phi'(0)`$ | $`\Phi(\sigma_s)`$ | $`\lim_{s\to\infty}\Phi(s)`$ |
|---|---|---|---|
| $`f=1`$ 或 $`R=1`$ | $`\bar C_y`$ | $`F_0`$ | $`F_0`$ |
| $`P=0`$ | $`\lvert R\rvert\,\bar C_y`$ | $`\lvert R\rvert F_0`$ | $`\lvert R\rvert F_0`$ |
| 其余 | $`\bar C_y`$ | $`F_s`$ | $`F_0F_\infty/F_s`$ |

### 6.2 滑移刚度

纵、横两个滑移刚度先按同一个上限封顶：

```math
\bar C_y=\min\left(C_y,\ \frac{3F_0}{\sigma_s}\right),
\qquad
\bar C_x=\min\left(C_x,\ \frac{3F_0}{\sigma_s}\right).
```

上限 $`3F_0/\sigma_s`$ 来自刷子模型中滑动滑移与刚度的关系 $`\sigma_s=3\mu F_z/C`$。横向滑移刚度取到上限时，$`a_1=3`$，基础曲线的三次段化为刷子模型的 $`F_0\left(1-(1-y)^{3}\right)`$。

横向滑移刚度随法向力线性变化，纵向刚度按同一比例变化，即

```math
C_y(F_z)=\bar C_y+C_y'\,(F_z-F_{z0}),
\qquad
\lambda=\frac{C_y(F_z)}{\bar C_y},
\qquad
C_x(F_z)=\lambda\,\bar C_x.
```

### 6.3 相似缩放与联合滑移

纵、横向共用参考曲线 $`\Phi`$，摩擦力尺度分别为 $`\mu_xF_z`$ 和 $`\mu_yF_z`$。按各方向的滑移刚度与摩擦力尺度之比，将合成滑移 $`\sigma`$ 换算为两个等效滑移

```math
s_y=\lambda\,\frac{F_0}{\mu_yF_z}\,\sigma,
\qquad
s_x=\frac{\bar C_x}{\bar C_y}\,\lambda\,\frac{F_0}{\mu_xF_z}\,\sigma.
```

在 $`s_x`$ 和 $`s_y`$ 处分别求参考力，再结合各自的力尺度和滑移方向分量，得到纵、横向稳态力

```math
F_x^{\mathrm{ss}}=d\,\mathop{\mathrm{sgn}}(\kappa)\,\frac{\lvert\sigma_x\rvert}{\sigma}\,\frac{\mu_xF_z}{F_0}\,\bigl\lvert\Phi(s_x)\bigr\rvert,
\qquad
F_y^{\mathrm{ss}}=d\,\frac{\sigma_y}{\sigma}\,\frac{\mu_yF_z}{F_0}\,\Phi(s_y).
```

$`\sigma=0`$ 时两个力都为零。纵、横向的缩放可以不同，因此路面内的稳态合力未必与滑移向量 $`(\sigma_x,\sigma_y)`$ 平行。前进时 $`d=1`$，非零纵向力与 $`\kappa`$ 同号。当 $`1+\kappa>0`$ 且 $`\Phi(s_y)>0`$ 时，稳态横向力与横向滑动速度反向。

小滑移下 $`\Phi(s)\approx\Phi'(0)\,s`$。若 $`\Phi'(0)=\bar C_y`$，则 $`F_x^{\mathrm{ss}}\approx d\,C_x(F_z)\,\sigma_x`$，$`F_y^{\mathrm{ss}}\approx d\,C_y(F_z)\,\sigma_y`$。在 $`P=0`$ 的分支上，两个斜率还要乘以 $`\lvert R\rvert`$。给定载荷下，零点斜率与路面摩擦系数无关。

### 6.4 拖距

接地半长按接地面积 $`F_z/p`$ 摊在名义宽度上估计，拖距取刷子模型的形式，自变量是横向理论滑移：

```math
a=\frac{F_z}{2\,p\,w},
\qquad
x=\frac{\lvert\sigma_y\rvert}{\sigma_s},
\qquad
t=
\begin{cases}
\dfrac{a}{3}\,\dfrac{(1-x)^{3}}{1-x+x^{2}/3}, & x<1,
\\[2mm] 0, & x\ge1.
\end{cases}
```

零滑移时 $`t=a/3`$。拖距不随路面摩擦变化。

## 7. 横向松弛

横向力不直接取稳态值。每个轮胎有一个内变量 $`F_y`$，以松弛长度 $`\ell`$ 跟随稳态横向力：

```math
\dot F_y=\frac{\lvert v_x\rvert}{\ell}\left(F_y^{\mathrm{ss}}-F_y\right).
```

稳态横向力不变时，车轮每前进一个松弛长度，$`F_y`$ 与它之差缩小到 $`1/e`$；时间常数 $`\ell/\lvert v_x\rvert`$ 随车速变化，松弛长度不随载荷变化。纵向力没有状态，直接取 $`F_x^{\mathrm{ss}}`$。

$`F_y`$ 以 N 计，沿 $`\mathbf e_y`$ 为正，是[坐标与记号约定](../CONVENTIONS_AND_NOTATION.md)第 5.1 节 $`z`$ 的分量，初值是给定的初始量。

## 8. 轮心扳手

模型用等效作用点计算轮胎合力对轮心的力矩。从轮心指向该点的向量为

```math
\mathbf r_c=\left(r_e\tan\gamma+\frac{F_y^{\mathrm{ss}}}{c_y}\right)\mathbf e_y-r_e\,\mathbf n.
```

等效作用点相对轮心沿 $`-\mathbf n`$ 偏移一个有效滚动半径 $`r_e`$。它到路面的有符号距离为 $`h-r_e=(k_r-1)\delta`$，沿 $`\mathbf n`$ 为正。沿 $`\mathbf e_y`$ 的偏移由外倾和胎体变形共同决定。$`c_y=0`$ 时不计胎体横移，括号内只保留外倾项。

将稳态纵向力、松弛后的横向力与法向力相加，得到作用于该点的合力

```math
\mathbf F=F_x^{\mathrm{ss}}\,\mathbf e_x+F_y\,\mathbf e_y+F_z\,\mathbf n.
```

关于轮心的力矩是该力的力臂矩，加上回正力矩与滚动阻力矩两个纯力偶：

```math
\mathbf M_c=\mathbf r_c\times\mathbf F-d\,t\,F_y\,\mathbf n-d\,f_r\,r_e\,F_z\,\mathbf e_y.
```

回正力矩绕路面法向，由拖距与松弛后的横向力给出；滚动阻力矩绕 $`\mathbf e_y`$，符号由行进方向决定，与自转方向无关。扳手 $`(\mathbf M_c;\mathbf F)`$ 以轮心为作用点、在世界系表达，作用于车轮刚体。

## 9. 计算实现

一次求值对每个轮胎依次进行：

1. 由车轮刚体的位姿与空间速度取 $`\mathbf p_c`$、$`\mathbf v_c`$、$`\boldsymbol\omega`$ 与 $`\mathbf a`$，形成接触轴系与外倾角（第 3 节）。
2. 求 $`\delta`$、$`\dot\delta`$、$`F_z`$ 与 $`r_e`$（第 4 节）。
3. 求 $`\Omega`$、$`v_x`$、$`v_y`$ 与滑移（第 5 节）。
4. 求封顶后的刚度、等效滑移、稳态力与拖距（第 6 节）。
5. 由当前状态 $`F_y`$ 求 $`\dot F_y`$（第 7 节）。
6. 合成轮心扳手（第 8 节）。

每个轮胎写出一条体扳手和一个状态导数。各轮胎的求值互不依赖，只读取多体状态与自己的状态分量。

## 10. 数学性质与适用条件

- **路面。** 路面是水平面，没有起伏；每个轮胎的两个摩擦系数是正的常数，不随位置与速度变化。
- **法向力、行进与滚动。** 模型要求 $`F_z>0`$、$`v_x\ne0`$ 且 $`1+\kappa\ne0`$。$`F_z`$ 是弹簧力与阻尼力之和，它为正不是几何接触的判据：$`\delta<0`$ 时阻尼项仍可使它为正；模型没有离地与重新接触的切换。零速时 $`\kappa`$ 与 $`\tan\alpha`$ 没有定义，锁轮时 $`\Omega r_e=0`$、理论滑移没有定义。这些条件随状态而变，须在每次求值时成立。
- **光滑性。** 基础曲线在 $`y=1`$ 处值与一阶导连续；拖距在 $`x=1`$ 处以三次零点到达零。$`d=\mathop{\mathrm{sgn}}(v_x)`$ 只在被排除的零速处改变。
- **摩擦因子。** 第 6.1 节的最后一种情形里，$`P>0`$ 即 $`f`$ 严格介于 $`R`$ 与 $`1`$ 之间，摩擦因子没有极点，由 $`1`$ 单调变到 $`R`$；$`P<0`$ 时它在 $`y=-P`$ 处有极点，这样的参数不描述一条可用的力—滑移曲线。这个条件只取决于参数，与参数中的横向滑移刚度、松弛长度、充气压力为正一样，在给定参数时即可判定。
- **载荷相似。** 滑移刚度随法向力线性变化，须保持 $`C_y(F_z)>0`$。松弛长度与拖距的滑动滑移不随载荷变化。
- **外倾。** 外倾只使等效作用点横移，不产生附加侧向力，也不修正压缩量。
- **松弛。** 只有横向力带状态。回正力矩用松弛后的横向力，拖距与胎体横移用当前滑移下的稳态量。
- **行进方向。** 倒行时稳态力、回正力矩与滚动阻力矩经 $`d`$ 换号，松弛速率取 $`\lvert v_x\rvert`$。

## 11. 源码映射

| 理论对象 | 主要实现 |
|---|---|
| 轮胎参数 | `Fe253Parameters`，见 [`fe253.h`](../../../libs/tyre_road_contact/include/orvd/tyre_road_contact/fe253.h) |
| 接触轴系、外倾、法向力、滑移、松弛速率与轮心扳手 | `CalcFe253Contact`，见 [`fe253.cc`](../../../libs/tyre_road_contact/src/fe253.cc) |
| 刚度封顶、等效滑移与稳态力 | `CalcFe253Steady`，见 [`fe253.cc`](../../../libs/tyre_road_contact/src/fe253.cc) |
| 参考曲线与拖距 | `ReferenceForce`、`PneumaticTrail`，见 [`fe253.cc`](../../../libs/tyre_road_contact/src/fe253.cc) |
| 轮胎与车轮刚体、路面摩擦的绑定 | `TyreRoadContactDefinition`，见 [`tyre_road_contact_definition.h`](../../../libs/forces/include/orvd/forces/tyre_road_contact_definition.h) |
| 水平路面、逐轮胎的体扳手与状态导数 | `TyreRoadContactForcePlan::CalcAppliedForces`，见 [`tyre_road_contact_force_plan.cc`](../../../libs/forces/src/tyre_road_contact_force_plan.cc) |
| 横向力在连续状态中的位置 | `SystemInstance::tyre_lateral_force_state_range`，见 [`system_instance.h`](../../../libs/system_assembly/include/orvd/system_assembly/system_instance.h) |
| 扳手与状态导数并入完整右端 | `CompiledSystemPlan::CalcStateTimeDerivatives`，见 [`compiled_system_plan.cc`](../../../libs/system_assembly/src/compiled_system_plan.cc) |
