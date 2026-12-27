[English](CREEPAGE_AND_CONTACT_FRAME.en.md)

# 蠕滑率与接触坐标系

本篇说明 ORVD 如何把接触处的相对运动写入接触坐标系，并形成纵向蠕滑率、横向蠕滑率、自旋蠕滑率与法向接近速度。理论定义与实现分别落在 [`contact_creepage.h`](../../../libs/wheel_rail_contact/include/orvd/wheel_rail_contact/contact_creepage.h) 和 [`contact_creepage.cc`](../../../libs/wheel_rail_contact/src/contact_creepage.cc)。

## 1. 范围与记号

接触几何给出钢轨材料参考点、局部滚动半径与轨面自身坡角，位姿归约给出钢轨型面系；本篇从这些量出发定义运动学量。法向力见[法向接触力](NORMAL_CONTACT_FORCE.md)，Kalker 系数与切向力分别见 [Kalker 线性蠕滑系数](KALKER_COEFFICIENTS.md)和 [FASTSIM 切向接触](TANGENTIAL_CONTACT_FASTSIM.md)，最终的力与扳手组装见[接触模型组装与成对扳手](CONTACT_MODEL_ASSEMBLY_AND_WRENCH.md)。

除非另有说明，向量都在轨型系 `T` 中表达。使用以下记号：

| 记号 | 含义 |
|---|---|
| $`R_{TT_\ell}`$ | 钢轨型面系 $`T_\ell`$ 到轨型系 `T` 的旋转，见[轮轨位姿归约与不平顺输入](WHEEL_RAIL_POSE_REDUCTION.md)第 3.3 节 |
| $`R_{TC}`$ | 接触坐标系 `C` 到轨型系 `T` 的旋转 |
| $`\alpha_r`$ | 斑形心处轨面在钢轨型面系内的自身坡角 |
| $`\phi_r`$ | 该侧钢轨按侧带符号的轨底坡滚转 |
| $`\mathbf n_T`$ | 在 `T` 中表达的接触法向 |
| $`\mathbf v_T`$、$`\boldsymbol\omega_T`$ | 接触处轮相对轨的平动速度与角速度 |
| $`s_c`$、$`\dot s_c`$ | 载体原点在中心线上的投影站位及其变化率，站位按中心线水平投影的弧长计 |
| $`\Omega`$ | 蠕滑参考转速，前进滚动时为负 |
| $`r`$ | 斑形心处的局部滚动半径 |
| $`v_{\mathrm{rim}}`$ | 由 $`\Omega`$ 和局部滚动半径确定的带符号轮周速度 |
| $`V_0`$、$`V`$ | 托底前、托底后的蠕滑参考速度 |
| $`\xi_x`$、$`\xi_y`$、$`\xi_{sp}`$ | 纵向、横向与自旋蠕滑率 |
| $`v_n`$ | 法向接近速度；接近为正 |

## 2. 接触坐标系与相对运动

### 2.1 由钢轨型面系与轨面自身坡角构造接触坐标系

`MakeContactFrame` 在钢轨型面系上再绕其纵轴转过轨面自身坡角：

```math
R_{TC}=R_{TT_\ell}\,R_x(\alpha_r),
\qquad
R_x(\alpha_r)=
\begin{bmatrix}
1&0&0
\\ 0&\cos\alpha_r&-\sin\alpha_r
\\ 0&\sin\alpha_r&\cos\alpha_r
\end{bmatrix}.
```

记 $`R_{TT_\ell}`$ 的三列为 $`\mathbf e_x^\ell,\mathbf e_y^\ell,\mathbf e_z^\ell`$，接触坐标系的三根轴为

```math
\mathbf e_x^C=\mathbf e_x^\ell,
\qquad
\mathbf e_y^C=\cos\alpha_r\,\mathbf e_y^\ell+\sin\alpha_r\,\mathbf e_z^\ell,
\qquad
\mathbf n_T=\cos\alpha_r\,\mathbf e_z^\ell-\sin\alpha_r\,\mathbf e_y^\ell .
```

接触坐标系的纵轴是钢轨自身的纵向，法向是放置到空间的轨面在斑形心处的法向。钢轨型面系已含线路在截面站位的姿态、方向与高低不平顺的斜率、侧滚不平顺与轨底坡，因此接触坐标系是一个三维姿态：有方向或高低斜率时，它的纵轴不与轨型系纵轴重合，法向也带有纵向分量。无不平顺且坡度与超高不变的直线上 $`R_{TT_\ell}=R_x(\phi_r)`$，接触坐标系退化为绕轨型系纵轴转过 $`\phi_r+\alpha_r`$ 的纯滚转。

实现采用 `ContactPatch::rail_profile_slope_angle_radians`。同一斑上另外两个角不进入接触坐标系：`rail_slope_angle_radians` 在 $`\alpha_r`$ 上叠加接触几何自带的名义轨底坡，只作报告；`common_normal_angle_radians` 描述轨面法向相对轮型面轴系的倾角。

逐斑报告的接触坐标系角是法向在轨型系横截面内的倾角：

```math
\alpha_C=\mathop{\mathrm{atan2}}(-n_{T,y},\,n_{T,z}).
```

同样条件的直线上它等于 $`\phi_r+\alpha_r`$，接触坐标系的纵轴与轨型系纵轴重合，法向为 $`\mathbf n_T=[0,\,-\sin\alpha_C,\,\cos\alpha_C]^{\mathsf T}`$。

相对速度与相对角速度通过旋转的转置写入接触坐标系：

```math
\mathbf v_C=R_{TC}^{\mathsf T}\mathbf v_T,
\qquad
\boldsymbol\omega_C=R_{TC}^{\mathsf T}\boldsymbol\omega_T.
```

### 2.2 钢轨材料参考点处的运动

装配层在钢轨材料参考点 `R` 处形成相对运动。接触几何给出 `R` 在钢轨型面系中的坐标 $`\mathbf r_R=(x_R,Y_R,Z_R)`$；记钢轨型面原点在轨型系中的位置为 $`\mathbf o_c`$，则 `R` 在轨型系中的位置向量为

```math
\mathbf x_R=\mathbf o_c+R_{TT_\ell}\,\mathbf r_R.
```

若轮型面基准的位置与速度为 $`\mathbf o_W`$、$`\mathbf v_o`$，轮体角速度为 $`\boldsymbol\omega`$，则

```math
\mathbf v_T=\mathbf v_o+\boldsymbol\omega\times(\mathbf x_R-\mathbf o_W),
\qquad
\boldsymbol\omega_T=\boldsymbol\omega.
```

这里钢轨是由线路携带的静止几何，不是多体系统中带状态的刚体，因而钢轨材料速度取零。相对材料速度在 `R` 处形成，接触力也在 `R` 处施加；同一个点承担两种职责，见[接触模型组装与成对扳手](CONTACT_MODEL_ASSEMBLY_AND_WRENCH.md)。

## 3. 蠕滑率

### 3.1 参考速度

刚性轮对的蠕滑参考转速 $`\Omega`$ 取轮对相对轨型系的 X-Z-Y 俯仰率。独立旋转车轮取车轮相对载体的转速。回转副正轴沿轮型面系的负 $`y`$ 方向，故关节速率为 $`\dot q_j`$ 时，$`\Omega=-\dot q_j`$，见[轮轨接触力计划的运动学装配](CONTACT_FORCE_PLAN_KINEMATICS.md)第 5 节。载体的俯仰率不计入独立车轮的 $`\Omega`$，其对滑动和自旋的贡献通过第 2.2 节的完整轮体角速度进入蠕滑率的分子。

模型以载体站位速率和轮周速度的算术平均值为未托底参考速度，即

```math
v_{\mathrm{rim}}=-\Omega r,
\qquad
V_0=\frac{1}{2}\left(\dot s_c+v_{\mathrm{rim}}\right).
```

滚动接触理论以两体材料流过接触斑的速度的平均值定义滚动速度，见 Kalker 的 [Rolling Contact Phenomena: Linear Elasticity](https://doi.org/10.1007/978-3-7091-2782-7_1)。在水平直轨上沿纵向滚动，若轮轴保持横向且忽略穿透引起的半径差，$`V_0`$ 就是这一滚动速度。对独立旋转车轮还要求载体无俯仰运动。以前进为例，钢轨材料与车轮材料相对接触斑分别以 $`\dot s_c`$ 和 $`v_{\mathrm{rim}}`$ 向后流过，纯滚动时 $`\dot s_c=v_{\mathrm{rim}}`$。

一般空间运动中，$`V_0`$ 是归一化约定。在纵坡为 $`g`$ 的直线上，沿三维中心线的路径速率为 $`\sqrt{1+g^2}\,\dot s_c`$，参考速度的平动项仍取 $`\dot s_c`$。在超高为零的平面曲线上，距中心线横向偏置 $`y`$ 处的纵向速度尺度还带有因子 $`1-\kappa y`$，其中 $`\kappa`$ 为平面曲率，见[轮轨接触力计划的运动学装配](CONTACT_FORCE_PLAN_KINEMATICS.md)第 4.3 节。实际滑动由 `R` 点的相对运动确定。

为使静止附近的除法有定义，实现以 $`V_{\min}>0`$ 对其作带符号托底：

```math
V=
\begin{cases}
V_0,&|V_0|\ge V_{\min},
\\ \mathop{\mathrm{copysign}}(V_{\min},V_0),&0<|V_0|< V_{\min},
\\ +V_{\min},&V_0=0.
\end{cases}
```

托底保留行进方向，恰为零时取前进方向。切向求解器用 $`V`$ 的符号区分前进与倒行，三个蠕滑率共用的除数为

```math
|V|=\max(|V_0|,V_{\min}).
```

因此各蠕滑率的符号由各自的分子决定。若分子保持不变，$`V_0`$ 过零时相应的蠕滑率也保持不变。

### 3.2 三个蠕滑率的定义

实现使用

```math
\xi_x=\frac{v_{C,x}}{|V|},
\qquad
\xi_y=\frac{v_{C,y}}{|V|},
\qquad
\xi_{sp}=\frac{\omega_{C,z}}{|V|}.
```

$`\xi_x`$ 与 $`\xi_y`$ 无量纲；$`\xi_{sp}`$ 的量纲为 $`\mathrm{m}^{-1}`$。纵向蠕滑率的分子是相对速度在钢轨纵向上的分量，不受 $`\alpha_r`$ 影响。自旋是车轮角速度在接触法向上的投影：

```math
\omega_{C,z}=\mathbf n_T\cdot\boldsymbol\omega_T.
```

在第 2.1 节的直线条件下，$`v_{C,x}=v_{T,x}`$，自旋的分子成为

```math
\omega_{C,z}=-\sin\alpha_C\,\omega_{T,y}+\cos\alpha_C\,\omega_{T,z}.
```

### 3.3 法向接近速度

法向接近速度与接触坐标系中的法向速度分量相同：

```math
v_n=\mathbf n_T\cdot\mathbf v_T=v_{C,z}.
```

钢轨型面系竖轴向下，$`\mathbf n_T`$ 指入钢轨，所以车轮沿法向接近钢轨时 $`v_n>0`$。法向接触律用这一符号定义阻尼项。在第 2.1 节的直线条件下，$`v_n=-\sin\alpha_C\,v_{T,y}+\cos\alpha_C\,v_{T,z}`$。

### 3.4 滚动半径约定

参考速度中的 $`r`$ 是接触几何在斑形心处给出的局部滚动半径 `rolling_radius_meters`：轮面包络上形心横坐标处的点到车轴的距离，其周向角由公法线角估计，即[接触几何](CONTACT_GEOMETRY.md)第 3.6 节的 $`r_c`$。本实现不从 $`r`$ 中减去弹性穿透。

## 4. 数值结构与适用条件

计算顺序为：构造 $`R_{TC}`$ 与 $`\mathbf n_T`$，把相对运动转入接触坐标系，形成 $`V`$，再计算三个蠕滑率；法向接近速度由同一接触坐标系直接投影。这样法向接近速度、蠕滑率与最终力向量使用同一个接触坐标系。

托底使分子有界时的三个蠕滑率保持有界。$`V_0=0`$ 处，带符号的 $`V`$ 从左极限 $`-V_{\min}`$ 跳至 $`+V_{\min}`$，而 $`|V|`$ 在零点邻域恒为 $`V_{\min}`$。分子连续时，蠕滑率在这里连续，行进方向的切换仍可通过 [FASTSIM 的自旋项](TANGENTIAL_CONTACT_FASTSIM.md)影响切向力。在 $`|V_0|=V_{\min}`$ 处，除数连续但导数有折点，蠕滑率也可能出现折点。

## 5. 源码映射

| 理论对象 | 主要实现 |
|---|---|
| 接触坐标系与法向 | `ContactFrame`（结构体定义见 `contact_creepage.h`）与 `MakeContactFrame`，见 [`contact_creepage.cc`](../../../libs/wheel_rail_contact/src/contact_creepage.cc) |
| 相对运动与蠕滑率 | `ContactRelativeMotion`、`Creepages`、`CreepageConfiguration`（结构体定义见 `contact_creepage.h`）与 `ComputeCreepages`，见 [`contact_creepage.cc`](../../../libs/wheel_rail_contact/src/contact_creepage.cc) |
| 法向接近速度 | `ComputeNormalApproachSpeed`，见 [`contact_creepage.cc`](../../../libs/wheel_rail_contact/src/contact_creepage.cc) |
| `R` 点处的刚体速度 | `WheelRailContactModel::Evaluate`，见 [`wheel_rail_contact_model.cc`](../../../libs/wheel_rail_contact/src/wheel_rail_contact_model.cc) |
| $`\alpha_r`$、`R` 与局部半径的几何来源 | `ContactPatch`，见 [`contact_geometry.h`](../../../libs/wheel_rail_contact/include/orvd/wheel_rail_contact/contact_geometry.h) |
