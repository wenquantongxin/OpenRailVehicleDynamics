[English](WHEEL_RAIL_POSE_REDUCTION.en.md)

# 轮轨位姿归约与不平顺输入

本篇说明 ORVD 如何把钢轨截面放置到空间，并把不自旋轮型面相对该截面的三维位姿归约为接触几何使用的四个位姿标量：位姿滚转、位姿摇头、横向偏移与竖向抬升；同时说明横向、竖向、轨距与侧滚不平顺如何进入钢轨截面的放置。不自旋轮型面由型面载体携带：刚性轮对路径中载体就是轮对，独立旋转轮路径中则是车轴体。理论模型由 [wheel_rail_pose.cc](../../../libs/wheel_rail_contact/src/wheel_rail_pose.cc)、[roll_yaw_pitch.cc](../../../libs/wheel_rail_contact/src/roll_yaw_pitch.cc)、[track_irregularity_field.cc](../../../libs/wheel_rail_contact/src/track_irregularity_field.cc) 与 [rail_gauge_datum.cc](../../../libs/wheel_rail_contact/src/rail_gauge_datum.cc) 实现，截面站位的确定位于 [wheel_rail_contact_force_plan.cc](../../../libs/forces/src/wheel_rail_contact_force_plan.cc)。

## 1. 范围

归约分两步。第一步在一个站位上放置钢轨截面，得到钢轨型面系在轨型系中的原点与姿态；不平顺在这一步进入：横向、竖向与轨距三个分量各以其值和对站位的一阶导数进入，侧滚分量只以其角度值进入，它对站位的导数不参与计算。截面站位的初值另用到共享载体站位处横向与轨距分量的导数（第 3.7 节）。第二步把标称滚动圆圆心与车轴方向表达到钢轨型面系中，由它们读出四个位姿标量。两步都只用位置与姿态，不读任何速度。

输出只描述轮型面相对该钢轨截面的位姿。轮轨材料点的相对速度、接触坐标系与力的传递由后续各篇处理。不平顺的谱与随机实现见[轨道不平顺谱及其空间随机实现](../track_irregularity_spectra/TRACK_IRREGULARITY_SPECTRA.md)，四个位姿标量的几何消费见[接触几何](CONTACT_GEOMETRY.md)，接触坐标系与蠕滑率见[蠕滑率与接触坐标系](CREEPAGE_AND_CONTACT_FRAME.md)，力组装层的运动学见[轮轨接触力计划的运动学装配](CONTACT_FORCE_PLAN_KINEMATICS.md)。

## 2. 记号

坐标与正号沿用[坐标与记号约定](../CONVENTIONS_AND_NOTATION.md)。轨型系记为 $`T`$，其 $`x`$ 轴沿线路前进方向、$`y`$ 轴向右、$`z`$ 轴向下；$`\mathbf e_1=\mathbf e_x`$、$`\mathbf e_2=\mathbf e_y`$、$`\mathbf e_3=\mathbf e_z`$ 是沿这三根轴的单位基向量。本篇的 $`T`$ 取共享载体站位 $`s_c`$ 处的轨型系；其他站位的轨型系写作 $`T(s)`$。

四个位姿标量沿用共享约定「轮轨位姿标量」一节的记号 $`\varphi,\beta,d_y,d_z^{\uparrow}`$，本篇不另立字母。

| 记号 | 含义 | 实现量 |
|---|---|---|
| $`W`$ | 不自旋轮型面系，姿态为 $`R_{TW}`$ | `WheelProfileRigidMotion::rotation_track_from_profile` |
| $`\phi_w,\psi_w`$ | 载体型面姿态的 X-Z-Y 滚转与摇头 | 载体的 `roll_radians`、`yaw_radians` |
| $`\mathbf o_B`$，$`y_B`$ | 型面载体原点在 $`T`$ 中的坐标及其横向分量 | `body_origin_in_track_meters` |
| $`\sigma`$ | 沿车轴带符号的轮型面横向基准 | `wheel_lateral_datum_meters` |
| $`\mathbf a`$ | 车轴方向单位向量 | $`R_{TW}`$ 的第二列 |
| $`\mathbf o_W`$ | 轮型面基准：车轴上的标称滚动圆圆心 | `WheelProfileRigidMotion::origin_track_meters` |
| $`r_0`$ | 标称滚动半径 | `nominal_rolling_radius_meters` |
| $`y_\epsilon,z_\epsilon,g_\epsilon,\phi_\epsilon`$ | 横向、竖向、轨距与侧滚不平顺 | `TrackIrregularityField` 的四个通道 |
| $`\varsigma`$ | 侧号，右侧 $`+1`$、左侧 $`-1`$ | `WheelSide` 的数学编码 |
| $`Y_\epsilon'`$ | 该侧钢轨的方向斜率 | `RailAlignmentSlope` |
| $`y_r,\phi_r`$ | 钢轨型面原点的名义横向基准与轨底坡滚转 | `rail_lateral_datum_meters`、`rail_roll_radians` |
| $`z_r`$ | 该轮轨接口的名义钢轨竖向偏移 | 逐接口给入的 `rail_vertical_datum_meters` |
| $`T_\ell`$ | 钢轨型面系，原点 $`\mathbf o_c`$，姿态 $`R_{TT_\ell}`$ | `RailProfileFrame` |
| $`\mathbf c,\mathbf a'`$ | $`T_\ell`$ 中的滚动圆圆心坐标与车轴方向 | `center_in_rail_meters`、`axle_in_rail` |
| $`\varphi,\beta`$ | 位姿滚转与位姿摇头（即冲角） | `ContactPoseScalars::roll_radians`、`yaw_radians` |
| $`d_y,d_z^{\uparrow}`$ | 编码后的横向偏移与向上为正的竖向抬升 | `ContactPoseScalars::lateral_offset_meters`、`vertical_raise_meters` |
| $`s_c,s_e`$ | 共享载体站位与该侧钢轨截面站位 | `track_station_meters`、`effective_station_meters` |
| $`\kappa`$ | 本篇指线路在 $`s_c`$ 处的平面曲率 | `curvature_radians_per_meter` |

轨距不平顺 $`g_\epsilon`$ 以变窄为正，侧滚不平顺 $`\phi_\epsilon`$ 绕 $`+x_T`$ 为正。

## 3. 模型

### 3.1 两套坐标系

归约使用两套坐标系：

1. 轨型系 $`T`$ 承载型面载体的放置与全部运动学量，随共享载体站位 $`s_c`$ 沿线路移动。
2. 钢轨型面系 $`T_\ell`$ 是放置到空间的钢轨横截面自身的轴系：$`y`$–$`z`$ 平面就是接触几何比较两条型面曲线的横截面，$`x`$ 轴是该处钢轨的纵向。

$`T_\ell`$ 的姿态由线路在截面站位的姿态、该侧钢轨的方向斜率与高低斜率、侧滚不平顺与轨底坡依次合成；方向斜率含横向与轨距两个分量的导数（第 3.2 节）。位姿标量、接触坐标系与钢轨材料参考点都以这一个坐标系为准，不另设只含轨底坡的横截面轴系。

### 3.2 不平顺场与各侧钢轨的量

四个不平顺分量分别由自然三次样条 $`\eta_y(s)`$、$`\eta_z(s)`$、$`\eta_g(s)`$、$`\eta_\phi(s)`$ 表示，各分量可以有不同节点和定义域；轨距与侧滚分量可以缺省，缺省的分量恒为零。记通道定义域为闭区间 $`I_q=[s_0^q,s_n^q]`$，线路自身的定义区间为 $`I_T`$。对任一通道 $`q\in\{y,z,g,\phi\}`$，实际进入接触组装的场为

```math
q_\epsilon(s)=
\begin{cases}
\eta_q(s), & s\in I_q\cap I_T,
\\ 0, & \text{otherwise},
\end{cases}
\qquad
q_\epsilon'(s)=
\begin{cases}
\eta_q'(s), & s\in I_q\cap I_T,
\\ 0, & \text{otherwise}.
\end{cases}
```

不平顺包装层先在 $`I_q`$ 外给出零值、零斜率，接触组装再在 $`I_T`$ 外把整个场视为不存在；这不同于底层自然样条的端值平延。属于两个闭区间的边界节点仍取样条节点值与单侧内部斜率；若在任一激活边界上的位移非零，拼接后的场在那里不连续。四个导数中，位姿归约用到 $`y_\epsilon'`$、$`z_\epsilon'`$ 与 $`g_\epsilon'`$，不用 $`\phi_\epsilon'`$。

轨距不平顺由两根钢轨各承担一半。该侧钢轨的横向位移与方向斜率为

```math
Y_\epsilon=y_\epsilon-\varsigma\frac{g_\epsilon}{2},
\qquad
Y_\epsilon'=y_\epsilon'-\varsigma\frac{g_\epsilon'}{2}.
```

### 3.3 钢轨截面的放置

在站位 $`s`$ 上，不平顺给出截面的位移与姿态：

```math
\mathbf u(s)=\begin{bmatrix}0\\Y_\epsilon(s)\\z_\epsilon(s)\end{bmatrix},
\qquad
Q(s)=R_z(\widehat\psi_\epsilon)\,R_y(\widehat\theta_\epsilon)\,R_x(\phi_\epsilon(s)),
```

```math
\widehat\psi_\epsilon=\arctan Y_\epsilon'(s),
\qquad
\widehat\theta_\epsilon=-\arctan z_\epsilon'(s).
```

$`z_T`$ 向下，因此正的 $`dz/ds`$ 表示轨面沿站位下降，对应绕 $`+y_T`$ 的负俯仰。两个斜率角直接取自空间斜率，与行进速度无关。

钢轨型面原点的名义位置在 $`T(s)`$ 的横截面内为 $`(0,y_r,z_r)`$，名义轨底坡为绕纵轴的 $`\phi_r`$。不平顺先放置截面，轨底坡再使型面绕自身基准转动：

```math
\mathbf o_c^{(s)}=\mathbf u(s)+Q(s)\begin{bmatrix}0\\y_r\\z_r\end{bmatrix},
\qquad
R_{T(s)T_\ell}=Q(s)\,R_x(\phi_r).
```

名义基准随 $`Q`$ 一起转动：侧滚不平顺使两根钢轨的型面原点绕线路中心线升降，方向与高低斜率使它们随截面一同偏转。轨距不平顺既平移截面，又转动截面：它的值给出该侧钢轨的横移 $`-\varsigma g_\epsilon/2`$，变窄时两根钢轨各向线路中心移动 $`g_\epsilon/2`$；它沿站位的变化率经 $`Y_\epsilon'`$ 进入方向角 $`\widehat\psi_\epsilon`$，两侧符号相反。横向不平顺为零而轨距沿线变化时，$`\widehat\psi_\epsilon=-\varsigma\arctan(g_\epsilon'/2)`$，两根钢轨的方向角大小相等、符号相反。没有不平顺场，或站位在线路定义区间之外时，$`\mathbf u=\mathbf 0`$、$`Q=I`$。

令 $`C(s)`$ 与 $`R_{IT(s)}`$ 为站位 $`s`$ 处轨型系的原点与到惯性系的姿态。把上式换到本篇的 $`T=T(s_c)`$：

```math
\Lambda(s)=R_{IT(s_c)}^{\mathsf T}R_{IT(s)},
```

```math
\mathbf o_c=R_{IT(s_c)}^{\mathsf T}\bigl(C(s)-C(s_c)\bigr)+\Lambda(s)\,\mathbf o_c^{(s)},
\qquad
R_{TT_\ell}=\Lambda(s)\,Q(s)\,R_x(\phi_r).
```

$`\Lambda`$ 换算两处站位的轨型系，其中含线路的平面转向、坡度与超高在两站位之间的变化。

### 3.4 轮型面系与车轴

型面载体给出的型面姿态相对 $`T`$ 作 X-Z-Y 分解（第 3.8 节），取其滚转 $`\phi_w`$ 与摇头 $`\psi_w`$，舍去第三个角。轮型面系的姿态只由这两个角构成：

```math
R_{TW}=R_x(\phi_w)\,R_z(\psi_w).
```

回转体型面的几何不随绕车轴的转动改变，因此姿态里不含俯仰；刚性轮对的自转全部落在被舍去的这个角里。车轴沿 $`W`$ 的横向轴：

```math
\mathbf a=R_{TW}\mathbf e_2=
\begin{bmatrix}
-\sin\psi_w
\\ \cos\phi_w\cos\psi_w
\\ \sin\phi_w\cos\psi_w
\end{bmatrix}.
```

轮型面基准从载体原点沿车轴伸出 $`\sigma`$：

```math
\mathbf o_W=\mathbf o_B+\sigma\,\mathbf a.
```

$`\mathbf o_W`$ 在车轴上，是该侧标称滚动圆的圆心。$`\sigma`$ 按左右侧取相反符号。

### 3.5 位姿标量

把滚动圆圆心与车轴方向表达到钢轨型面系中：

```math
\mathbf c=R_{TT_\ell}^{\mathsf T}\,(\mathbf o_W-\mathbf o_c),
\qquad
\mathbf a'=R_{TT_\ell}^{\mathsf T}\,\mathbf a.
```

位姿滚转是车轴在钢轨横截面内的倾角，位姿摇头是车轴偏离横截面的角：

```math
\varphi=\mathop{\mathrm{atan2}}(a'_z,\,a'_y),
\qquad
\beta=\mathop{\mathrm{atan2}}\!\left(-a'_x,\ \sqrt{a_y'^2+a_z'^2}\right).
```

$`\mathbf a'`$ 是相对姿态 $`R=R_{TT_\ell}^{\mathsf T}R_{TW}`$ 的第二列。第 3.8 节的 X-Z-Y 分解由 $`R_{32}`$、$`R_{22}`$ 给出滚转，由 $`-R_{12}`$ 与 $`\sqrt{R_{11}^2+R_{13}^2}`$ 给出摇头；$`R`$ 的第一行与第二列都是含 $`R_{12}`$ 的单位向量，故 $`R_{11}^2+R_{13}^2=R_{22}^2+R_{32}^2`$。$`\varphi`$ 与 $`\beta`$ 因此就是这个相对姿态的 X-Z-Y 滚转与摇头。

两个偏移由圆心的横、竖坐标按位姿滚转编码：

```math
d_y=\cos\varphi\,c_y+\sin\varphi\,c_z,
\qquad
d_z^{\uparrow}=\sin\varphi\,c_y-\cos\varphi\,c_z-r_0 .
```

横截面内垂直于车轴投影并指向下方的单位方向是 $`(-\sin\varphi,\cos\varphi)`$。圆心沿这一方向下移 $`r_0`$ 所得的点在标称滚动圆上，本篇与接触几何篇称之为标称滚动圆的最低点。它的纵向坐标仍是 $`c_x`$：它位于过圆心、平行于钢轨横截面的平面内。采用型面坐标约定并完成站位的迭代时（第 3.7 节），这个平面才在容差以内与钢轨型面原点所在的横截面重合；轨道站位约定没有这一保证。位姿摇头与位姿滚转同时非零时，最低点与滚动圆上竖坐标最大的点相差二阶小量。其横、竖坐标为

```math
t_y=c_y-r_0\sin\varphi,
\qquad
t_z=c_z+r_0\cos\varphi .
```

上面的编码正是

```math
\begin{bmatrix}d_y\\d_z^{\uparrow}\end{bmatrix}
=
\begin{bmatrix}
\cos\varphi & \sin\varphi
\\ \sin\varphi & -\cos\varphi
\end{bmatrix}
\begin{bmatrix}t_y\\t_z\end{bmatrix}.
```

编码矩阵的行列式为 $`-1`$ 且自乘为单位阵，所以接触几何用同一表达式解码回 $`(t_y,t_z)`$。$`d_z^{\uparrow}`$ 向上为正：$`\varphi=0`$ 时它是滚动圆最低点高出钢轨型面原点的量。圆心的纵向坐标 $`c_x`$ 不进入位姿标量；截面站位的选取决定它的大小，见第 3.7 节。

### 3.6 固定几何量

固定量不是系统状态，而是每一侧轮轨对的几何定义。轨距 $`G`$ 在两轨的轨距面之间度量，轨距面取在轨顶以下规定深度 $`d_g`$ 以内。右轨的型面先按铺设轨底坡转过 $`-\phi_c`$，再在转过的型面上取轨顶以下不超过 $`d_g`$ 的部分，其中最靠线路中心的一点定出轨距面；它相对型面原点的偏距记为 $`\delta`$，构造见[型面点列与插值](PROFILES_AND_INTERPOLANTS.md)第 3.6 节。左轨是右轨的精确镜像，于是

```math
y_r^{\mathrm R}=\frac{G}{2}+\delta,
\qquad
y_r^{\mathrm L}=-\left(\frac{G}{2}+\delta\right),
\qquad
\phi_r^{\mathrm R}=-\phi_c,
\qquad
\phi_r^{\mathrm L}=+\phi_c.
```

$`z_r`$ 是钢轨型面原点沿 $`+z`$ 的名义竖向偏移：正值把钢轨型面下移，负值上移。它不是全车共用的一个常量，而是每个轮轨接口各有一值，默认为零，可由给定的目标轮载标定；标定见[轮轨接触力计划的运动学装配](CONTACT_FORCE_PLAN_KINEMATICS.md)第 8 节。一次求值之内它是常量，改变它就改变该接口在每一时刻的轮轨相对位姿。$`r_0`$ 与接触几何中的标称半径保持同一物理含义。

### 3.7 截面站位

每一侧的钢轨截面取在它自己的站位 $`s_e`$ 上。初值由共享载体站位、载体摇头与线路平面曲率 $`\kappa`$ 确定。先以载体站位处该侧的方向斜率修正摇头：

```math
\psi_e=\psi_w-\arctan Y_\epsilon'(s_c),
```

再把轮型面基准沿车轴的纵向伸出量换算为中心线站位：

```math
s_e^{(0)}=s_c+
\frac{-\sigma\sin\psi_e}
     {1-\kappa\left(y_B+\sigma\cos\psi_e\right)}.
```

纵向原点有两种约定。轨道站位约定直接取 $`s_e=s_e^{(0)}`$。型面坐标约定要求轮型面基准与钢轨型面原点落在同一个横截面内，即第 3.5 节的 $`c_x=0`$：截面的姿态含该处的线路方向、坡度、超高与不平顺斜率，因此每换一个站位都重新放置截面、重新计算 $`c_x`$，并以割线迭代

```math
s^{(k+1)}=s^{(k)}+\frac{c_x(s^{(k)})}{\lambda_k},
\qquad
\lambda_{k+1}=\frac{c_x(s^{(k)})-c_x(s^{(k+1)})}{s^{(k+1)}-s^{(k)}},
```

求出满足 $`|c_x|\le10^{-10}\ \mathrm m`$ 的站位，初始比例 $`\lambda_0`$ 取上式的分母 $`1-\kappa(y_B+\sigma\cos\psi_e)`$。容差是长度量，远小于型面坐标的有效分辨率；初值已满足时不作迭代。至多修正 8 次；仍不满足、试探站位非有限，或修正量不再改变站位时，求值以错误终止并指出接口名称。

$`s_c`$ 与各次试探站位的线路区间判定彼此独立：任一站位落在 $`I_T`$ 外时，该处的不平顺按第 3.2 节为零，即使不平顺样条本身在那里仍有定义。

### 3.8 X-Z-Y 姿态与速率

对 $`R=R_x(\phi)R_z(\psi)R_y(\theta)`$，以下矩阵元下标按数学惯例从 1 起算，实现采用

```math
\phi=\mathop{\mathrm{atan2}}(R_{32},R_{22}),
```

```math
\psi=\mathop{\mathrm{atan2}}\!\left(-R_{12},
\sqrt{R_{11}^2+R_{13}^2}\right),
\qquad
\theta=\mathop{\mathrm{atan2}}(R_{13},R_{11}).
```

记 $`\boldsymbol\omega`$ 为动系相对参考系的角速度，在参考系中表达。角速度的正向关系为

```math
\boldsymbol\omega
=\dot\phi\,\mathbf e_x
+\dot\psi\,R_x(\phi)\mathbf e_z
+\dot\theta\,R_x(\phi)R_z(\psi)\mathbf e_y.
```

令 $`\tau=\omega_y\cos\phi+\omega_z\sin\phi`$，逆映射是

```math
\dot\psi=-\omega_y\sin\phi+\omega_z\cos\phi,
\qquad
\dot\theta=\frac{\tau}{\cos\psi},
\qquad
\dot\phi=\omega_x+\tau\tan\psi.
```

位姿归约只用这一分解的滚转与摇头；速率映射供力组装层形成载体的俯仰速率。

## 4. 算法结构

每个轮轨接口的归约顺序是：

1. 由载体型面姿态取 $`\phi_w,\psi_w`$；在共享站位取该侧方向斜率，求站位初值 $`s_e^{(0)}`$。
2. 形成 $`R_{TW}`$、车轴 $`\mathbf a`$ 与轮型面基准 $`\mathbf o_W`$。
3. 在该站位放置钢轨截面，得到 $`\mathbf o_c`$、$`R_{TT_\ell}`$ 与圆心坐标 $`\mathbf c`$；型面坐标约定下迭代站位直至 $`c_x`$ 满足容差。
4. `BuildContactPoseScalars` 由 $`\mathbf c`$、$`\mathbf a'`$ 与 $`r_0`$ 给出四个位姿标量。

`BuildContactPoseScalars` 本身只含常数次三角函数与一个二阶线性变换。放置一个截面需要一次线路求值，横向、竖向与轨距通道的值与斜率各一次样条求值，以及侧滚通道的值一次样条求值。X-Z-Y 姿态与速率解析都是常数次运算。

## 5. 非光滑性与理论适用条件

- 无不平顺且坡度与超高不变的直线上，$`R_{TT_\ell}=R_x(\phi_r)`$；在 $`\cos\psi_w>0`$ 时 $`\varphi=\phi_w-\phi_r`$、$`\beta=\psi_w`$。
- 位姿摇头的值域是 $`[-\pi/2,\pi/2]`$：车轴与其反向给出相反的 $`\beta`$ 与相差 $`\pi`$ 的 $`\varphi`$，模型假定车轴大致沿钢轨横向。$`\mathbf a'`$ 的横、竖分量同时为零时 $`\varphi`$ 没有定义。
- 不平顺在支撑交集 $`I_q\cap I_T`$ 的边界由零函数切换到样条；非零端值或端点斜率会使截面的位置或姿态跳变。
- X-Z-Y 解析在 $`\cos\psi=0`$ 处奇异，角速率逆映射同样含这一奇异性。
- 站位初值要求 $`1-\kappa(y_B+\sigma\cos\psi_e)\ne0`$；该分母的绝对值低于 $`10^{-12}`$ 时求值以错误终止。分母趋近零时，横向偏置到中心线站位的局部映射发生几何奇异。
- 型面坐标约定下的割线迭代假定 $`c_x`$ 在初值附近对站位单调；线路或不平顺在截面附近剧烈变化时可能达不到容差而以错误终止。
- 钢轨在本模型中是线路携带的几何构造，没有独立惯量或材料点速度。不平顺改变钢轨截面的位置与姿态，但不生成轨侧材料速度。
- 截面的方向与高低角由空间斜率直接形成，静止、前进与倒行使用同一个钢轨姿态。

## 6. 实现映射

| 理论对象 | 主要实现 |
|---|---|
| 钢轨截面在给定站位的放置、该侧方向斜率 | `PlaceRailSectionAtStation`、`RailAlignmentSlope`，见 [wheel_rail_pose.cc](../../../libs/wheel_rail_contact/src/wheel_rail_pose.cc) |
| 四个位姿标量 | `BuildContactPoseScalars`，见同一文件 |
| X-Z-Y 姿态解析与速率映射 | `ResolveRollYawPitch` 与 `ResolveRollYawPitchRates`，见 [roll_yaw_pitch.cc](../../../libs/wheel_rail_contact/src/roll_yaw_pitch.cc) |
| 四分量不平顺场 | `TrackIrregularityField`，见 [track_irregularity_field.cc](../../../libs/wheel_rail_contact/src/track_irregularity_field.cc)；线路区间外的置零见 [track_irregularity_on_line.h](../../../libs/forces/include/orvd/forces/track_irregularity_on_line.h) |
| 轨距面与左右轨基准 | `ComputeRailGaugeDatum`，见 [rail_gauge_datum.cc](../../../libs/wheel_rail_contact/src/rail_gauge_datum.cc) |
| 每侧的固定几何量 | `MakePoseConstants`，见 [wheel_rail_contact_personality_assembly.cc](../../../libs/configuration/src/wheel_rail_contact_personality_assembly.cc)；`WheelRailPoseConstants`，见 [wheel_rail_pose.h](../../../libs/wheel_rail_contact/include/orvd/wheel_rail_contact/wheel_rail_pose.h) |
| 截面站位、轮型面基准与位姿输入的形成 | `WheelRailContactForcePlan::PrepareInterface`，见 [wheel_rail_contact_force_plan.cc](../../../libs/forces/src/wheel_rail_contact_force_plan.cc) |
| 四标量的下游解码 | `ContactGeometrySolver::Solve`，见 [contact_geometry.cc](../../../libs/wheel_rail_contact/src/contact_geometry.cc) |
