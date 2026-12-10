[English](WHEEL_RAIL_POSE_REDUCTION.en.md)

# 轮轨位姿归约与不平顺输入

本篇说明 ORVD 如何把不自旋轮型面的载体在轨型系中的三维状态归约为接触几何使用的四个位姿标量：配对滚转、配对摇头、横向偏移与竖向抬升；同时说明横向、竖向、轨距与侧滚不平顺如何进入该归约。刚性轮对路径中该载体就是轮对，独立旋转轮路径中则是车轴桥。理论模型由 [wheel_rail_pose.cc](../../../libs/wheel_rail_contact/src/wheel_rail_pose.cc)、[roll_yaw_pitch.cc](../../../libs/wheel_rail_contact/src/roll_yaw_pitch.cc)、[track_irregularity_field.cc](../../../libs/wheel_rail_contact/src/track_irregularity_field.cc) 与 [rail_gauge_datum.cc](../../../libs/wheel_rail_contact/src/rail_gauge_datum.cc) 实现。

## 1. 范围

归约的输入由载体放置、平面站位速率、横竖向不平顺的位移、该侧方向与高低斜率对应的速率，以及经轨距和侧滚放置后的每侧几何量组成。源码中的输入类型名为 `WheelsetPlacement`；在独立旋转轮路径上，它承载的是车轴桥给出的不自旋型面位姿，而不是独立车轮刚体的自转姿态。输出只描述当前横截面内的相对位姿，不包含轨型面的完整刚体位姿、有效取样站位或轮轨材料点相对速度；这些量由车辆力组装层并行形成。

不平顺的谱与随机实现见[轨道不平顺谱及其空间随机实现](../track_irregularity_spectra/TRACK_IRREGULARITY_SPECTRA.md)，四个位姿标量的几何消费见[接触几何](CONTACT_GEOMETRY.md)，接触坐标系与蠕滑率见[蠕滑率与接触坐标系](CREEPAGE_AND_CONTACT_FRAME.md)。

## 2. 记号

坐标与正号沿用[坐标与记号约定](../CONVENTIONS_AND_NOTATION.md)。轨型系记为 $T$，其 $x$ 轴沿线路前进方向、$y$ 轴向右、$z$ 轴向下；$\mathbf e_1=\mathbf e_x$、$\mathbf e_2=\mathbf e_y$、$\mathbf e_3=\mathbf e_z$ 是沿这三根轴的单位基向量。

四个位姿标量沿用共享约定「轮轨位姿标量」一节的记号 $\varphi,\beta,d_y,d_z^{\uparrow}$，本篇不另立字母。本篇新增的记号是轨底坡系内的横竖分离 $\ell_c,v_c$、两套钢轨侧坐标系 $T_c$ 与 $T_\ell$、沿车轴的轮型面横向基准 $\sigma$、两个站位 $s_c,s_e$ 与线路平面曲率 $\kappa$。接触几何篇对同一组四标量作自逆解码所得的横竖平移对（该篇记为 $t_y,t_z$）就是本篇的 $(\ell_c,v_c)$。其中 $v_c=t_z$ 沿 $T_c$ 的向下正轴计量，而 $d_z^{\uparrow}$ 向上为正；二者只有在 $\varphi=0$ 时互为反号，一般位姿下还与横向分量耦合。

| 记号 | 含义 | 实现量 |
|---|---|---|
| $W$ | 不旋转轮型面系，姿态为 $R_{TW}$ | `WheelsetPlacement` 的姿态来源 |
| $y_w,z_w$ | 不自旋轮型面载体原点在 $T$ 中的横、竖坐标；刚性轮对路径中即轮对原点 | `WheelsetPlacement::lateral_meters`、`vertical_meters` |
| $\phi_w,\psi_w$ | $R_{TW}$ 的 X-Z-Y 滚转与摇头 | `roll_radians`、`yaw_radians` |
| $\dot s$ | 带符号的平面站位速率 | `track_station_rate_meters_per_second` |
| $y_\epsilon,z_\epsilon$ | 横向与竖向不平顺位移 | `TrackIrregularity` 的位移量 |
| $\dot Y_\epsilon,\dot z_\epsilon$ | 该侧方向与高低斜率乘以载体站位速率 | `TrackIrregularity` 的速率量 |
| $\phi_r^\ast$ | 该侧轨底坡与侧滚不平顺的合成滚转 | `rail_roll_radians` |
| $y_r^\ast,z_r^\ast$ | 经轨距与侧滚放置后的轨型面原点基准 | `rail_lateral_datum_meters`、`rail_vertical_datum_meters` |
| $\sigma$ | 沿车轴带符号的轮型面横向基准 | `wheel_lateral_datum_meters` |
| $r_0,r$ | 标称与俯仰修正后的滚动半径 | `nominal_rolling_radius_meters` 及其俯仰修正值 |
| $\kappa$ | 本篇指线路平面曲率 | `curvature_radians_per_meter` |
| $T_c$ | 轨底坡系，$R_{TT_c}=R_x(\phi_r^\ast)$ | 轨底坡横截面 |
| $T_\ell$ | 局部切向钢轨系 | 方向、高低与轨底坡的合成姿态 |
| $\varphi,\beta$ | 配对滚转与配对摇头（即冲角） | `ContactPoseScalars::roll_radians`、`ContactPoseScalars::yaw_radians` |
| $d_y,d_z^{\uparrow}$ | 四标量中编码后的横向偏移与向上为正的竖向抬升 | `ContactPoseScalars::lateral_offset_meters`、`ContactPoseScalars::vertical_raise_meters` |
| $\ell_c,v_c$ | 轨底坡系内的横、竖分离 | 编码前的中间量 |
| $s_c,s_e$ | 共享载体站位与该侧有效型面站位 | 力组装层的站位量 |

轨距不平顺 $g_\epsilon$ 以变窄为正，侧滚不平顺 $\phi_\epsilon$ 绕 $+x_T$ 为正。以 $y_r,z_r,\phi_r$ 表示名义轨型基准与轨底坡，各侧使用下列横向斜率场和放置量：

$$
Y_\epsilon=y_\epsilon-\varsigma g_\epsilon/2,\qquad
\varsigma=\begin{cases}+1,&\text{right},\\-1,&\text{left},\end{cases}
$$

$$
\begin{bmatrix}y_r^\ast\\z_r^\ast\end{bmatrix}
=\begin{bmatrix}\cos\phi_\epsilon&-\sin\phi_\epsilon\\
\sin\phi_\epsilon&\cos\phi_\epsilon\end{bmatrix}
\begin{bmatrix}y_r\\z_r\end{bmatrix}
+\begin{bmatrix}-\varsigma g_\epsilon/2\\0\end{bmatrix},
\qquad\phi_r^\ast=\phi_r+\phi_\epsilon.
$$

以下归约公式使用带星号的放置量。横竖平移 $y_\epsilon,z_\epsilon$ 另行叠加；轨距位移已包含在 $y_r^\ast$ 中。$Y_\epsilon$ 用于方向斜率，不重复加入位置。

## 3. 模型

### 3.1 三套坐标系

归约有意区分三套坐标系：

1. 轨型系 $T$ 承载不自旋轮型面的载体放置、轨型面基准与不平顺位移。
2. 轨底坡系 $T_c$ 是钢轨横截面的自身轴系，用来表达轮、轨型面基准之间的横竖分离。
3. 局部切向钢轨系 $T_\ell$ 还包含方向与高低不平顺斜率，用来度量配对滚转。

三者不能合一。接触几何在轨底坡横截面比较两条型面曲线，而公法线与冲角必须相对本模型采用的钢轨局部切向方向定义。

### 3.2 受保护的斜率角与配对摇头

实现用带分母地板的比值形成斜率角：

$$
\operatorname{SafeAtan2Ratio}(a,b)=
\begin{cases}
0, & |b|<\varepsilon_{\dot s},\\
\operatorname{atan2}(a,b), & |b|\geq\varepsilon_{\dot s}.
\end{cases}
$$

方向与高低不平顺角分别为

$$
\psi_\epsilon=\operatorname{SafeAtan2Ratio}(\dot Y_\epsilon,\dot s),
\qquad
\theta_\epsilon=-\operatorname{SafeAtan2Ratio}(\dot z_\epsilon,\dot s).
$$

$z_T$ 向下，因此正的 $dz/ds$ 表示轨面沿站位下降，对应绕 $+y_T$ 的负俯仰。配对摇头就是不自旋轮型面相对钢轨实际横向方向的冲角：

$$
\beta=\psi_w-\psi_\epsilon.
$$

这里使用速率之比而不是分别传递空间斜率，使行进方向的符号集中在 $\dot s$ 中。

### 3.3 局部切向钢轨系与配对滚转

局部切向钢轨系为

$$
R_{TT_\ell}=R_z(\psi_\epsilon)R_y(\theta_\epsilon)R_x(\phi_r^\ast).
$$

物理车轴沿不自旋轮型面系自身的横向轴，其在 $T$ 中的方向为 $\mathbf a=R_{TW}\mathbf e_2$，即

$$
\mathbf a=
\begin{bmatrix}
-\sin\psi_w\\
\cos\phi_w\cos\psi_w\\
\sin\phi_w\cos\psi_w
\end{bmatrix}.
$$

车轮自旋绕的正是这根轴，因此 $\mathbf a$ 与 X-Z-Y 俯仰无关。把 $\mathbf a$ 投到局部切向钢轨系的横向与竖向基向量 $R_{TT_\ell}\mathbf e_2$、$R_{TT_\ell}\mathbf e_3$ 上，配对滚转为

$$
\varphi=\operatorname{atan2}
\left(\left(R_{TT_\ell}\mathbf e_3\right)^{\mathsf T}\mathbf a,\,
      \left(R_{TT_\ell}\mathbf e_2\right)^{\mathsf T}\mathbf a\right).
$$

这等价于从相对姿态 $R_{TT_\ell}^{\mathsf T}R_{TW}$ 提取 X-Z-Y 滚转，但实现只形成所需的两个方向和两个点积。

### 3.4 滚动半径的俯仰修正

高低不平顺使横截面相对型面载体的竖向杠杆发生俯仰。其投影半径为

$$
r=r_0\cos\theta_\epsilon.
$$

选用俯仰投影修正时采用上式；未选用时取 $r=r_0$。俯仰角 $\theta_\epsilon$ 接近零时，忽略投影会引入约 $r_0\theta_\epsilon^2/2$ 的虚假轮轨分离。

### 3.5 轮、轨型面基准

轮型面基准从型面载体原点沿车轴伸出 $\sigma$，再沿载体自身竖向下移 $r$。令 $\rho=\sigma\cos\psi_w$，则

$$
y_{wd}=y_w+\rho\cos\phi_w-r\sin\phi_w,
\qquad
z_{wd}=z_w+\rho\sin\phi_w+r\cos\phi_w.
$$

这里必须使用载体自身角 $\phi_w,\psi_w$，因为这两个杠杆属于不自旋轮型面载体，而不是轮轨相对姿态。轨型面实际基准为

$$
y_{rd}=y_r^\ast+y_\epsilon,\qquad z_{rd}=z_r^\ast+z_\epsilon.
$$

### 3.6 分离量与配对编码

先把 $T$ 中的横竖分离转入轨底坡系：

$$
\begin{bmatrix}\ell_c\\v_c\end{bmatrix}
=
\begin{bmatrix}
\cos\phi_r^\ast & \sin\phi_r^\ast\\
-\sin\phi_r^\ast & \cos\phi_r^\ast
\end{bmatrix}
\begin{bmatrix}
y_{wd}-y_{rd}\\z_{wd}-z_{rd}
\end{bmatrix}.
$$

再按位姿滚转编码为四标量中的两个偏移：

$$
\begin{bmatrix}d_y\\d_z^{\uparrow}\end{bmatrix}
=
\begin{bmatrix}
\cos\varphi & \sin\varphi\\
\sin\varphi & -\cos\varphi
\end{bmatrix}
\begin{bmatrix}\ell_c\\v_c\end{bmatrix}.
$$

编码矩阵 $\begin{bmatrix}\cos\varphi&\sin\varphi\\ \sin\varphi&-\cos\varphi\end{bmatrix}$ 的行列式为 $-1$ 且自乘为单位阵，所以接触几何可用同一表达式解码回 $(\ell_c,v_c)$。$d_z^{\uparrow}$ 向上为正。

### 3.7 固定几何量

固定量不是系统状态，而是每一侧轮轨对的几何定义。轨距 $G$ 在轨冠以下规定深度的两轨轨距面之间度量。记右、左轨距面相对各自轨型面原点的偏距为 $\delta_{\mathrm R}$、$\delta_{\mathrm L}$，轨底坡幅值为 $\phi_c$，则

$$
y_r^{\mathrm R}=\frac{G}{2}+\delta_{\mathrm R},
\qquad
y_r^{\mathrm L}=-\left(\frac{G}{2}+\delta_{\mathrm L}\right),
\qquad
\phi_r^{\mathrm R}=-\phi_c,
\qquad
\phi_r^{\mathrm L}=+\phi_c.
$$

每一侧先把作者轨型点按相应的 $\mp\phi_c$ 滚转，再按滚转后的横坐标排序并依次连成分段线性折线；$\delta_{\mathrm R}$ 或 $\delta_{\mathrm L}$ 由该折线与测量线的向轨道中心一侧交点确定。由此，轨距定义不依赖后续选择的型面插值器。只有镜像对称轨型或等价的交点对称条件成立时，才能进一步写成 $\delta_{\mathrm R}=\delta_{\mathrm L}=\delta$。$z_r$ 是轨型面原点在 $T$ 中的竖向基准，一个沿 $+z_T$ 的有符号给定长度，左右两侧取同一个值：正值把钢轨型面下移，负值上移；它在整个运行期间不变，改变它就改变每一时刻的轮轨相对位姿。$\sigma$ 按左右侧取相反符号，$r_0$ 与接触几何中的标称半径保持同一物理含义。

### 3.8 纵向原点

轨型截面的纵向原点有两种数学约定。轨道站位约定保持给定轨型原点不变；型面坐标约定沿钢轨型面系自身的 $\mathbf e_1$ 方向平移，使轮刚体原点到轨型面原点的局部纵向坐标等于 $\Delta s=s_e-s_c$。实现保留这两个数学分支；本节其后的推导只针对型面坐标约定。

这里 $R_{T\mathrm{rail}}$ 不是单独的轨底坡旋转。令 $R_{IT(s)}$ 为站位 $s$ 处轨型系到惯性系的姿态，并定义有效站位上的空间斜率角

$$
\widehat\psi_\epsilon=\operatorname{atan2}\!\left(Y_\epsilon'(s_e),1\right),
\qquad
\widehat\theta_\epsilon=-\operatorname{atan2}\!\left(z_\epsilon'(s_e),1\right).
$$

以 $s_c$ 处轨型系为本篇的 $T$，实现中的钢轨型面放置姿态是五个因子的连乘：

$$
R_{T\mathrm{rail}}
=R_{IT(s_c)}^{\mathsf T}R_{IT(s_e)}
 R_z(\widehat\psi_\epsilon)
 R_y(\widehat\theta_\epsilon)
 R_x(\phi_r^\ast).
$$

前两个因子换算两处站位的轨型系，后三个因子依次加入方向斜率、高低斜率与轨底坡和侧滚的合成角。带帽角由空间斜率直接形成，不应无条件等同于 §3.2 的速率比角；前进且站位速率高于分母地板时二者才一致。

记放置到有效站位的钢轨型面原点为 $\mathbf o_c$，轮刚体原点为 $\mathbf o_{\mathrm{wheel}}$。型面坐标约定的平移式对任意正交的 $R_{T\mathrm{rail}}$ 成立：

$$
\mathbf o_c'=\mathbf o_c+
R_{T\mathrm{rail}}
\begin{bmatrix}
\Delta s-\left(R_{T\mathrm{rail}}^{\mathsf T}(\mathbf o_c-\mathbf o_{\mathrm{wheel}})\right)_x\\0\\0
\end{bmatrix},
$$

并有

$$
\left(R_{T\mathrm{rail}}^{\mathsf T}(\mathbf o_c'-\mathbf o_{\mathrm{wheel}})\right)_x=\Delta s.
$$

参照点必须是轮刚体原点；若改用已含车轴伸展的轮型面基准，非零摇头下会重复施加纵向站位修正。

### 3.9 不平顺场与有效站位

四个不平顺分量分别由自然三次样条 $\eta_y(s)$、$\eta_z(s)$、$\eta_g(s)$、$\eta_\phi(s)$ 表示，各分量可以有不同节点和定义域。记通道定义域为闭区间 $I_q=[s_0^q,s_n^q]$，线路自身的定义区间为 $I_T$。对任一通道 $q\in\{y,z,g,\phi\}$，实际进入本接触组装的场为

$$
q_\epsilon(s)=
\begin{cases}
\eta_q(s), & s\in I_q\cap I_T,\\
0, & \text{otherwise},
\end{cases}
\qquad
q_\epsilon'(s)=
\begin{cases}
\eta_q'(s), & s\in I_q\cap I_T,\\
0, & \text{otherwise}.
\end{cases}
$$

不平顺包装层先在 $I_q$ 外给出零值、零斜率，而接触组装再在 $I_T$ 外把该通道置零；这不同于底层自然样条的端值平延。属于两个闭区间的边界节点仍取样条节点值与单侧内部斜率；若在任一激活边界上的位移非零，拼接后的场在那里不连续。

方向修正在共享站位 $s_c$ 取该侧横向斜率 $Y_\epsilon'(s_c)$；随后在有效站位 $s_e$ 取四个分量及方向、高低斜率，并形成归约所用的辅助速率

$$
\dot Y_\epsilon=Y_\epsilon'(s_e)\dot s,\qquad
\dot z_\epsilon=z_\epsilon'(s_e)\dot s.
$$

有效站位由共享载体站位、修正后的方向 $\psi_e$ 与线路平面曲率 $\kappa$ 共同确定。以载体站位处方向斜率修正摇头后，

$$
\psi_e=\psi_w-
\operatorname{SafeAtan2Ratio}\!\left(Y_\epsilon'(s_c)\dot s,\dot s\right),
$$

$$
s_e=s_c+
\frac{-\sigma\sin\psi_e}
     {1-\kappa\left(y_w+\sigma\cos\psi_e\right)}.
$$

这构成“先求方向、再选该侧截面”的两阶段站位选择。$\psi_e$ 与配对摇头 $\beta$ 是同一表达式在不同站位上的取样：前者取 $s_c$ 处的方向斜率，后者取 $s_e$ 处的方向斜率，一般二者不相等；站位选择并不回读 $\beta$。$s_c$ 与 $s_e$ 的线路区间判定彼此独立：前者有效并不推出后者有效；任一站位落在 $I_T$ 外时，相应阶段的不平顺量按上式为零，即使不平顺样条本身在那里仍有定义。

### 3.10 X-Z-Y 姿态与速率

对 $R=R_x(\phi)R_z(\psi)R_y(\theta)$，以下矩阵元下标按数学惯例从 1 起算，实现采用

$$
\phi=\operatorname{atan2}(R_{32},R_{22}),
$$

$$
\psi=\operatorname{atan2}\!\left(-R_{12},
\sqrt{R_{11}^2+R_{13}^2}\right),
\qquad
\theta=\operatorname{atan2}(R_{13},R_{11}).
$$

角速度的正向关系为

$$
\boldsymbol\omega
=\dot\phi\,\mathbf e_x
+\dot\psi\,R_x(\phi)\mathbf e_z
+\dot\theta\,R_x(\phi)R_z(\psi)\mathbf e_y.
$$

令 $\tau=\omega_y\cos\phi+\omega_z\sin\phi$，逆映射是

$$
\dot\psi=-\omega_y\sin\phi+\omega_z\cos\phi,
\qquad
\dot\theta=\frac{\tau}{\cos\psi},
\qquad
\dot\phi=\omega_x+\tau\tan\psi.
$$

## 4. 算法结构

`BuildContactPoseScalars` 的计算顺序是：

1. 由不平顺速率与站位速率形成 $\psi_\epsilon,\theta_\epsilon$。
2. 由局部切向钢轨系和车轴方向提取 $\varphi$，并令 $\beta=\psi_w-\psi_\epsilon$。
3. 计算俯仰修正半径 $r$。
4. 放置轮、轨型面基准并形成它们在 $T$ 中的分离。
5. 把分离转到 $T_c$，再用自逆反射编码为 $(d_y,d_z^{\uparrow})$。

归约本身只含常数次三角函数、点积和二阶线性变换。有效站位与不平顺样条求值位于上游；X-Z-Y 姿态与速率解析也都是常数次运算。

## 5. 非光滑性与理论适用条件

- 当 $|\dot s|$ 穿过分母地板时，斜率角从零切换到 atan2 值；若分子不为零，该切换不连续。
- atan2 在负实轴上有 $\pm\pi$ 分支。倒行时，速率零的符号也会影响所得分支，因此倒行不能简单套用前进的平直轨极限。
- 平直轨且前进时，$\theta_\epsilon=0$、$\beta=\psi_w$；在 $\cos\psi_w>0$ 时有 $\varphi=\phi_w-\phi_r^\ast$。
- 不平顺在支撑交集 $I_q\cap I_T$ 的边界由零函数切换到样条；非零端值或端点斜率会产生跳变。
- X-Z-Y 解析在 $\cos\psi=0$ 处奇异，角速率逆映射同样含这一奇异性。
- 有效站位映射要求 $1-\kappa(y_w+\sigma\cos\psi_e)\ne0$；该分母趋近零时，横向偏置到中心线站位的局部映射发生几何奇异。
- 钢轨在本模型中是线路携带的几何构造，没有独立惯量或材料点速度。不平顺改变轨型面位置与姿态，但不由本归约生成轨侧材料速度。
- 同一不平顺斜率在位姿归约中经速率比进入，在轨型刚体姿态中可直接由空间斜率进入。前进且速度高于地板时两者一致；静止与倒行时二者代表不同的建模延拓。

## 6. 实现映射

| 理论对象 | 主要实现 |
|---|---|
| 四标量位姿归约与配对滚转 | `BuildContactPoseScalars`，见 [wheel_rail_pose.cc](../../../libs/wheel_rail_contact/src/wheel_rail_pose.cc) |
| 纵向原点约定的施加 | `PlaceRailProfileLongitudinalOrigin`，见 [wheel_rail_pose.cc](../../../libs/wheel_rail_contact/src/wheel_rail_pose.cc) |
| X-Z-Y 姿态解析与速率映射 | `ResolveRollYawPitch` 与 `ResolveRollYawPitchRates`，见 [roll_yaw_pitch.cc](../../../libs/wheel_rail_contact/src/roll_yaw_pitch.cc) |
| 四分量不平顺场 | `TrackIrregularityField`，见 [track_irregularity_field.cc](../../../libs/wheel_rail_contact/src/track_irregularity_field.cc) |
| 轨距面与左右轨基准 | `ComputeRailGaugeDatum`，见 [rail_gauge_datum.cc](../../../libs/wheel_rail_contact/src/rail_gauge_datum.cc) |
| 竖向基准 $z_r$ 进入每侧的固定几何量 | `MakePoseConstants`，见 [wheel_rail_contact_personality_assembly.cc](../../../libs/configuration/src/wheel_rail_contact_personality_assembly.cc)；`WheelRailPoseConstants`，见 [wheel_rail_pose.h](../../../libs/wheel_rail_contact/include/orvd/wheel_rail_contact/wheel_rail_pose.h) |
| 有效站位、型面放置与输入形成 | `WheelRailContactForcePlan::CalcAppliedForces`，见 [wheel_rail_contact_force_plan.cc](../../../libs/forces/src/wheel_rail_contact_force_plan.cc) |
| 四标量的下游解码 | `ContactGeometrySolver::Solve`，见 [contact_geometry.cc](../../../libs/wheel_rail_contact/src/contact_geometry.cc) |
