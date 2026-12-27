[English](CONVENTIONS_AND_NOTATION.en.md)

# 坐标与记号约定

本篇统一 ORVD 理论文档使用的坐标系、正号、站位、位姿、状态和扳手记号。正文给出的代码链接只用于指出这些理论量在本库中的落点，不构成接口或配置参考。

## 1. 用途与适用范围

其他理论文档默认遵守本篇，只声明自己新增的记号。若某一模型采用不同的正号或表达系，应在公式出现前说明。第 6 节汇总各篇共用的中英术语。

本篇覆盖线路几何、轮轨接触、多体动力学、力元、系统状态和时间积分所共用的理论量。软件架构、缓存、工作区、异常、测试和实验术语不在本篇范围内。

坐标系以字母标识。旋转矩阵 $`R_{AB}`$ 把 B 系分量变换为 A 系分量；向量的表达系由最后一个下标、上标或首次引入时的文字明确给出。米、秒、弧度、牛顿和帕斯卡均使用 SI 制。

## 2. 坐标系与正号

### 2.1 轨道惯性系 I

惯性系 I 固定在线路起点：`+x` 指向起点处站位增加方向，`+y` 指向面向站位增加方向时的右侧，`+z` 向下，三轴构成右手系。重力沿 `+z`。代码定义见 [`track_inertial_frame.h`](../../libs/track_geometry/include/orvd/track_geometry/track_inertial_frame.h)。

没有线路的模型以同一右手系为世界系：`+z` 向下，重力沿 `+z`。路面与轮胎的接触轴系见[轮胎—路面接触：Pacejka 相似模型](tyre_road_contact/TYRE_ROAD_CONTACT_PACEJKA_SIMILARITY.md)第 3 节。

以站位 $`s`$ 参数化中心线 $`\mathbf C(s)`$，航向为 $`\psi(s)`$，向上纵坡为 $`g(s)`$：

```math
\mathbf C'(s)=
\begin{bmatrix}
\cos\psi(s)
\\ \sin\psi(s)
\\ -g(s)
\end{bmatrix},
\qquad
\lVert\mathbf C'(s)\rVert=\sqrt{1+g(s)^2}
```

因此中心线的水平投影按单位弧长参数化；只有 $`g=0`$ 时三维导数也是单位向量。

### 2.2 无侧滚切向系与轨型系 T

无侧滚切向系的三个单位轴为

```math
\mathbf x_0=\frac{\mathbf C'(s)}{\sqrt{1+g^2}},\qquad
\mathbf y_0=\begin{bmatrix}-\sin\psi&\cos\psi&0\end{bmatrix}^{\mathsf T},\qquad
\mathbf z_0=\mathbf x_0\times\mathbf y_0
```

轨型系 T 由无侧滚系绕自身 `+x` 轴转过超高角 $`\phi`$ 得到：

```math
R_{IT}=R_{I0}R_x(\phi),\qquad
\phi=\arcsin\left(\frac{u}{b}\right)
```

$`u`$ 是有符号超高，$`b`$ 是超高参考基长，理论定义域为 $`|u|<b`$。正超高使右侧参考点更低；由于 `+z` 向下，它对应正滚转。代码实现见 [`track_geometry.cc`](../../libs/track_geometry/src/track_geometry.cc)。

平面曲率满足

```math
\frac{d\psi}{ds}=\kappa(s)
```

正曲率表示右转。向上纵坡为正，所以 $`dz/ds=-g`$。

### 2.3 型面坐标系与左右侧

轮轨型面的横向坐标沿轨道右侧为正，竖向坐标向下为正。侧号记为 $`\varsigma`$：右侧 $`\varsigma=+1`$，左侧 $`\varsigma=-1`$（`WheelSide`）。资产点列经 `ResolveForSide` 变成物理侧点列：两侧都按横向坐标升序重排，右侧保留作者书写的横向符号，左侧先做横向镜像。作者点列允许递减书写，因此右侧的顺序同样可能改变。代码落点见 [`profile_points.h`](../../libs/wheel_rail_contact/include/orvd/wheel_rail_contact/profile_points.h) 的 `ProfilePoints::ResolveForSide`。

不旋转的轮型面系 W 采用 `[周向 x，横向 y，径向向下 z]`。其原点位于车轴上的型面基准，即该侧标称滚动圆的圆心，姿态不包含车轮自旋；轴对称型面的几何不随自旋改变。

位姿归约与型面放置链中的轨底坡幅值记为 $`\phi_c`$，以钢轨向轨道中心倾斜为正；某一侧钢轨按侧带符号的轨底坡滚转为

```math
\phi_r=-\varsigma\,\phi_c
```

即 $`\phi_c>0`$ 时右侧钢轨向轨道中心倾斜，在横向向右、竖向向下的约定下是绕纵轴的负滚转（`RailGaugeDatum::roll_radians`）。轨距基准只在右轨上构造一次，左轨取其精确镜像：左右轨距面偏移相等，横向基准与滚转互为相反数。代码落点见 [`rail_gauge_datum.h`](../../libs/wheel_rail_contact/include/orvd/wheel_rail_contact/rail_gauge_datum.h) 的 `LayRailProfile` 与 `ComputeRailGaugeDatum`。

### 2.4 钢轨型面系与型面放置

钢轨型面系 $`T_\ell`$ 是放置到空间的钢轨横截面自身的轴系：它的 $`y`$–$`z`$ 平面是二维接触几何比较轮、轨两条型面曲线的横截面，$`x`$ 轴是该处钢轨的纵向。位姿标量、接触几何中的高度与穿透、钢轨材料参考点和接触坐标系都以这一个坐标系为准。

钢轨截面取在该侧自己的截面站位 $`s_e`$ 上。在该站位的轨型系中，不平顺给出截面的位移与姿态，名义基准随之转动，轨底坡再使型面绕自身基准转动：

```math
\mathbf o_c^{(s_e)}=\begin{bmatrix}0\\ y_\epsilon-\varsigma g_\epsilon/2\\ z_\epsilon\end{bmatrix}
+Q\begin{bmatrix}0\\y_r\\z_r\end{bmatrix},
\qquad
R_{T(s_e)T_\ell}=Q\,R_x(\phi_r),
\qquad
Q=R_z(\widehat\psi_\epsilon)\,R_y(\widehat\theta_\epsilon)\,R_x(\phi_\epsilon).
```

$`y_r`$ 是由轨距基准给出的型面原点横向基准，$`z_r`$ 是该轮轨接口的名义钢轨竖向偏移，沿 $`+z`$ 为正。方向不平顺角由该侧横向坡度形成，高低不平顺角由竖向坡度形成：

```math
\widehat\psi_\epsilon=\arctan\!\left(y_\epsilon'-\varsigma\frac{g_\epsilon'}{2}\right),
\qquad
\widehat\theta_\epsilon=-\arctan z_\epsilon'.
```

$`\widehat\theta_\epsilon`$ 的负号使钢轨沿站位下降对应绕 $`+y`$ 的负转角。$`y_\epsilon`$、$`z_\epsilon`$、$`g_\epsilon`$、$`\phi_\epsilon`$ 与坡度 $`y_\epsilon'`$、$`z_\epsilon'`$、$`g_\epsilon'`$ 都在 $`s_e`$ 处取值。轨距不平顺既把该侧截面向中心线平移 $`g_\epsilon/2`$，又以坡度 $`g_\epsilon'/2`$ 进入该侧的方向不平顺角；侧滚不平顺只以角度 $`\phi_\epsilon`$ 进入 $`Q`$，它的坡度不进入放置。

轮轨接口的载体是它的站位参考刚体，不旋转的轮型面系 W 的姿态取自载体：刚性轮对的载体是轮对，独立旋转车轮的载体是车轴体。载体原点在中心线上的投影站位记为 $`s_c`$。轮轨各量所用的轨型系 T 取在 $`s_c`$ 上，$`s_e`$ 处的原点与姿态再经两处站位的轨型系换到 T，所得放置原点记为 $`\mathbf o_c`$，放置姿态记为 $`R_{TT_\ell}`$。无不平顺且坡度与超高不变的直线上 $`R_{TT_\ell}=R_x(\phi_r)`$。完整构造与截面站位的确定见[轮轨位姿归约与不平顺输入](wheel_rail_contact/WHEEL_RAIL_POSE_REDUCTION.md)。

### 2.5 平面曲率、纵坡与超高

曲率 $`\kappa`$、纵坡 $`g`$ 和超高 $`u`$ 都以平面投影站位 $`s`$ 为自变量。线路几何的解析段、接缝和定义域外延长均须保持这一个站位定义，不能把 $`s`$ 换成三维弧长 $`\ell`$。

ORVD 的 Hermite 三次混合段使用归一化多项式

```math
H(\xi)=3\xi^2-2\xi^3,\qquad 0\le\xi\le1
```

将它用于曲率过渡时得到 Bloss 型曲率律；它不是曲率随站位线性变化的回旋线。

### 2.6 轮轨位姿标量

`ContactPoseScalars` 用四个标量描述轮型面相对轨型面的内禀几何位姿：滚转 $`\varphi`$、冲角 $`\beta`$、横向偏移 $`d_y`$ 和竖向抬升 $`d_z^{\uparrow}`$。竖向抬升向上为正，是本项目 `+z` 向下约定中唯一反向的位移正号。代码定义见 [`wheel_rail_pose.h`](../../libs/wheel_rail_contact/include/orvd/wheel_rail_contact/wheel_rail_pose.h) 的 `ContactPoseScalars`。

这四个量在轮型面基准与钢轨型面系之间度量，不等同于两个刚体原点之间的平移或完整相对姿态。把车轴方向与轮型面基准表达到钢轨型面系 $`T_\ell`$ 中：滚转 $`\varphi`$ 是车轴在钢轨横截面内的投影相对截面横轴的倾角，冲角 $`\beta`$ 是车轴偏离该横截面的角。二者等于姿态 $`R_{T_\ell W}=R_{TT_\ell}^{\mathsf T}R_{TW}`$ 按第 4.4 节 X-Z-Y 顺序解析出的滚转与摇头；该解析的俯仰是绕车轴的转动，不进入位姿标量。参考系是钢轨型面系而不是轨型系 T，所以二者一般不等于轮型面系相对 T 的滚转与摇头。

自轮型面基准出发，沿钢轨横截面内垂直于车轴投影并指向下方的方向量出标称滚动半径 $`r_0`$，得到标称滚动圆上的一点，称为标称滚动圆的最低点。它的横、竖坐标经一次含滚转 $`\varphi`$ 的自逆反射编码为两个偏移 $`d_y`$、$`d_z^{\uparrow}`$；只有 $`\varphi=0`$ 时 $`d_y`$ 才等于该点的横坐标、$`d_z^{\uparrow}`$ 才等于其竖坐标的反号。编码式见[轮轨位姿归约与不平顺输入](wheel_rail_contact/WHEEL_RAIL_POSE_REDUCTION.md)。

### 2.7 接触几何中的高度与穿透

接触几何把轮面高度与轨面高度写在钢轨型面系 $`T_\ell`$ 的同一个横截面坐标中。设 $`z_r(Y)`$ 为钢轨横截面高度，$`H(Y)`$ 为轮面投影到该横截面所得的单值包络，竖向互穿函数为

```math
g(Y)=H(Y)-z_r(Y)
```

$`g>0`$ 表示未变形曲面发生几何互穿，也是接触的判据：每个使 $`g>0`$ 的极大连通区间是一个接触斑，见[接触几何](wheel_rail_contact/CONTACT_GEOMETRY.md)。此处的 $`H(Y)`$ 是投影包络，与第 2.5 节的 Hermite 混合多项式 $`H(\xi)`$ 不是同一函数；此处的 $`g(Y)`$ 以横截面横坐标为自变量，与第 2.1 节以站位为自变量的纵坡 $`g(s)`$ 也不是同一个量；此处的 $`z_r(Y)`$ 是轨面高度函数，与第 2.4 节的名义钢轨竖向偏移 $`z_r`$ 也不是同一个量。

竖向穿透 $`\delta_v`$（`vertical_penetration_meters`）是沿 $`T_\ell`$ 竖向的最深重叠；法向穿透 $`\delta_n`$（`normal_penetration_meters`）是同一深度在局部轨面法向上的投影；等效穿透 $`\delta_{\mathrm{eq}}`$（`equivalent_penetration_meters`）是法向力律实际使用的穿透。

每个斑保留三种角。轨面在斑形心处的自身坡角 $`\alpha_r`$（`rail_profile_slope_angle_radians`）在钢轨型面系内度量，接触坐标系由它构造，见第 2.8 节。公法线角 $`\gamma=\alpha_r-\varphi`$（`common_normal_angle_radians`）是轨面法向相对轮型面轴系的倾角，用于把形心换算到轮上的位置。名义截面坡角 $`\alpha=\alpha_r-\varsigma c_r`$（`rail_slope_angle_radians`）在 $`\alpha_r`$ 上叠加接触几何自带的名义轨底坡幅值 $`c_r`$（`ContactGeometryConfiguration::rail_cant_radians`），只作报告。三者不能互换。

滚动半径使用小写字母：标称滚动半径记为 $`r_0`$（`nominal_rolling_radius_meters`），接触处的局部滚动半径记为 $`r`$（`rolling_radius_meters`）。旋转矩阵使用大写 $`R`$；材料参考点 `R` 只作为点标号或位置向量下标出现。

### 2.8 接触坐标系 C

接触坐标系 C 由钢轨型面系绕其纵轴转过轨面自身坡角得到：

```math
R_{TC}=R_{TT_\ell}\,R_x(\alpha_r),
\qquad
R_x(\alpha_r)=
\begin{bmatrix}
1&0&0
\\ 0&\cos\alpha_r&-\sin\alpha_r
\\ 0&\sin\alpha_r&\cos\alpha_r
\end{bmatrix}
```

其第一轴是钢轨的纵向，第三轴是接触法向，指入钢轨。钢轨型面系已含铺设所用的轨底坡 $`\phi_r=-\varsigma\phi_c`$、不平顺与线路在截面站位的姿态，接触坐标系因此是一个三维姿态。无不平顺且坡度与超高不变的直线上，它退化为绕轨型系纵轴的纯滚转 $`R_x(\phi_r+\alpha_r)`$。逐斑报告的接触坐标系角 $`\alpha_C`$ 是接触法向 $`\mathbf n_T`$ 在轨型系横截面内的倾角：

```math
\alpha_C=\mathop{\mathrm{atan2}}(-n_{T,y},\,n_{T,z}).
```

上述直线上 $`\alpha_C=\phi_r+\alpha_r`$。法向、接触力与蠕滑率都在 C 中表达。铺设轨底坡幅值 $`\phi_c`$ 进入钢轨型面系，从而进入接触坐标系；接触几何自带的 $`c_r`$ 只进入第 2.7 节的报告角 $`\alpha`$。二者代表相同类型的几何角，各自独立给定，不能在推导中直接视为同一个数。

纵向与横向蠕滑率记为 $`\xi_x`$、$`\xi_y`$（`longitudinal`、`lateral`），自旋蠕滑率记为 $`\xi_{sp}`$（`spin_per_meter`），单位为 $`\mathrm{m}^{-1}`$；三者与切向力都在 C 中表达。`ContactFrame` 与 `Creepages` 的代码定义见 [`contact_creepage.h`](../../libs/wheel_rail_contact/include/orvd/wheel_rail_contact/contact_creepage.h)，$`R_{TC}`$ 的构造实现见 [`contact_creepage.cc`](../../libs/wheel_rail_contact/src/contact_creepage.cc) 的 `MakeContactFrame`，$`\alpha_C`$ 的形成见 [`wheel_rail_contact_model.cc`](../../libs/wheel_rail_contact/src/wheel_rail_contact_model.cc)。

### 2.9 轨道不平顺的表达系

轨道不平顺以四个分量在轨型系中表达，自变量仍为站位 $`s`$：横向位移 $`y_\epsilon`$ 向右为正，竖向位移 $`z_\epsilon`$ 向下为正，轨距变窄量 $`g_\epsilon`$ 以正值表示变窄且左右轨各向中心线移动一半，侧滚角 $`\phi_\epsilon`$ 绕 $`+x`$ 正转使右轨下沉。下标 $`\epsilon`$ 标明不平顺量，把它们与第 2.1 节的纵坡 $`g`$ 和第 2.2 节的超高角 $`\phi`$ 区分开；谱文档在自身范围内把这四个量写作 $`y`$、$`z`$、$`g`$、$`\phi`$。四个分量的谱、生成与左右轨施加见[轨道不平顺谱及其空间随机实现](track_irregularity_spectra/TRACK_IRREGULARITY_SPECTRA.md)。四个分量的值以及横向、竖向与轨距三个分量的坡度只进入钢轨截面站位的确定与截面的放置，见第 2.4 节；钢轨是固定在空间中的几何，不平顺不产生钢轨材料点速度。

## 3. 站位、弧长与速率

站位 $`s`$ 是中心线水平投影的弧长，三维弧长 $`\ell`$ 满足

```math
\frac{d\ell}{ds}=\sqrt{1+g^2},\qquad
\dot\ell=\sqrt{1+g^2}\,\dot s
```

非零纵坡上，站位速率 $`\dot s`$ 与三维路径速率 $`\dot\ell`$ 不可互换。载体相对轨型系的角速度与蠕滑参考速度的平动项都用载体站位速率 $`\dot s_c`$。蠕滑参考转速记为 $`\Omega`$，刚性轮对取相对轨型系的俯仰率，独立旋转车轮取相对载体绕车轴的转速。具体映射见 [`wheel_rail_contact_force_plan.cc`](../../libs/forces/src/wheel_rail_contact_force_plan.cc) 与 [`contact_creepage.cc`](../../libs/wheel_rail_contact/src/contact_creepage.cc)。

轨型系随站位的角变化率记为 $`\boldsymbol\omega_{IT}`$，即在 I 中表达，并满足

```math
\frac{dR_{IT}}{ds}=\mathop{\mathrm{skew}}(\boldsymbol\omega_{IT})R_{IT}
```

空间点到中心线的站位投影使用局部种子跟踪，而不是在整条线路上搜索全局最近点；其数学目标和 Newton 更新见[线路几何与轨道坐标系](track_geometry/TRACK_GEOMETRY_AND_FRAMES.md)。

## 4. 位姿与运动学记号

### 4.1 单字母系记号

$`R_{AB}`$ 表示 B 系在 A 系中的旋转，满足

```math
\mathbf v_A=R_{AB}\mathbf v_B,\qquad R_{AC}=R_{AB}R_{BC}
```

$`\mathbf p_{AoBo\_A}`$ 表示从 A 原点到 B 原点、在 A 中表达的位置向量。$`\boldsymbol\omega_{AB\_E}`$ 表示 B 相对 A 的角速度、在 E 中表达；$`\mathbf v_{ABo\_E}`$ 表示 B 原点相对 A 的速度、在 E 中表达。第 5.2 节的扳手以明确的上标表示表达系。像第 3 节的 $`\boldsymbol\omega_{IT}`$ 这样沿用既有简写的量，则在首次引入时用文字说明表达系。

旋转矩阵的字母下标是坐标系标识，两个数字下标则是矩阵元：$`R_{ij}`$ 指第 $`i`$ 行第 $`j`$ 列，$`i,j\in\{1,2,3\}`$，即行列编号从 1 起。要指出某一列时写 $`R\mathbf e_j`$，其中 $`\mathbf e_j`$ 是第 $`j`$ 个标准基向量。

### 4.2 四元数与自由体

自由体使用七个广义位置和六个广义速度：位置为 `[四元数 w,x,y,z；原点位置]`，速度为 `[角速度；原点平移速度]`，均在世界系表达。四元数的四个分量承载三个转动自由度，因此一般有 $`n_q\ne n_v`$。区间类型见 [`multibody_coordinate_ranges.h`](../../libs/multibody_model/include/orvd/multibody_model/multibody_coordinate_ranges.h)。上述两条分量顺序约定见 [`multibody_model.h`](../../libs/multibody_model/include/orvd/multibody_model/multibody_model.h) 的 `MultibodyModel::GetFreeBodyPositionRange` 与 `MultibodyModel::GetFreeBodyVelocityRange`。

### 4.3 Ball-RPY 球铰

Ball-RPY 的位置采用 Z-Y-X 合成：

```math
R_{FM}=R_z(\mathrm{yaw})R_y(\mathrm{pitch})R_x(\mathrm{roll})
```

其三个广义速度是物理角速度 $`\boldsymbol\omega_{FM\_F}`$，不是三个欧拉角的导数；二者通过位置相关映射联系。

### 4.4 轮对姿态的 X-Z-Y 解析

`ResolveRollYawPitch` 采用 X-Z-Y 顺序。对旋转矩阵 $`R`$：

```math
\begin{aligned}
\mathrm{roll}&=\mathop{\mathrm{atan2}}(R_{32},R_{22}),
\\ \mathrm{yaw}&=\mathop{\mathrm{atan2}}\left(-R_{12},\sqrt{R_{11}^2+R_{13}^2}\right),
\\ \mathrm{pitch}&=\mathop{\mathrm{atan2}}(R_{13},R_{11})
\end{aligned}
```

它对应 $`R=R_x(\mathrm{roll})R_z(\mathrm{yaw})R_y(\mathrm{pitch})`$，与 Ball-RPY 的 Z-Y-X 合成不同。

### 4.5 位置导数映射

广义速度与位置导数的关系写为

```math
\dot q=N(q)v
```

对四元数自由体，反向映射是到四元数切空间的左伪逆；任意与四元数平行的 $`\dot q`$ 分量不代表物理角速度。

## 5. 状态、力与单位

### 5.1 连续状态 `[q; v; z]`

ORVD 连续状态写作

```math
x=\begin{bmatrix}q\\v\\z\end{bmatrix},\qquad
\dot x=\begin{bmatrix}N(q)v\\\dot v\\\dot z\end{bmatrix}
```

$`q`$ 和 $`v`$ 分别为广义位置和广义速度。其余随系统一同积分的连续状态称为内变量，合记为 $`z`$。每个分量的物理含义、单位、正号与演化方程由相应的模型给出。

时间、投影种子、名义力、名义钢轨偏移与保持输入单独存储，都不参与连续状态的积分。保持输入在相邻两次输入事件之间取常值。名义力与名义钢轨偏移的定义见[起动状态装配](multibody_dynamics/STARTUP_STATE_ASSEMBLY.md)第 5 节。闭链约束的乘子由当前状态与载荷求出，也不是状态分量，见[闭链约束](multibody_dynamics/CLOSED_CHAIN_CONSTRAINTS.md)第 3.1 节。

### 5.2 扳手的取矩点与表达系

空间扳手写作 $`\mathcal W_Q^E=(\boldsymbol\tau_Q^E,\mathbf f^E)`$：力和力矩在 E 中表达，力矩关于 Q 取矩。把取矩点从 Q 移到 O 时

```math
\boldsymbol\tau_O^E=\boldsymbol\tau_Q^E+\mathbf p_{OQ}^E\times\mathbf f^E
```

改变表达系与改变取矩点是两个不同运算。

轮轨相互作用以成对扳手表示；在同一取矩点和表达系中，两半的力与力矩互为相反数。默认的接触模型中，接触力的作用点与计算相对速度所用的点是同一个点，即未变形轨面上的材料参考点 `R`；其位置向量写作 $`\mathbf x_R`$，以免与旋转矩阵 $`R`$ 混淆。其他接触理论可以交回各自的作用点，见[单轮接触模型组装与成对扳手](wheel_rail_contact/CONTACT_MODEL_ASSEMBLY_AND_WRENCH.md)第 7.2 节。

### 5.3 逆动力学符号

本库所需广义力采用

```math
\tau_{\mathrm{required}}
=M(q)\dot v+C(q,v)v-\tau_{\mathrm{gravity}}-\tau_{\mathrm{damping}}
```

$`\tau_{\mathrm{gravity}}`$ 和 $`\tau_{\mathrm{damping}}`$ 表示施加在系统上的广义力，因此在“为实现给定加速度所需的力”中带负号。本节的 $`\tau`$ 是广义力，与第 5.2 节中作为空间力矩的 $`\boldsymbol\tau`$ 不是同一个量。$`M(q)`$ 是系统质量矩阵，$`C(q,v)`$ 是系统级的科氏与离心项矩阵；力元级的标量刚度与阻尼一律用小写 $`k`$、$`c`$。

### 5.4 单位

| 量 | 单位 |
|---|---|
| 长度、站位、半轴、穿透 | m |
| 时间 | s |
| 速度 | m/s |
| 角度 | rad |
| 角速度 | rad/s |
| 曲率、自旋蠕滑率 | 1/m |
| 力、力矩 | N，N·m |
| 应力、弹性模量 | Pa |
| 质量、转动惯量 | kg，kg·m² |

纵坡、超高比、纵横向蠕滑率和泊松比无量纲。

字母 $`N`$ 有两个既定用途：在多体与数值链中表示第 4.5 节的位置导数映射 $`N(q)`$，在轮轨接触链中表示法向总力 $`N`$；后者的弹性与阻尼两部分记为 $`F_e`$、$`F_d`$（`NormalContactResult`）。状态维数记为 $`n_x`$。

## 6. 核心中英术语

| 中文 | English | 代码中的主要名称 |
|---|---|---|
| 站位 | track station | `track_station_meters` |
| 站位速率 | station rate | `station_rate_meters_per_second` |
| 三维弧长 | three-dimensional arc length | — |
| 三维路径速率 | three-dimensional path rate | — |
| 航向 | heading | `heading_radians` |
| 平面曲率 | planar curvature | `curvature_radians_per_meter` |
| 纵坡 | grade | `centerline_upward_grade` |
| 超高 | superelevation | `superelevation_meters` |
| 无侧滚切向系 | roll-free tangent frame | — |
| 轨型系 | track frame | `TrackFramePose` |
| 型面 | profile | `ProfilePoints` |
| 轨距基准 | rail gauge datum | `RailGaugeDatum` |
| 轨底坡 | rail cant | `rail_cant_radians` |
| 钢轨型面系 | rail profile frame | `RailProfileFrame` |
| 名义钢轨偏移 | nominal rail offset | `nominal_rail_offsets_meters` |
| 方向不平顺角 | alignment angle | — |
| 高低不平顺角 | vertical irregularity angle | — |
| 冲角 | angle of attack | `ContactPoseScalars::yaw_radians` |
| 接触斑 | contact patch | `ContactPatch` |
| 竖向穿透 | vertical penetration | `vertical_penetration_meters` |
| 法向穿透 | normal penetration | `normal_penetration_meters` |
| 等效穿透 | equivalent penetration | `equivalent_penetration_meters` |
| 公法线角 | common-normal angle | `common_normal_angle_radians` |
| 轨面自身坡角 | rail profile slope angle | `rail_profile_slope_angle_radians` |
| 接触坐标系角 | contact-frame angle | `contact_frame_angle_radians` |
| 接触坐标系 | contact frame | `ContactFrame` |
| 蠕滑参考转速 | creepage reference rotation rate | `creep_reference_rotation_rate_radians_per_second` |
| 纵向蠕滑率 | longitudinal creepage | `longitudinal` |
| 横向蠕滑率 | lateral creepage | `lateral` |
| 自旋蠕滑率 | spin creepage | `spin_per_meter` |
| 蠕滑系数 | creepage coefficients | `KalkerCoefficients` |
| 法向力 | normal force | `NormalContactResult` |
| 切向力 | tangential force | `TangentialContactResult` |
| 扳手 | wrench | `SpatialWrench` |
| 广义位置 | generalized position | `q` |
| 广义速度 | generalized velocity | `v` |
| 内变量 | internal variable | `z` |
| 轮胎—路面接触 | tyre-road contact | `TyreRoadContactForcePlan` |
| 松弛长度 | relaxation length | `relaxation_length_meters` |
| 质量矩阵 | mass matrix | `CalcGeneralizedMassMatrix` |
| 逆动力学 | inverse dynamics | `CalcRequiredGeneralizedForces` |
| 前向动力学 | forward dynamics | `CalcGeneralizedVelocityDerivatives` |
| 铰反力 | joint reaction | `JointReaction` |
| 闭链约束 | closed-chain constraint | `MultibodyConstraints` |
| 约束 Jacobian | constraint Jacobian | `ConstraintWorkspace::velocity_jacobian` |
| 乘子 | multiplier | `ConstraintWorkspace::multipliers` |
| 闭合位置 | closed position | `ClosePositions` |
| 相容速度 | compatible velocity | `CloseVelocities` |
| 冗余 | redundancy | `ExamineIndependence` |
| 奇异位置 | singular position | `DescribeSingularPosition` |
| 名义力 | nominal force | `SystemInstance::SetNominalForce` |
| 预载 | preload | `SolvePreload` |
| 数值 Jacobian | numerical Jacobian | `DenseFiniteDifferenceJacobianProvider` |
| 时间积分器 | time integrator | `ContinuousStateAdvancer` |
