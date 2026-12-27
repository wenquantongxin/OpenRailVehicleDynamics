[English](CONTACT_GEOMETRY.en.md)

# 接触几何

本篇说明 ORVD 轮轨接触模型的几何部分：给定位姿归约产生的四个位姿标量，`ContactGeometrySolver::Solve` 返回若干接触斑。每个斑包含位置、穿透、横截面重叠面积、沿轨面的宽度、纵向弦长、局部角度、轮轨曲率与钢轨材料参考点；力、材料与载荷由后续模型处理。核心实现位于 [`contact_geometry.cc`](../../../libs/wheel_rail_contact/src/contact_geometry.cc)。

## 1. 范围

模型依次回答三个问题：

1. 回转车轮在给定摇头下向钢轨横截面呈现什么可见轮廓。
2. 投影轮廓与轨面在哪些横向区间互穿。
3. 每个互穿区间的面积、形心、宽度、法向、曲率和纵向弦长是什么。

模型不计算压力分布、法向力或切向力。不平顺已在上游位姿归约中进入轮轨相对放置。输入位姿见[轮轨位姿归约与不平顺输入](WHEEL_RAIL_POSE_REDUCTION.md)，法向载荷见[法向接触力](NORMAL_CONTACT_FORCE.md)，接触坐标系与蠕滑率见[蠕滑率与接触坐标系](CREEPAGE_AND_CONTACT_FRAME.md)。

## 2. 记号

横截面取钢轨型面系 $`T_\ell`$ 的 $`y`$–$`z`$ 平面：横向坐标为 $`Y`$，竖向坐标 $`Z`$ 向下为正，纵向沿钢轨型面系的 $`x`$ 轴。位姿滚转 $`\varphi`$、位姿摇头 $`\beta`$、位姿横向偏移 $`d_y`$ 与向上为正的竖向抬升 $`d_z^{\uparrow}`$ 沿用共享约定的位姿标量记号，不在下表重列。解码后的平面平移在本篇记为 $`t_y,t_z`$，与位姿标量 $`d_y,d_z^{\uparrow}`$ 不是同一对量。下表给出本篇正文用到的其余记号。

| 记号 | 含义 | 实现量 |
|---|---|---|
| $`\eta`$ | 侧解析后的轮型面横向站位 | 控制节点的 `lateral_meters` |
| $`\eta_i,h_i,h'_i`$ | 车轮控制节点的站位、高度与型面斜率 | `WheelProfileControlNodes` 的三列 |
| $`h(\eta)`$ | 过控制节点的自然三次样条轮面高度 | `wheel_surface_` |
| $`r_0`$ | 标称滚动半径 | `nominal_rolling_radius_meters` |
| $`r(\eta)`$ | 局部滚动半径 $`r_0+h(\eta)`$ | `Projection::Project` 中的 `r` |
| $`\eta_c,r_c,x_c`$ | 形心在轮上的站位、局部滚动半径与纵向坐标 | `wheel_station_meters`、`rolling_radius_meters`、`wheel_longitudinal_meters` |
| $`\tau`$ | 从车轴正下方起算的周向角 | `Projection` 中的 `sine` 即 $`\sin\tau`$ |
| $`t_y,t_z`$ | 标称滚动圆最低点相对钢轨型面基准的横、竖坐标 | `Projection::lateral`、`Projection::vertical` |
| $`z_r(Y)`$ | 钢轨横截面高度，自然三次样条 | `rail_surface_` |
| $`H(Y)`$ | 投影轮廓的单值包络，自然三次样条 | `ContactGeometryWorkspace` 的 `envelope_` |
| $`w_b`$ | 包络分箱宽度 | `envelope_bin_width_meters` |
| $`g(Y)`$ | 轮包络减轨面的竖向互穿 | `FindOverlaps` 中的 `gap` |
| $`\delta_v,\delta_n`$ | 竖向与法向穿透 | `vertical_penetration_meters`、`normal_penetration_meters` |
| $`A`$ | 横截面重叠面积 | `cross_section_area_square_meters` |
| $`W_c,W_a`$ | 互穿区间的横向跨度与沿轨面的宽度 | `chord_width_meters`、`arc_width_meters` |
| $`Y_c,Z_c`$ | 重叠区域的面积形心 | `centroid_lateral_meters`、`centroid_vertical_meters` |
| $`Y_d`$ | 互穿最深处的横坐标 | `Overlap::deepest` |
| $`x_R,Y_R,Z_R`$ | 钢轨材料参考点 `R` 在钢轨型面系中的坐标 | `rail_reference_longitudinal_meters`、`rail_reference_lateral_meters`、`rail_reference_vertical_meters` |
| $`\alpha_r,\alpha,\gamma`$ | 轨面自身坡角、含名义轨底坡的截面坡角、公法线角 | `rail_profile_slope_angle_radians`、`rail_slope_angle_radians`、`common_normal_angle_radians` |
| $`c_r`$ | 接触几何自带的轨底坡幅值常量 | `rail_cant_radians` |
| $`\varsigma`$ | 侧号，右侧 $`+1`$、左侧 $`-1`$ | `WheelSide` 的数学编码 |
| $`L`$ | 最深处的纵向弦长 | `longitudinal_length_meters` |

## 3. 模型

### 3.1 轮面节点、位姿与投影

车轮型面先落成一组控制节点 $`(\eta_i,h_i,h'_i)`$，钢轨型面落成自己的节点，构造见[型面点列与插值](PROFILES_AND_INTERPOLANTS.md)第 3.5 节。两组节点都按该侧横向坐标升序。由它们构造两条自然三次样条：轮面高度 $`h(\eta)`$ 与轨面高度 $`z_r(Y)`$。$`h(\eta)`$ 用于曲率与最深处的局部半径；投影只读节点自身的 $`\eta_i`$、$`h_i`$ 与 $`h'_i`$。未重采样时 $`h'_i`$ 是这条样条的节点斜率；重采样时它来自参数样条两个坐标导数之比。两条样条在节点区间之外都保持端点值为常数。

在轮型面基准系中，回转面点为

```math
\mathbf p_w(\eta,\tau)=
\begin{bmatrix}
r(\eta)\sin\tau
\\ \eta
\\ r(\eta)\cos\tau
\end{bmatrix},
\qquad
r(\eta)=r_0+h(\eta),
```

原点在车轴上，$`\tau=0`$ 对应车轴正下方。位姿偏移先按位姿归约的编码还原为平面平移：

```math
t_y=d_y\cos\varphi+d_z^{\uparrow}\sin\varphi,
\qquad
t_z=d_y\sin\varphi-d_z^{\uparrow}\cos\varphi.
```

该二阶变换是行列式为 $`-1`$ 的自逆反射。按位姿归约篇第 3.5 节的编码，$`(t_y,t_z)`$ 是车轴上的轮型面基准沿轮自身径向下移 $`r_0`$ 所得的点，即标称滚动圆的最低点，在钢轨型面系横截面内的坐标；它不是位姿标量：$`\varphi=0`$ 时 $`t_y=d_y`$、$`t_z=-d_z^{\uparrow}`$，一般位姿下 $`t_y`$ 与 $`d_y`$ 也不相等，本篇不把两者互换。令 $`x_w=r\sin\tau`$、$`z_w=r\cos\tau-r_0`$，经摇头和滚转投影到钢轨型面系的横截面：

```math
\widetilde y=\sin\beta\,x_w+\cos\beta\,\eta,
```

```math
Y=\cos\varphi\,\widetilde y-\sin\varphi\,z_w+t_y,
\qquad
Z=\sin\varphi\,\widetilde y+\cos\varphi\,z_w+t_z.
```

除平移 $`(t_y,t_z)`$ 外，这两式是旋转 $`R_x(\varphi)R_z(\beta)`$ 作用于 $`(x_w,\eta,z_w)^{\mathsf T}`$ 所得的横、竖分量：先绕轮型面系的竖轴转过 $`\beta`$，再绕钢轨纵轴转过 $`\varphi`$。同一旋转给出该点在钢轨型面系中相对轮型面基准的纵向坐标

```math
X=\cos\beta\,x_w-\sin\beta\,\eta .
```

投影沿钢轨型面系的纵轴进行，纵向坐标不进入横截面。

### 3.2 可见轮廓

钢轨在钢轨型面系中是沿纵轴的柱面，车轮是否与它互穿、在哪些横向位置互穿，只取决于车轮沿该纵轴在横截面上的投影。投影区域朝向钢轨一侧的边界称为可见轮廓。

把第 3.1 节的投影看作映射 $`(\eta,\tau)\mapsto(Y,Z)`$。回转面的两个切向量为

```math
\frac{\partial\mathbf p_w}{\partial\eta}=
\begin{bmatrix}h'\sin\tau\\1\\h'\cos\tau\end{bmatrix},
\qquad
\frac{\partial\mathbf p_w}{\partial\tau}=
\begin{bmatrix}r\cos\tau\\0\\-r\sin\tau\end{bmatrix},
```

二者的叉积为 $`-r\,\mathbf n_w`$，其中 $`\mathbf n_w=(\sin\tau,\,-h',\,\cos\tau)^{\mathsf T}`$ 沿回转面的外法向。映射的 Jacobi 行列式等于旋转后叉积的纵向分量；绕纵轴的滚转不改变纵向分量，于是

```math
\frac{\partial(Y,Z)}{\partial(\eta,\tau)}
=-r\left(\cos\beta\sin\tau+\sin\beta\,h'\right).
```

行列式不为零处映射局部可逆，这样的点落在投影区域的内部。投影区域的边界因此只能来自行列式为零的点或型面的两端。行列式为零就是回转面法向与钢轨纵向正交，由此得到可见轮廓条件

```math
\sin\tau_s=-\tan\beta\,h'(\eta).
```

该条件不含滚转。它在一个滚动圆上有 $`\tau_s`$ 与 $`\pi-\tau_s`$ 两个解，朝向钢轨的下半圆取 $`\cos\tau_s\ge0`$ 的一个。实现只在控制节点上使用这一条件，并把它延拓到全部有限姿态：

```math
\sin\tau_s(\eta_i)=
\mathop{\mathrm{clamp}}\!\left(-\tan\beta\,h'_i,-1,1\right),
\qquad
\cos\tau_s=\sqrt{1-\sin^2\tau_s}.
```

当 $`\beta=0`$ 时，$`\tau_s=0`$，可见轮廓就是最低周向位置上的轮型面。非零摇头使有坡度的型面点沿周向移动，同时改变投影的 $`Y`$ 与 $`Z`$。若 $`|\tan\beta\,h'_i|>1`$，夹制取 $`\sin\tau_s=\pm1`$；这是选择周向边界方向的数值延拓，不再是法向正交方程的实根。

每个控制节点由此得到一个投影点 $`(Y_i,Z_i)`$。可见轮廓的采样密度就是控制节点的密度，没有另设的轮廓采样数。

### 3.3 投影后的平滑与分箱包络

车轮经过重采样时，投影点列先作一次平滑：把投影点当作均匀三次 B 样条的控制顶点，内部各点换成曲线在对应节点处的值，

```math
(Y_i,Z_i)\leftarrow\frac{(Y_{i-1},Z_{i-1})+4\,(Y_i,Z_i)+(Y_{i+1},Z_{i+1})}{6},
\qquad 1\le i\le n-2,
```

右端各量取平滑之前的值，首末两点不变。平滑放在投影之后：先平滑子午线再投影，会在非零摇头下改变可见轮廓。未重采样的车轮不作这一步。

投影点列可能因摇头和滚转而在 $`Y`$ 方向折叠，不再是单值函数。点列按 $`Y`$ 升序排列后，以宽度 $`w_b`$ 分箱：

```math
k(Y)=\left\lfloor\frac{Y-Y_{\min}}{w_b}\right\rfloor .
```

每个非空的箱只保留 $`Z`$ 最大的投影点，即最外层、能够接触钢轨的分支；$`Z`$ 相同时取先出现的一点。保留的是点本身的 $`(Y_i,Z_i)`$，不是箱中心；$`w_b`$ 是折叠竞争尺度，不是重新采样步长。保留下来的点不足两个时，该位姿没有接触斑。

包络 $`H(Y)`$ 是过保留点的自然三次样条，段多项式的形式与节点斜率的解法见[型面点列与插值](PROFILES_AND_INTERPOLANTS.md)第 3.2 节。它随位姿变化，每次求解重新拟合。

### 3.4 互穿区间

在轮包络与轨面共同覆盖的区间上，竖向互穿为

```math
g(Y)=H(Y)-z_r(Y).
```

接触的判据是 $`g(Y)>0`$，没有间隙阈值。每个使 $`g>0`$ 的极大连通区间是一个接触斑；相邻区间不合并。以未变形型面的几何互穿确定接触区域，是虚拟穿透类近似接触方法的出发点，综述见 [Piotrowski 与 Chollet](https://doi.org/10.1080/00423110500141144)。

求这些区间时，两条样条的节点把共同区间分成若干小段，每一小段上 $`H`$ 与 $`z_r`$ 各是一个三次多项式，$`g`$ 也是三次多项式。记小段 $`[a,b]`$ 的长度为 $`\Delta`$，局部参数为 $`t=(Y-a)/\Delta`$，两端的值与导数为 $`g_a,g_b,g'_a,g'_b`$。$`g`$ 在 Bernstein 基下写作

```math
g=\sum_{k=0}^{3}b_k\binom{3}{k}t^k(1-t)^{3-k},
\qquad
(b_0,b_1,b_2,b_3)=\left(g_a,\ g_a+\frac{\Delta g'_a}{3},\ g_b-\frac{\Delta g'_b}{3},\ g_b\right).
```

四个基函数在 $`[0,1]`$ 上非负且和为一，$`g`$ 的值因此是四个系数的凸组合，夹在其中最小者与最大者之间；这是 Bernstein 形式的[凸包性质](https://doi.org/10.1016/j.cagd.2012.03.001)。四个系数都不为正时，$`g`$ 在整个小段上不为正，该小段直接越过。这只是充分条件：有系数为正并不表示小段上有互穿，这时按下述方式逐段判别。

令 $`u=\Delta g'_a`$、$`v=\Delta g'_b`$，则

```math
g=c_3t^3+c_2t^2+u\,t+g_a,
\qquad
c_3=u+v-2(g_b-g_a),
\qquad
c_2=3(g_b-g_a)-2u-v,
```

驻点满足二次方程 $`3c_3t^2+2c_2t+u=0`$。$`c_3\ne0`$ 时，判别式 $`D=c_2^2-3c_3u`$ 不为正则 $`g`$ 在小段上单调，没有极值点；$`D>0`$ 则两个根取作

```math
t_1=\frac{q}{3c_3},
\qquad
t_2=\frac{u}{q},
\qquad
q=-c_2-\mathop{\mathrm{sgn}}(c_2)\sqrt{D},
```

其中 $`c_2=0`$ 时 $`\mathop{\mathrm{sgn}}`$ 取正。第二个根由两根之积 $`u/(3c_3)`$ 得到，避免相近两数相减。$`c_3=0`$ 时 $`g`$ 至多是二次的，$`c_2\ne0`$ 时唯一的驻点是 $`t=-u/(2c_2)`$。只取落在 $`(0,1)`$ 内的根；它们是 $`g`$ 在小段内部的极值点，把小段分成至多三个单调区间。此后在极值点与右端依次检查符号：

- $`g`$ 由非正变为正时，在这一单调区间内二分，得到互穿区间的左边缘；
- $`g`$ 由正变为非正时，同样二分得到右边缘，一个接触斑至此完成。

$`g`$ 在单调区间上至多变号一次，两端一正一非正时恰有一处变号。某一端的 $`g`$ 恰为零时边缘就取这一端；否则二分始终把变号处括在区间内，到区间两端成为相邻的浮点数或中点处 $`g`$ 恰为零时停止。边缘因此定到浮点分辨率，没有另设的容差或迭代上限。

极值点与节点上的 $`g`$ 值同时用来更新该区间的最大互穿 $`\delta_v`$ 及其位置 $`Y_d`$。$`g`$ 连续且分段三次，它在一个互穿区间上的最大值只能在某一小段内部的驻点、或小段的端点上取得；这些点都被检查，因此 $`\delta_v`$ 是 $`g`$ 在该区间上的最大值，不是采样近似。完全落在两个相邻节点之间、两端都不互穿的窄接触也不会漏过：小段上有 $`g>0`$ 的点时必有一个 Bernstein 系数为正，小段不被越过；$`g`$ 在两端非正而在内部取正值时，必有一个取正值的内部极大点。

互穿区间延伸到共同覆盖区的端点时，端点本身就是它的边缘。包络与轨面没有共同覆盖区时，该位姿没有接触斑。

### 3.5 面积、形心与宽度

在互穿区间 $`[Y_a,Y_b]`$ 上定义

```math
A=\int_{Y_a}^{Y_b}g\,dY,
\qquad
S_y=\int_{Y_a}^{Y_b}Y\,g\,dY,
\qquad
S_z=\int_{Y_a}^{Y_b}\frac{H^2-z_r^2}{2}\,dY,
```

```math
Y_c=\frac{S_y}{A},
\qquad
Z_c=\frac{S_z}{A}.
```

$`A`$ 是横截面重叠面积，$`S_y,S_z`$ 是重叠区域的面积静矩，$`(Y_c,Z_c)`$ 是其面积形心；$`Z_c`$ 等于两条曲线的中线高度 $`(H+z_r)/2`$ 以 $`g`$ 为权的平均。互穿区间被两条样条的节点切成若干片 $`[a_k,b_k]`$，每一片上 $`H`$ 与 $`z_r`$ 各是单个三次多项式。三个积分逐片用四点 Gauss–Legendre 求积：记片的中点为 $`m_k=(a_k+b_k)/2`$、半长为 $`\lambda_k=(b_k-a_k)/2`$、被积函数为 $`f`$，求积节点与权为 $`\xi_j`$、$`w_j`$，则

```math
\int_{a_k}^{b_k}f\,dY\approx
\lambda_k\sum_{j=1}^{2}w_j\left[f(m_k-\lambda_k\xi_j)+f(m_k+\lambda_k\xi_j)\right],
```

```math
\xi_{1,2}=\sqrt{\frac37\mp\frac27\sqrt{\frac65}},
\qquad
w_{1,2}=\frac{18\pm\sqrt{30}}{36}.
```

$`n`$ 点 Gauss 规则对次数不超过 $`2n-1`$ 的多项式精确（[DLMF §3.5(v)](https://dlmf.nist.gov/3.5#v)），四点规则因此精确到七次。三个被积函数在每一片上分别是三次、四次与六次多项式，求积又逐片进行、不跨越节点，所得结果除舍入与边缘的浮点分辨率外，就是两条样条之间区域的面积与静矩。

横向跨度与沿轨面的宽度为

```math
W_c=Y_b-Y_a,
\qquad
W_a=\sum_k\left(b_k-a_k\right)\sqrt{1+z_r'(m_k)^2},
```

求和遍历同一组片：每一片的横向长度按其中点处的轨面斜率折算到轨面上。这是轨面弧长 $`\int_{Y_a}^{Y_b}\sqrt{1+z_r'^2}\,dY`$ 的逐片中点求积，误差是片长的二阶量。$`W_a`$ 是法向力律使用的宽度。面积不为正的区间不产出接触斑。

### 3.6 角度、轮上位置与曲率

定义形心处的轨面自身坡角、含名义轨底坡的截面坡角与公法线角：

```math
\alpha_r=\arctan z_r'(Y_c),
\qquad
\alpha=\alpha_r-\varsigma c_r,
\qquad
\gamma=\alpha_r-\varphi,
```

其中 $`\varsigma=+1`$ 表示右侧、$`\varsigma=-1`$ 表示左侧。$`\alpha_r`$ 是轨面在钢轨型面系内的坡角，接触坐标系由它与钢轨型面系的空间姿态合成，见[蠕滑率与接触坐标系](CREEPAGE_AND_CONTACT_FRAME.md)。$`\alpha`$ 在 $`\alpha_r`$ 上叠加名义轨底坡，只作为报告量，不参与任何力的计算；$`c_r`$ 是接触几何自带的轨底坡幅值常量，与钢轨铺设所用的轨底坡幅值 $`\phi_c`$ 是两个各自独立给定的常量。$`\gamma`$ 是轨面法向相对轮型面轴系的倾角：位姿滚转已含钢轨姿态，因此不再加入轨底坡。

形心在轮上的位置由包络上横坐标为 $`Y_c`$ 的点 $`(Y_c,H(Y_c))`$ 恢复，分两步。第一步消去平移与滚转：

```math
\widetilde y_c=\cos\varphi\,(Y_c-t_y)+\sin\varphi\,(H(Y_c)-t_z),
\qquad
\rho_c=r_0-\sin\varphi\,(Y_c-t_y)+\cos\varphi\,(H(Y_c)-t_z).
```

这一步是第 3.1 节中滚转与平移的精确逆。若该点是回转面上 $`(\eta,\tau)`$ 处一点的投影，则

```math
\widetilde y_c=\sin\beta\,r\sin\tau+\cos\beta\,\eta,
\qquad
\rho_c=r\cos\tau,
```

$`\rho_c`$ 是该点到车轴的径向距离在车轴正下方方向上的分量。周向角 $`\tau`$ 已知时，这两式的精确解是 $`r=\rho_c/\cos\tau`$ 与 $`\eta=(\widetilde y_c-\sin\beta\,\rho_c\tan\tau)/\cos\beta`$。

第二步需要周向角，而包络不保存各点的周向角。模型由公法线角估计它：在可见轮廓条件中以 $`\tan\gamma`$ 代替型面斜率，

```math
\sin\tau_c=-\tan\beta\,\tan\gamma ,
```

并取轮站位、局部滚动半径与轮上的纵向坐标为

```math
\eta_c=\frac{\widetilde y_c-\sin\beta\,\sin\tau_c\,\rho_c}{\cos\beta},
\qquad
r_c=\frac{\rho_c}{\sqrt{1-\sin^2\tau_c}},
\qquad
x_c=-\sin\beta\,\tan\gamma\;r_c .
```

第二步是轮上位置的局部近似恢复，不是投影的逆。它含四处近似：

1. 包络点自身的周向角由该处的轮面斜率经可见轮廓条件决定，模型改用 $`Y_c`$ 处轨面法向给出的 $`\gamma`$。轮、轨两条曲线的切线在 $`g'=0`$ 处平行，例如区间内部的互穿最深处；形心一般不是这样的点。
2. 轮面与轨面的法向平行，是指旋转后的回转面外法向 $`R_x(\varphi)R_z(\beta)\,\mathbf n_w`$ 与轨面法向 $`(0,-\sin\alpha_r,\cos\alpha_r)^{\mathsf T}`$ 同向。纵向分量为零就是可见轮廓条件；再令横、竖分量之比与轨面法向一致并消去 $`h'`$，得 $`\tan\tau=-\sin\beta\tan\gamma`$，相应的型面斜率是 $`h'=\cos\beta\cos\tau\tan\gamma`$。$`\tau_c`$ 的式子以 $`\tan\gamma`$ 代替这个 $`h'`$；$`\tau_c`$ 与 $`\tan\tau=-\sin\beta\tan\gamma`$ 的解相差 $`-\beta^3\tan\gamma/(2\cos^2\gamma)`$ 及更高阶的量。
3. $`\eta_c`$ 的摇头项用 $`\rho_c\sin\tau_c`$，精确解用 $`\rho_c\tan\tau_c=r_c\sin\tau_c`$；$`\eta_c`$ 因此与同一 $`\tau_c`$ 下的精确解相差 $`\tan\beta\,\rho_c\,(\tan\tau_c-\sin\tau_c)`$，是 $`\beta`$ 的四阶量。$`r_c=\rho_c/\cos\tau_c`$ 与精确解同形。
4. 回转面上的点在轮型面系中的纵向坐标是 $`r\sin\tau`$。由 $`-\sin\beta\tan\gamma=\cos\beta\sin\tau_c`$ 得 $`x_c=\cos\beta\,r_c\sin\tau_c`$，比 $`r_c\sin\tau_c`$ 多一个因子 $`\cos\beta`$。

$`\beta=0`$ 时 $`\tau_c=0`$，第二步化为 $`\eta_c=\widetilde y_c`$、$`r_c=\rho_c`$、$`x_c=0`$，对包络点是精确的。

轮轨曲率均按平面曲线公式计算：

```math
\kappa=\frac{z''}{(1+z'^2)^{3/2}}.
```

轮侧在 $`\eta_c`$ 对 $`h`$ 求导，轨侧在 $`Y_c`$ 对 $`z_r`$ 求导。二者属于各自型面坐标，不应被解释为同一全局曲率分量。

### 3.7 钢轨材料参考点

接触斑携带一个未变形轨面上的材料参考点 `R`，后续在这一点上形成两体速度，也在这一点上施加接触力。它在钢轨型面系中的坐标为

```math
x_R=\cos\beta\,x_c-\sin\beta\left[\cos\varphi\,\eta_c-\sin\varphi\,(r_c-r_0)\right],
\qquad
Y_R=Y_c,
\qquad
Z_R=z_r(Y_c).
```

横坐标取重叠区域形心的横坐标，竖坐标直接取该处未变形轨面的高度：`R` 是钢轨参考点，不是轮面点，也不是压力形心。

纵向坐标来自形心在轮上的位置。$`x_R`$ 的第一项是轮上纵向坐标 $`x_c`$ 沿钢轨纵向的分量；方括号内是轮站位 $`\eta_c`$ 与径向偏移 $`r_c-r_0`$ 按位姿滚转合成的横向量，乘以 $`\sin\beta`$ 后给出摇头带来的纵向偏移。整个式子是把点 $`(x_c,\eta_c,r_c-r_0)^{\mathsf T}`$ 先绕纵轴滚转 $`\varphi`$、再绕钢轨型面系的竖轴转过 $`\beta`$ 所得的纵向分量。第 3.1 节的投影次序相反，给出的纵向坐标是 $`X=\cos\beta\,r\sin\tau-\sin\beta\,\eta`$。两者精确到角度的一阶：第一项以 $`x_c`$ 代替 $`r\sin\tau`$（第 3.6 节第 4 条），第二项相差 $`\sin\beta\,[(1-\cos\varphi)\,\eta_c+\sin\varphi\,(r_c-r_0)]`$。

位姿标量不含轮型面基准的纵向坐标 $`c_x`$，见[轮轨位姿归约与不平顺输入](WHEEL_RAIL_POSE_REDUCTION.md)第 3.5 节。$`x_R`$ 因此是相对于过轮型面基准、平行于钢轨横截面的平面的纵向偏移，并直接用作钢轨型面系中的纵向坐标。采用型面坐标约定并完成截面站位的迭代时（同篇第 3.7 节），$`c_x`$ 在容差以内，两者一致；轨道站位约定没有这一保证，两者相差 $`c_x`$。

### 3.8 纵向弦长

纵向尺度取互穿最深处的一条弦，由闭式给出。几何依据是在最深处把钢轨换成它的切平面，把车轮换成过该处轮站位的滚动圆。

在 $`Y_d`$ 处取轨面斜率 $`s_d=z_r'(Y_d)`$ 与公法线角 $`\gamma_d=\arctan s_d-\varphi`$。对包络点 $`(Y_d,H(Y_d))`$ 按第 3.6 节的两步、以 $`\gamma_d`$ 代替 $`\gamma`$，得到该处的轮站位 $`\eta_d`$；局部滚动半径取轮面样条的值 $`r_d=r_0+h(\eta_d)`$。

$`Y_d`$ 处的切平面含钢轨纵向，它在横截面内的迹是过 $`(Y_d,z_r(Y_d))`$、斜率为 $`s_d`$ 的切线；包络点在切点正下方 $`\delta_v`$ 处。包络点到切线的法向距离，以及从包络点沿轮自身径向 $`(\sin\varphi,-\cos\varphi)`$ 朝车轴退回到切线的距离，分别是

```math
\delta_n=\frac{\delta_v}{\sqrt{1+s_d^2}},
\qquad
d_w=\frac{\delta_v}{\cos\varphi+s_d\sin\varphi}=\frac{\delta_n}{\cos\gamma_d}.
```

后一式来自退回 $`d_w`$ 后的点 $`(Y_d+d_w\sin\varphi,\ z_r(Y_d)+\delta_v-d_w\cos\varphi)`$ 落在切线上的条件 $`\delta_v-d_w\cos\varphi=s_d\,d_w\sin\varphi`$。

$`\beta=0`$ 时滚动圆所在的平面含钢轨纵向。切平面在这个平面内截出一条平行于纵向、到圆心距离为 $`r_d-d_w`$ 的直线，圆被它截下的弦长为 $`2\sqrt{r_d^2-(r_d-d_w)^2}=2\sqrt{2r_dd_w-d_w^2}`$。模型取

```math
L=2\sqrt{2\,r_d\,d_w-\delta_n^{\,2}} ,
```

二次项用 $`\delta_n`$ 而不是 $`d_w`$：根号内比圆弦的多出 $`d_w^2\sin^2\gamma_d`$，$`L`$ 的相对差约为 $`d_w\sin^2\gamma_d/(4r_d)`$。

$`L`$ 的式子不含摇头。$`\beta\ne0`$ 时，同一个滚动圆被切平面截下的弦在钢轨纵向上的跨度为

```math
L_\beta=2\cos\beta\cos\tau_d\sqrt{2\,r_d\,d-d^2},
\qquad
\tan\tau_d=-\sin\beta\tan\gamma_d,
\qquad
d=\frac{\delta_n}{\sqrt{\cos^2\gamma_d+\sin^2\beta\sin^2\gamma_d}}.
```

推导如下：滚动圆上周向角为 $`\tau`$ 的点沿轨面法向的深度，随 $`\tau`$ 变化的部分是 $`r_d\,(\cos\gamma_d\cos\tau-\sin\beta\sin\gamma_d\sin\tau)`$，在 $`\tau_d`$ 处最大。对光滑的回转面与柱面轨面，互穿在区间内部的最深处两个面的法向平行，这个最大深度就是 $`\delta_n`$；模型求最深处所用的是经取样、平滑与样条重建的包络，$`g'=0`$ 直接保证的只是两条重建曲线在该处切线平行。两个离面点关于 $`\tau_d`$ 对称，$`d`$ 是这条弦在滚动圆平面内的矢高，两点的纵向坐标 $`X=\cos\beta\,r_d\sin\tau-\sin\beta\,\eta_d`$ 之差即 $`L_\beta`$。$`\beta=0`$ 时 $`d=d_w`$，$`L_\beta`$ 就是上面的圆弦。

浅接触、小摇头时，在固定的 $`\gamma_d`$ 下对 $`d_w/r_d`$ 与 $`\beta`$ 联合展开，

```math
\frac{L-L_\beta}{L_\beta}
=\frac{d_w}{4r_d}\sin^2\gamma_d
+\beta^2\left(\frac12+\frac34\tan^2\gamma_d\right)
+O\!\left(\frac{d_w^2}{r_d^2}+\beta^2\frac{d_w}{r_d}+\beta^4\right).
```

第一项来自二次项中的 $`\delta_n`$，摇头为零时也存在；第二项是摇头引起的附加差。两项都不为负，在这一阶近似下 $`L`$ 不小于 $`L_\beta`$。

弦取在最深处轮站位 $`\eta_d`$ 的滚动圆上：它只反映这一个站位的半径与穿透，不是互穿区间内各站位弦长的最大值，也不一定经过重叠区域的形心。$`d_w`$ 为正要求 $`\cos\varphi+s_d\sin\varphi>0`$，即 $`|\gamma_d|<\pi/2`$；根号内还须为正。

### 3.9 形心、最深处与参考点

一个接触斑有三个不同的代表点，各量在哪一点取值如下。

| 点 | 定义 | 在该点取值或由它确定的量 |
|---|---|---|
| 重叠区域的面积形心 $`(Y_c,Z_c)`$ | 两条样条之间重叠区域的面积静矩除以面积，第 3.5 节 | 在 $`Y_c`$ 处取 $`\alpha_r,\alpha,\gamma`$ 与轨面曲率，由包络点 $`(Y_c,H(Y_c))`$ 恢复 $`\eta_c,r_c,x_c`$ 并取轮面曲率；$`Z_c`$ 只作报告 |
| 互穿最深处 $`Y_d`$ | $`g`$ 在互穿区间上的最大值点，第 3.4 节 | $`\delta_v=g(Y_d)`$、$`\delta_n`$ 与纵向弦长 $`L`$ |
| 钢轨材料参考点 `R` | 未变形轨面上的点 $`(x_R,Y_c,z_r(Y_c))`$，第 3.7 节 | 轮轨相对速度在这一点上形成，接触力作用在这一点上并关于它取矩，见[单轮接触模型组装与成对扳手](CONTACT_MODEL_ASSEMBLY_AND_WRENCH.md) |

$`Y_d`$ 与 $`Y_c`$ 一般不重合；重叠区域关于过 $`Y_d`$ 的竖线对称时二者相同。`R` 与形心的横坐标相同、竖坐标不同：$`Z_R`$ 在未变形轨面上，$`Z_c`$ 是重叠区域内各点竖坐标的面积平均。`R` 是载荷的参考点；它不是压力分布的形心，模型也不计算压力分布。

## 4. 算法结构

`ContactGeometrySolver::Solve` 的主要顺序为：

1. 解码位姿偏移，把各控制节点按可见轮廓条件投影到钢轨横截面。
2. 车轮经过重采样时，对投影点列作一次 B 样条节点值平滑。
3. 按横向位置排序并分箱，保留每箱最外层的点，对保留点拟合自然三次样条包络。
4. 沿包络与轨面两条样条的节点扫描共同区间，逐段判别并定出互穿区间的边缘、最大互穿及其位置。
5. 在同一趟扫描中，对每个互穿区间逐片求面积与两个静矩，累加沿轨面的宽度。
6. 由形心求角度、轮站位、局部半径、曲率与钢轨材料参考点，由最深处求法向穿透与纵向弦长。

构造时一次完成的工作是两组控制节点的铺设与两条型面样条的拟合。若控制节点数为 $`n_w`$、包络节点数为 $`n_e`$、轨节点数为 $`n_r`$，一次求解的工作量由投影 $`O(n_w)`$、排序（点列尚未有序时 $`O(n_w\log n_w)`$）、包络拟合 $`O(n_e)`$ 与节点扫描 $`O(n_e+n_r)`$ 构成；每个符号变化另加一次到浮点分辨率的二分。

接触斑按互穿区间的扫描次序输出，即按横坐标升序。

## 5. 离散近似、非光滑性与适用条件

- 钢轨在一个接触斑的范围内按沿钢轨型面系纵轴的柱面处理：投影沿这一纵轴进行，钢轨截面的位置与姿态沿纵向的变化不进入接触几何。
- 可见轮廓只在控制节点上取样，条件中的型面斜率取节点值；窄于节点间距的型面特征可能被漏过。
- 法向正交形式要求 $`|\tan\beta\,h'_i|\leq1`$；超出时采用 $`\sin\tau_s=\pm1`$ 的夹制延拓。
- 形心在轮上的位置（第 3.6 节第二步）在 $`\beta=0`$ 时对包络点精确；参考点的纵向坐标（第 3.7 节）是相对轮型面基准的纵向偏移，在 $`\beta=0`$ 时同样精确。$`\beta\ne0`$ 时两者都是局部近似，各处近似的阶见这两节。形心处的周向角不作夹制，局部滚动半径要求 $`|\tan\beta\tan\gamma|<1`$。
- 重采样车轮的平滑把每个内部投影点移动其二阶差分的六分之一；投影点沿轮廓近似等弧长分布时，节点间距为 $`\Delta s`$、曲率为 $`\kappa`$ 处的投影轮廓因此向曲率中心移动约 $`\kappa\,\Delta s^2/6`$。
- 分箱以 $`w_b`$ 判定投影分支之间的横向竞争；改变 $`w_b`$ 会改变折叠分支的选择，也改变包络的节点。落入同一箱的投影点不论是否来自折叠都只保留一个，投影点的横向间距小于 $`w_b`$ 时包络节点因此变稀。
- 包络是过保留点的自然三次样条，不作保形限斜；互穿的边缘、面积与最大值都按这条样条与轨面样条计算，对两条样条而言是精确的，对真实回转面而言受节点密度与平滑限制。
- 接触以 $`g>0`$ 判定。位姿连续变化时，一个互穿区间可以出现、消失、分裂为两个或由两个并成一个，接触斑数随之跳变，逐斑量在该处不连续。
- 分箱胜者的更替与最深点位置的切换同样引入分段结构。
- 每个位姿至多输出 16 个接触斑；超出时按扫描次序保留前 16 个。
- 轮轨曲率要求局部一阶、二阶导数及曲率分母有意义。近尖点、近竖直切线或非光滑测量型面会使局部曲率成为不稳定描述。
- 纵向弦长是最深处的闭式估计：以切平面代替轨面、以一个滚动圆代替轮面，且不含摇头，见第 3.8 节。$`\cos\varphi+s_d\sin\varphi\le0`$ 或根号内不为正时它不是有限正数；法向力律拒绝长度非有限或非正的斑。
- 模型把接触斑描述为横截面重叠区间与一条纵向弦的组合，不求解三维弹性自由边界；法向和切向模型据此再构造等效接触尺度。

## 6. 实现映射

| 理论对象 | 主要实现 |
|---|---|
| 自然三次样条的值、导数与逐段多项式 | [natural_cubic_spline.cc](../../../libs/wheel_rail_contact/src/natural_cubic_spline.cc) |
| 车轮与钢轨控制节点的侧解析与重采样 | [wheel_profile_preprocessing.cc](../../../libs/wheel_rail_contact/src/wheel_profile_preprocessing.cc) |
| 位姿解码、投影、滚转的消去与轮上位置的恢复 | [contact_geometry.cc](../../../libs/wheel_rail_contact/src/contact_geometry.cc) 中的 `Projection`：`Project` 与 `SectionAt` |
| 投影后的平滑与分箱包络 | 同一文件中的 `SmoothOutline`、`MakeEnvelope` |
| 互穿区间的扫描、边缘二分与求积 | 同一文件中的 `FindOverlaps`、`Edge`、`Overlap::Integrate`；极值点见 [profile_geometry_internal.h](../../../libs/wheel_rail_contact/src/profile_geometry_internal.h) 的 `ForEachExtremum` |
| 角度、轮上位置、曲率、参考点与纵向弦长 | 同一文件中的 `MakePatch` |
| 几何输入位姿 | [wheel_rail_pose.cc](../../../libs/wheel_rail_contact/src/wheel_rail_pose.cc) |
| 参考点、轨面自身坡角与局部滚动半径的消费 | [wheel_rail_contact_model.cc](../../../libs/wheel_rail_contact/src/wheel_rail_contact_model.cc) 的 `WheelRailContactModel::Evaluate` |
| 面积、沿轨面宽度与纵向弦长的法向消费 | [normal_contact_force.cc](../../../libs/wheel_rail_contact/src/normal_contact_force.cc) |
