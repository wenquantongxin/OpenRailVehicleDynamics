[English](PROFILES_AND_INTERPOLANTS.en.md)

# 型面点列与插值

本篇说明 ORVD 轮轨接触层把一条测量型面变成可求值曲面所经过的数学步骤：点列的侧解析、两种分段三次插值、型面弧长求积与反查、型面按累积弦长的重采样，以及从钢轨型面形状导出的轨距基准。每个公式要么直接对应源码中的计算，要么给出该计算依据的定义；最后以一张紧凑映射表连接理论对象与实现位置。

## 1. 范围

本篇覆盖 `orvd::wheel_rail_contact` 中承载上述数学对象的六个实现单元：`ProfilePoints` 与 `SideResolvedProfile`、`NaturalCubicSpline`、`MonotoneCubicInterpolant`、型面弧长算法、`WheelProfilePreprocessing` 和 `ComputeRailGaugeDatum`。讨论终止于接触几何与位姿归约所消费的三类量：车轮与钢轨的控制节点、建在节点上的自然三次样条和每根钢轨的轨距基准；不展开文件格式、配置项或接口清单。

本篇明确不做以下内容。接触几何如何把车轮节点投影、分箱、取包络并求出互穿区间与接触斑，属于 [`CONTACT_GEOMETRY.md`](CONTACT_GEOMETRY.md)；钢轨截面的放置如何消费轨距基准，属于 [`WHEEL_RAIL_POSE_REDUCTION.md`](WHEEL_RAIL_POSE_REDUCTION.md)；法向力、蠕滑率、Kalker 系数与 FASTSIM 各有自己的文档。轨道不平顺序列的插值也不属于型面，见 [`TRACK_IRREGULARITY_SPECTRA.md`](../track_irregularity_spectra/TRACK_IRREGULARITY_SPECTRA.md)。

实现中的理论数据流是：作者点列先解析到物理右侧；车轮与钢轨各有一个重采样步长，步长为零时保留作者节点，步长为正时两个坐标沿累积弦长参数各拟合一条自然三次样条并按等参数间隔重新取点；左侧节点是右侧节点的镜像。接触几何在两组节点上各建一条 `NaturalCubicSpline`，车轮另取每个节点上的型面斜率。钢轨作者点列另经滚转和规定深度的测量水平得到 `RailGaugeDatum`。接触几何与位姿归约此后消费这些派生表示，而不再直接查询作者点列。

`MonotoneCubicInterpolant` 与型面弧长算法是这一层的独立数学单元；上述型面数据流不经过它们。

## 2. 记号

坐标系、左右侧与正号沿用[坐标与记号约定](../CONVENTIONS_AND_NOTATION.md)第 2.3 节：型面坐标是型面自身坐标系中的米，横向跨越轨道，竖向向下为正；`WheelSide::kRight` 保留资产书写的符号，`WheelSide::kLeft` 是镜像。侧号 $`\varsigma`$、轨底坡幅值 $`\phi_c`$ 与按侧带符号的轨底坡滚转 $`\phi_r`$ 也在该节登记，本篇沿用不另立。下表列出本篇所用记号。

| 记号 | 含义 | 代码对应 |
|---|---|---|
| $`y`$、$`z`$ | 型面横坐标与竖坐标，单位 m，竖向向下为正 | `lateral_meters`、`vertical_meters` |
| $`n`$，$`y_0\lt y_1\lt\cdots\lt y_{n-1}`$，$`z_i`$ | 节点个数、严格递增的节点与节点值 | `knots`、`values` |
| $`h_i=y_{i+1}-y_i`$ | 第 $`i`$ 个节点区间的宽度 | `spacings` |
| $`\delta_i=(z_{i+1}-z_i)/h_i`$ | 第 $`i`$ 个区间的割线斜率 | `secants` |
| $`m_i`$ | 节点一阶导，即节点斜率 | `nodal_slopes` |
| $`\mu_i`$ | 节点二阶导，即矩 | `moments` |
| $`t=(y-y_i)/h_i`$ | 段内局部参数 | `local_parameter` |
| $`\varsigma`$ | 侧号，右侧 $`+1`$、左侧 $`-1`$ | `ResolveForSide` 中的 `sign` |
| $`\sigma(a,b)`$、$`\Sigma_j`$ | 区间弧长、各节点处的累积弧长 | `IntegrateProfileArcLength`、`cumulative` |
| $`u`$，$`u_i`$ | 累积弦长参数及其在作者点上的值 | `ChordParameters` |
| $`\Delta`$ | 重采样步长 | 车轮为 `equal_arc_length_rescan_step_meters`，钢轨为 `rail_profile_rescan_step_meters` |
| $`\hat L`$、$`N`$ | 型面长度的估计与重采样的段数 | `total_arc_length_meters`、`segments` |
| $`G`$、$`d_g`$、$`\phi_c`$、$`\phi_r`$ | 轨距、轨距测量深度、轨底坡幅值、按侧带符号的轨底坡滚转 | `track_gauge_meters`、`gauge_measuring_depth_meters`、`rail_cant_radians`、`roll_radians` |
| $`\tilde y(u)`$、$`\tilde z(u)`$ | 滚转后的型面坐标及其参数样条 | `LayRailProfile` 中的 `y`、`z` |

## 3. 模型

### 3.1 点列、角色与侧解析

型面就是点列。`ProfilePoints` 持有作者写下的点列，顺序与符号完全保留，连同角色 `ProfileRole`（`kWheel` 或 `kRail`）和标识符。角色决定可施加的几何运算：车轮与钢轨的节点铺设各自只接受对应角色的型面，轨距基准定义在钢轨型面上，接触几何也区分轮面与轨面。型面本身不携带站位、左右侧或车辆信息。

点列的数学前提是两列长度相同、点数不少于两个且每个坐标都有限，并且横坐标沿作者顺序严格朝一个方向单调，升序或降序均可。不能先把折返点列排序后再解释，因为排序会把原来不同的几何折线改造成另一条曲面；重复横坐标也使 $`z(y)`$ 不再单值。这一前提意味着模型不能表达横向有倒扣的形状（见第 6 节）。

`ResolveForSide(side)` 产生 `SideResolvedProfile`：按有符号横坐标升序排列的同一组点。以 $`\pi`$ 记按 $`\varsigma\,y`$ 升序的排列，

```math
y^{(\varsigma)}_i=\varsigma\,y_{\pi(i)},\qquad z^{(\varsigma)}_i=z_{\pi(i)},\qquad \varsigma=\begin{cases}+1,&\texttt{kRight}\\ -1,&\texttt{kLeft}\end{cases}
```

对应 `ResolveForSide` 中 `sign * lateral_meters_[order[index]]`。右侧只可能改变顺序，不改变任何符号；左侧把横坐标取反后再升序。轨型系横轴指向右侧是这一约定的依据。以横坐标为自变量的插值器都建在侧解析点列上，从不直接建在作者点列上，因为这类插值器需要严格递增的横坐标，而作者点列不被要求具备。

节点铺设总在物理右侧进行，再把结果镜像到左侧（第 3.5 节）。两侧因此共享同一组节点：左侧的每个节点都是右侧某个节点的镜像，左右两组节点在数值上严格对称。

### 3.2 自然三次样条

`NaturalCubicSpline` 是型面曲面的基础表示；三次样条插值及其自然边界条件的一般论述见 [de Boor 的《A Practical Guide to Splines》](https://link.springer.com/book/9780387953663)。每一段是局部参数 $`t=(y-y_i)/h_i`$ 上的三次多项式，以缩放 Hermite 形式存储：

```math
p_i(t)=c_{0,i}+c_{1,i}\,t+c_{2,i}\,t^{2}+c_{3,i}\,t^{3},\qquad t=\frac{y-y_i}{h_i}\in[0,1]
```

```math
\begin{aligned}
c_{0,i}&=z_i,
\\ c_{1,i}&=h_i\,m_i,
\\ c_{2,i}&=-3z_i+3z_{i+1}-2h_i\,m_i-h_i\,m_{i+1},
\\ c_{3,i}&=2z_i-2z_{i+1}+h_i\,m_i+h_i\,m_{i+1}
\end{aligned}
```

四个系数依次是 `SegmentCoefficients` 的 `constant`、`linear`、`quadratic`、`cubic`。一阶与二阶导由同一组系数给出，对应 `EvaluateFirstDerivative` 与 `EvaluateSecondDerivative`：

```math
z'(y)=\frac{1}{h_i}\left(c_{1,i}+2c_{2,i}\,t+3c_{3,i}\,t^{2}\right),\qquad
z''(y)=\frac{1}{h_i^{2}}\left(2c_{2,i}+6c_{3,i}\,t\right)
```

节点斜率 $`m_i`$ 由 `SolveNodalSlopes` 的两条构造路径之一求出。在严格等距的数据上二者解析等价；若数据只是落入下式的有限精度等距判据，等距路径仍以 $`h_0`$ 代替全部真实间距，两条路径便不再解完全相同的插值问题。路径由 `SpacingsAreUniform` 根据数据决定：

```math
\left|h_i-h_0\right|\le\tau_{\mathrm{abs}}+\tau_{\mathrm{rel}}\,|h_0|\qquad\forall\,i
```

其中绝对容差 $`\tau_{\mathrm{abs}}=10^{-12}`$ 以节点自变量的单位计，相对容差 $`\tau_{\mathrm{rel}}=10^{-9}`$ 以首个间距 $`h_0`$ 为参照；相对部分使同一判据适用于间距相差几个数量级的网格。通过检测的网格在理想化网格 $`y_0+i\,h_0`$ 上构造和定位；真实 $`y_i`$ 与理想节点之间的偏差因此成为该快路径的建模近似，而不仅是存储细节。

等距路径直接对斜率解一个与间距无关的三对角系统，自然边界条件以斜率表达，全程不出现矩：

```math
\begin{aligned}
2m_0+m_1&=\frac{3}{h}\,(z_1-z_0),
\\ m_{i-1}+4m_i+m_{i+1}&=\frac{3}{h}\,(z_{i+1}-z_{i-1}),\qquad 1\le i\le n-2,
\\ m_{n-2}+2m_{n-1}&=\frac{3}{h}\,(z_{n-1}-z_{n-2})
\end{aligned}
```

$`n=2`$ 时两端斜率都取割线。系统的对角元不依赖间距，避免了把很小的 $`h`$ 直接放入矩系统主对角线。

一般路径解经典的内点矩系统，两端矩不进入系统而直接为零，这使自然边界条件精确成立而不是近似成立：

```math
h_{i-1}\mu_{i-1}+2\,(h_{i-1}+h_i)\,\mu_i+h_i\mu_{i+1}=6\,(\delta_i-\delta_{i-1}),\qquad 1\le i\le n-2,\qquad \mu_0=\mu_{n-1}=0
```

再由矩得到段形式需要的斜率：

```math
m_i=\delta_i-\frac{h_i}{6}\,(2\mu_i+\mu_{i+1}),\quad 0\le i\le n-2,\qquad
m_{n-1}=\delta_{n-2}+\frac{h_{n-2}}{6}\,(\mu_{n-2}+2\mu_{n-1})
```

节点范围之外的行为是刻意选择的，不是多项式延拓。型面在最后一个测量点之外没有意义，把三次多项式延伸过轮缘根部会产生一个看似合理、实际不存在的曲面。因此：

```math
z(y)=\begin{cases}z_0,&y\le y_0\\ z_{n-1},&y\ge y_{n-1}\end{cases},\qquad
z'(y)=0\quad(y\lt y_0\ \lor\ y\gt y_{n-1}),\qquad
z''(y)=0\quad(y\le y_0\ \lor\ y\ge y_{n-1})
```

值在端外平延；一阶导只在严格端外为零，在边界节点本身取内侧单侧斜率，因此当该斜率非零时，一阶导在相应端点产生阶跃；二阶导在边界节点上及端外精确为零，这是把自然边界条件做成精确值而不是留下舍入噪声。三个判据的严格与非严格之别是实现的合同，不是疏忽。

`nodal_slopes()` 给出构造所得的节点斜率：未重采样的车轮型面以它作为各控制节点的型面斜率，另一个 Hermite 表示也可在相同节点上复用它。节点值、节点斜率和区间宽度共同唯一确定每段三次多项式；第 3.3 节区分“理想分段多项式相同”和“有限精度公开求值逐点相同”这两个层次。

样条还按段公开节点 `knot(i)` 与多项式系数 `polynomial(i)`。接触几何用它们沿两条样条的节点同步扫描，逐段直接求值而不重复定位；钢轨轨距基准用它们求每段上坐标的极值点。随位姿变化的包络样条在每个位姿上由 `Fit` 重新拟合，构造与求值的数学不变。

### 3.3 保形三次插值

`MonotoneCubicInterpolant` 与自然三次样条使用同一种缩放 Hermite 段形式（第 3.2 节的四个系数公式相同），区别在节点斜率的来源和端外导数规则。以 `FromValues` 的限斜率规则构造时，它通常只有 $`C^1`$ 而不是 $`C^2`$，但每个单调数据区间保持单调且不越出两端节点值张成的区间。这个保形结论也适用于外部斜率已经满足相应单调 Hermite 条件的 `FromNodalSlopes` 输入，却不适用于任意有限斜率；后者可能过冲。这一取舍针对近乎不连续的斜率变化：$`C^2`$ 插值可能以值幅很小而导数幅很大的纹波响应。

`FromValues` 由值本身导出节点斜率，规则是 `ComputeShapePreservingNodalSlopes`。内点：

```math
m_i=\begin{cases}
0,&\delta_{i-1}\,\delta_i\le 0
\\ \dfrac{w_{\mathrm L}+w_{\mathrm R}}{\dfrac{w_{\mathrm L}}{\delta_{i-1}}+\dfrac{w_{\mathrm R}}{\delta_i}},&\text{otherwise}
\end{cases},\qquad
w_{\mathrm L}=2h_i+h_{i-1},\quad w_{\mathrm R}=h_i+2h_{i-1}
```

相邻两条割线异号或任一为零时斜率置零，这是保持平段为平、保持单调段不反向的机制；其余情形是加权调和平均，对应源码中 `left_weight`、`right_weight` 与 `(left_weight + right_weight) / (left_weight / left_secant + right_weight / right_secant)`。源码注释强调每个权重上加倍的区间是它所除割线远侧的那个区间，配反了在等距网格上不可见、在其他任何网格上都错。端点用一侧三点公式并作两级限幅，对应 `EndpointSlope`：

```math
\tilde m_0=\frac{(2h_0+h_1)\,\delta_0-h_0\,\delta_1}{h_0+h_1},\qquad
m_0=\begin{cases}0,&\tilde m_0\,\delta_0\le 0\\ 3\delta_0,&\delta_0\,\delta_1\lt 0\ \land\ |\tilde m_0|\gt 3|\delta_0|\\ \tilde m_0,&\text{otherwise}\end{cases}
```

右端以 $`(h_{n-2},h_{n-3},\delta_{n-2},\delta_{n-3})`$ 代入同一规则；$`n=2`$ 时两端斜率都取割线。第二级限幅是防止端段像无限幅的一侧公式那样过冲的机制。

内点的加权调和平均出自 [Fritsch 与 Butland 的局部单调三次插值方法](https://doi.org/10.1137/0905021)；同一内点公式与端点的一侧三点限幅公式见 [Moler 的《Numerical Computing with MATLAB》](https://doi.org/10.1137/1.9780898717952)第 3 章。保形性来自节点斜率与割线之比的界。在 $`\delta_i\ne0`$ 的区间上记 $`r_{\mathrm L}=m_i/\delta_i`$、$`r_{\mathrm R}=m_{i+1}/\delta_i`$，由第 3.2 节的段形式得

```math
\begin{aligned}
z'(y)&=\delta_i\left[r_{\mathrm L}(1-t)^2+2\,(3-r_{\mathrm L}-r_{\mathrm R})\,t(1-t)+r_{\mathrm R}\,t^2\right]
\\ &=\delta_i\left[\left(\sqrt{r_{\mathrm L}}\,(1-t)-\sqrt{r_{\mathrm R}}\,t\right)^2+2\left(3-r_{\mathrm L}-r_{\mathrm R}+\sqrt{r_{\mathrm L}r_{\mathrm R}}\right)t(1-t)\right],
\end{aligned}
```

第二个等号用到 $`r_{\mathrm L},r_{\mathrm R}\ge0`$。当 $`0\le r_{\mathrm L},r_{\mathrm R}\le3`$ 时，$`r_{\mathrm L}+r_{\mathrm R}-\sqrt{r_{\mathrm L}r_{\mathrm R}}\le\max(r_{\mathrm L},r_{\mathrm R})\le3`$，方括号在 $`t\in[0,1]`$ 上非负，$`z'`$ 不与 $`\delta_i`$ 异号，该段单调。这个正方形区域是 [Fritsch 与 Carlson](https://doi.org/10.1137/0717021) 给出的三次 Hermite 段单调区域的子集。上面的斜率规则满足这一条件：加权调和平均与两条割线同号，绝对值不超过 $`3\min(|\delta_{i-1}|,|\delta_i|)`$；端点斜率或为零，或与相邻割线同号且绝对值不超过其三倍。$`\delta_i=0`$ 的区间两端斜率都为零，该段为常数。

`FromNodalSlopes` 直接使用给定斜率，保形性由这些斜率负责。在精确算术中，若施主与受主使用同一组节点、节点值和区间宽度，那么两端值与两端斜率唯一确定同一个 Hermite 三次段，两者的**理想分段多项式**相同。施主自然样条走等距路径时每段使用理想宽度 $`h_0`$，而 `MonotoneCubicInterpolant` 使用真实 $`h_i`$，所以此时连段多项式本身也一般不同。

即使理想分段多项式相同，两种公开求值器也不保证对每个浮点输入逐位相同。`NaturalCubicSpline::Locate` 会把距节点不超过 `kLocalParameterSnap` 的局部参数吸到节点；`MonotoneCubicInterpolant::Locate` 只把局部参数夹到 $`[0,1]`$。因此节点邻域内可能选取不同的 $`t`$，右端值的求值路径也不同：两种表示不能被描述为有限精度下逐点同一函数。

端外导数有两条规则，由构造参数 `OutsideDerivativeRule` 选择。默认 `kHoldEndpointDerivative` 在端外保持端点导数，与平延的值刻意不一致，这是消费者外推一个它知道会继续的曲面时想要的读数；`kZeroOutsideKnots` 给出一致的读数：一阶导在严格端外为零，二阶导在边界节点上及端外为零。两个判据一严格一非严格，与自然样条相同，理由也相同。值在两条规则下都平延。

### 3.4 型面弧长

型面曲线是样条 $`z(y)`$ 的图像，其弧长是

```math
\sigma(a,b)=\int_a^b\sqrt{1+z'(y)^2}\,dy
```

被积函数在样条段内光滑，跨节点处失去高阶光滑性，这决定了整个设计：求积规则逐节点区间应用，从不跨越节点。一条规则铺满整个型面会在每个节点处损失大部分精度，更重要的是，累积表与站点搜索必须以同一种方式积分，否则它们认可的站点会彼此漂移。`IntegrateProfileArcLength(profile, from, to)` 在单个区间上用 16 点 Gauss–Legendre 规则，它对次数不超过 31 的多项式精确；规则对称，八个正节点各在区间中点两侧求值一次：

```math
\sigma(a,b)\approx\eta\sum_{k=1}^{8}w_k\left[\sqrt{1+z'(c-\eta\,\xi_k)^2}+\sqrt{1+z'(c+\eta\,\xi_k)^2}\right],\qquad c=\frac{a+b}{2},\quad \eta=\frac{b-a}{2}
```

对应 `half_width * sum`，其中每一项用 `std::hypot(1.0, profile.EvaluateFirstDerivative(...))` 形成。区间为空或反向（`!(to > from)`）时返回零；函数不知道节点在哪里，不跨节点是调用方的责任。累积表由 `AccumulateProfileArcLength` 逐区间形成，$`\Sigma_0=0`$，$`\Sigma_{j+1}=\Sigma_j+\sigma(y_j,y_{j+1})`$。反问题"从首节点起弧长达到 $`\sigma^\star`$ 处的横坐标"由 `FindLateralCoordinateAtArcLength` 回答，它把答案括在一个节点区间内并对该括区做固定次数的二分（第 4.4 节）。

### 3.5 型面重采样与控制节点

`WheelProfilePreprocessing` 把作者写下的型面变成接触几何使用的控制节点。车轮与钢轨走同一构造，各有自己的步长 $`\Delta`$：`LayControlNodes` 只接受车轮型面，`LayRailControlNodes` 只接受钢轨型面。每个节点携带横坐标、竖坐标与型面斜率 $`dz/dy`$ 三个量。

步长为零时保留作者节点：节点就是侧解析到右侧的作者点，型面斜率取过这些点的自然三次样条的节点斜率。

步长为正时，型面被当作平面参数曲线重新取点。参数取作者折线的累积弦长：

```math
u_0=0,\qquad u_{i}=u_{i-1}+\sqrt{(y_i-y_{i-1})^2+(z_i-z_{i-1})^2},
```

两个坐标各拟合一条以 $`u`$ 为自变量的自然三次样条 $`y(u)`$、$`z(u)`$。以参数曲线表示型面，使取点密度由曲线长度而不是横向投影决定：轮缘等陡峭部位与踏面按相近的曲线长度密度解析。曲线长度由参数样条上的内接折线估计，折线的顶点取在 $`2n`$ 个等参数间隔上，$`n`$ 为作者点数：

```math
\hat L=\sum_{k=1}^{2n}\left\lVert\mathbf p\!\left(\tfrac{k}{2n}u_{n-1}\right)-\mathbf p\!\left(\tfrac{k-1}{2n}u_{n-1}\right)\right\rVert,
\qquad \mathbf p(u)=\bigl(y(u),z(u)\bigr).
```

段数为

```math
N=\left\lfloor\frac{\hat L}{\Delta}\right\rfloor+\begin{cases}1,&\text{车轮}\\0,&\text{钢轨}\end{cases}
```

即在估计长度与重采样步长都相同的条件下，车轮比钢轨多取一段。$`N\ge1`$ 是构造的前提，否则该步长对这条型面不可用。$`N+1`$ 个节点取在等参数间隔上：

```math
u^{(j)}=\frac{j}{N}\,u_{n-1},\qquad
y_j=y(u^{(j)}),\quad z_j=z(u^{(j)}),\quad
\left.\frac{dz}{dy}\right|_j=\frac{z'(u^{(j)})}{y'(u^{(j)})},\qquad 0\le j\le N.
```

首末两个节点落在参数的两端，就是作者型面的两个端点。$`\Delta`$ 是目标间距而不是精确间距：节点按弦长参数等分，按 $`\hat L`$ 计的平均间距为 $`\hat L/N`$，车轮略小于 $`\Delta`$，钢轨不小于 $`\Delta`$；相邻节点沿真实弧长的间距不保证相等。

左侧节点由右侧节点反序并取反横坐标得到，型面斜率随之变号：

```math
y^{\mathrm L}_j=-\,y^{\mathrm R}_{N-j},\qquad z^{\mathrm L}_j=z^{\mathrm R}_{N-j},\qquad
\left.\frac{dz}{dy}\right|^{\mathrm L}_j=-\left.\frac{dz}{dy}\right|^{\mathrm R}_{N-j},\qquad 0\le j\le N.
```

接触几何在这些节点上以横坐标为自变量再建一条自然三次样条，作为连续的轮面或轨面。它通过重采样节点，但一般不再通过作者的中间点；因此重采样是一次重新离散和重新插值，不是作者曲线的无损重参数化。重采样后的横坐标仍须严格递增，这条样条才能建立。车轮的可见轮廓只在控制节点上取样并使用节点上的型面斜率，见[接触几何](CONTACT_GEOMETRY.md)第 3.2 节。

### 3.6 轨距基准

轨距在两条钢轨的轨距面之间测量，不在轨顶之间测量：轨距面是轨头在轨顶至其下规定深度范围内最靠线路中心的一点。因此钢轨型面原点的横向位置不是简单的半轨距，而是半轨距加上轨距面到型面原点的距离；该距离由钢轨型面、测量深度与轨底坡共同决定。

构造只在右轨上进行一次。正轨底坡下右轨向轨道中心倾斜，在横轴向右、竖轴向下的系中这是绕前进轴的负滚转 $`-\phi_c`$。右侧作者点列先绕型面原点滚转：

```math
\begin{bmatrix}\tilde y_i\\ \tilde z_i\end{bmatrix}=\begin{bmatrix}\cos\phi_c&\sin\phi_c\\ -\sin\phi_c&\cos\phi_c\end{bmatrix}\begin{bmatrix}y_i\\ z_i\end{bmatrix},
```

再以滚转前作者折线的累积弦长为参数，对两个坐标各拟合一条自然三次样条 $`\tilde y(u)`$、$`\tilde z(u)`$。轨距面在这条光滑的参数曲线上测量，而不在测量点的折线上测量：铺设后的轨头是一条曲线，折线上的交点会随作者点的疏密移动。

轨顶是曲线上竖坐标的最小值（竖轴向下），测量水平是 $`z_{\mathrm{level}}=\min_u\tilde z(u)+d_g`$。轨距面取曲线在测量水平以上的部分中最靠线路中心的一点：

```math
y_{\mathrm{face}}=\min\left\{\tilde y(u):\ \tilde z(u)\le z_{\mathrm{level}}\right\}.
```

取这一部分的最小横坐标而不取曲线与测量水平的交点，是因为铺设后轨头最靠内的一点可能位于测量水平之上。三个输出为

```math
\text{offset}=-\,y_{\mathrm{face}},\qquad
y_{\mathrm{datum}}=\varsigma\left(\frac{G}{2}+\text{offset}\right),\qquad
\phi_r=-\varsigma\,\phi_c
```

依次是 `gauge_face_offset_meters`、`lateral_datum_meters`、`roll_radians`。左轨是右轨的精确镜像：偏距相同，横向基准与滚转取反，铺设后的型面坐标列也是右轨的反序镜像。左右偏距相等因此是构造的性质，不依赖作者轨型自身的对称性。

该构造要求 $`G>0`$、$`d_g>0`$、$`\phi_c`$ 有限，并要求曲线至少下探到测量水平；轨头在轨顶以下不足 $`d_g`$ 的型面没有轨距面，构造以错误终止并指出型面标识符与测量深度。

## 4. 算法

### 4.1 侧解析

作者点列的数学前提是两列等长、点数不少于两个且每个坐标都有限，且横坐标沿作者顺序严格单调。`ResolveForSide` 建一个索引数组，以 $`\varsigma y`$ 为键排序后按序取出；横坐标两两不同，因此结果唯一。该过程复杂度为 $`O(n\log n)`$，输出横坐标严格递增，供后续所有插值器使用。

### 4.2 样条构造与求值

样条构造先形成正间距 $`h_i`$，再检测等距、求节点斜率并形成每段系数。两条构造路径共用的 `SolveTridiagonal` 使用不选主元的 Thomas 消去，消元主元的绝对值低于 $`10^{-15}`$ 时判为数值奇异并终止构造。这个阈值是绝对量，因此极小间距的一般网格可能受其影响，而等距路径的无量纲主对角系统不受同样缩放影响。等距路径的系统规模为 $`n`$，一般矩路径为 $`n-2`$；$`n=2`$ 时无需解系统。两条构造路径均为 $`O(n)`$。

`Locate` 把横坐标映射到段号与局部参数。等距路径对 $`(y-y_0)/h_0`$ 取 `std::floor`，为 $`O(1)`$；一般路径用 `std::upper_bound` 在节点中二分，为 $`O(\log n)`$。随后对局部参数作吸附，阈值 `kLocalParameterSnap` 为 $`10^{-12}`$：$`t\le`$ `kLocalParameterSnap` 归到本段起点 $`t=0`$，$`t\ge 1-`$ `kLocalParameterSnap` 归到下一段起点（最后一段取 $`t=1`$）。一般路径由此在节点处稳定返回表值；等距路径的定位基于理想化网格，只有真实节点相对理想节点的局部偏差不超过吸附阈值时才有同一结论。值在端外平延；一阶导在严格端外为零而在边界取内侧单侧斜率；二阶导在边界及端外为零。

端外平延可能在两个边界节点引入非光滑点：当内侧单侧斜率非零时，一阶导在相应边界跳到端外的零；若该斜率为零，则一阶导连续。二阶导在边界返回零与自然边界条件一致；一般路径直接令 $`\mu_0=\mu_{n-1}=0`$，等距路径的两条边界方程在精确算术下等价。两条构造路径在严格等距数据上解析等价，但定位表达式和舍入序列不同，有限精度结果仍可能不同。

### 4.3 保形斜率与段定位

`ComputeShapePreservingNodalSlopes` 先形成全部 $`h_i`$ 与 $`\delta_i`$，再按第 3.3 节的一侧端点公式和加权调和平均求 $`m_i`$，总复杂度为 $`O(n)`$。

`MonotoneCubicInterpolant::Locate` 对真实节点恒用二分搜索，不采用等距快路径，也不使用节点吸附容差。局部参数只按

```math
t=\mathop{\mathrm{clamp}}\!\left(\frac{y-y_i}{h_i},0,1\right)
```

限制在段内。左端取首段 $`t=0`$，右端取末段 $`t=1`$；因此左端值按 $`c_0=z_0`$ 形成，右端值按 $`c_0+c_1+c_2+c_3`$ 形成。后者在精确算术中等于 $`z_{n-1}`$，但浮点求和不承诺与存储端值逐位一致。段定位为 $`O(\log n)`$。

### 4.4 弧长求积与反查

`IntegrateProfileArcLength` 的 16 点规则以八个正节点与权重存储，节点关于区间中点对称使用，全部权重之和为二是读者可对表核对的恒等式。两个数组 `kGaussLegendreAbscissae` 与 `kGaussLegendreWeights` 的字面量如下：

| $`k`$ | $`\xi_k`$ | $`w_k`$ |
|---|---|---|
| 1 | `0.095012509837637440185319335424958` | `0.189450610455068496285396723208283` |
| 2 | `0.281603550779258913230460501460496` | `0.182603415044923588866763667969219` |
| 3 | `0.458016777657227386342419442983577` | `0.169156519395002538189312079030359` |
| 4 | `0.617876244402643748446671764048791` | `0.149595988816576732081501730547479` |
| 5 | `0.755404408355003033895101194847442` | `0.124628971255533872052476282192017` |
| 6 | `0.865631202387831743880467897712393` | `0.095158511682492784809925107602246` |
| 7 | `0.944575023073232576077988415534608` | `0.062253523938647892862843836994378` |
| 8 | `0.989400934991649932596154173450333` | `0.027152459411754094851780572456018` |

`AccumulateProfileArcLength` 对每个严格递增的节点区间调用一次单区间积分，共需 $`O(16\,n)`$ 次导数求值。

给定 $`\sigma^\star\in[\Sigma_0,\Sigma_{n-1}]`$，`FindLateralCoordinateAtArcLength` 用 `std::upper_bound` 找到唯一的累积弧长区间 $`j`$，令局部目标为 $`\sigma^\star-\Sigma_j`$，再在 $`[y_j,y_{j+1}]`$ 上作固定 64 次二分：括区宽度每次减半，64 次后为该节点区间宽度的 $`2^{-64}`$，或已收缩到浮点分辨率。每次比较 $`\sigma(y_j,y_{\mathrm{mid}})`$ 与局部目标，最后返回括区中点。由于 $`\sqrt{1+z'^2}>0`$，弧长关于 $`y`$ 严格递增，根在该区间内唯一；每次积分都留在同一个样条段内。固定次数使离散求逆成为输入的确定函数，但返回值仍受求积和浮点舍入影响，不应称为解析精确根。

### 4.5 重采样

令步长 $`\Delta\ge0`$。`LayControlNodes` 与 `LayRailControlNodes` 执行以下流程：

```text
right = authored.ResolveForSide(kRight)
if step == 0:
    nodes = (right.y, right.z, NaturalCubicSpline(right.y, right.z).nodal_slopes())
else:
    u = cumulative chord length of (right.y, right.z)
    y(u) = NaturalCubicSpline(u, right.y);  z(u) = NaturalCubicSpline(u, right.z)
    L_hat = length of the polyline through (y, z) at 2n equal intervals of u
    N = floor(L_hat / step) + (1 if wheel else 0)
    for j = 0 .. N:
        u_j = u.back * j / N
        nodes.append((y(u_j), z(u_j), z'(u_j) / y'(u_j)))
if side == kLeft: nodes = reverse(nodes) with y -> -y, slope -> -slope
```

作者点在右侧顺序上横坐标严格递增，相邻两点的弦长为正，因此弦长参数严格递增，两条参数样条总能建立。两条样条的构造为 $`O(n)`$，长度估计在 $`2n+1`$ 个参数点上求值，取点为 $`N+1`$ 次求值与导数求值。

### 4.6 轨距基准的构造

`LayRailProfile` 先把作者点列解析到右侧、计算累积弦长参数、滚转并拟合两条参数样条。两个坐标在每一段上各是三次多项式，其极值点由导数的二次方程给出；把全部节点与这些极值点合在一起排序，得到一组分割点，相邻分割点之间两个坐标都单调。

轨顶取全部分割点上竖坐标的最小值。此后逐片处理：一片的两端按竖坐标排成较高的一端 $`a`$ 与较低的一端 $`b`$；$`a`$ 低于测量水平时整片跳过；否则 $`a`$ 的横坐标参加比较，$`b`$ 也在测量水平以上时 $`b`$ 的横坐标参加比较，$`b`$ 低于测量水平时在 $`[a,b]`$ 上对 $`\tilde z(u)=z_{\mathrm{level}}`$ 二分到浮点极限，以交点的横坐标参加比较。横坐标在片内单调，所以片内满足 $`\tilde z\le z_{\mathrm{level}}`$ 的部分上的最小横坐标必在这两个端点之一取得。排序占 $`O(n\log n)`$，其余为 $`O(n)`$ 加每个交点一次二分。

`ComputeRailGaugeDatum` 返回其中的基准。

## 5. 实现映射

下表只定位承载核心数学关系的实现，不作为接口或配置参考。

| 理论对象或算法 | 主要实现 | 源文件 |
|---|---|---|
| 作者点列与左右侧解析 | `ProfilePoints`、`SideResolvedProfile` | [`profile_points.cc`](../../../libs/wheel_rail_contact/src/profile_points.cc) |
| 自然三次样条、等距判定、节点斜率与节点吸附 | `NaturalCubicSpline`、`SpacingsAreUniform`、`SolveNodalSlopes`、`Locate` | [`natural_cubic_spline.cc`](../../../libs/wheel_rail_contact/src/natural_cubic_spline.cc) |
| 保形斜率与 Hermite 插值 | `ComputeShapePreservingNodalSlopes`、`MonotoneCubicInterpolant` | [`monotone_cubic_interpolant.cc`](../../../libs/wheel_rail_contact/src/monotone_cubic_interpolant.cc) |
| 单段弧长、累计弧长与反查 | `IntegrateProfileArcLength`、`AccumulateProfileArcLength`、`FindLateralCoordinateAtArcLength` | [`profile_arc_length.cc`](../../../libs/wheel_rail_contact/src/profile_arc_length.cc) |
| 按累积弦长的重采样与左右镜像 | `WheelProfilePreprocessing::LayControlNodes`、`LayRailControlNodes` | [`wheel_profile_preprocessing.cc`](../../../libs/wheel_rail_contact/src/wheel_profile_preprocessing.cc) |
| 累积弦长参数与三次多项式的极值点 | `ChordParameters`、`ForEachExtremum` | [`profile_geometry_internal.h`](../../../libs/wheel_rail_contact/src/profile_geometry_internal.h) |
| 铺设后参数曲线上的轨距面与轨距基准 | `LayRailProfile`、`ComputeRailGaugeDatum` | [`rail_gauge_datum.cc`](../../../libs/wheel_rail_contact/src/rail_gauge_datum.cc) |
| 接触几何在控制节点上建立的轮面与轨面样条 | `ContactGeometrySolver` 的构造 | [`contact_geometry.cc`](../../../libs/wheel_rail_contact/src/contact_geometry.cc) |

## 6. 理论假设与适用范围

- 型面被表示为单值图像 $`z(y)`$，作者横坐标必须严格单调。横向有倒扣、同一 $`y`$ 对应多个 $`z`$ 的轨头或轮缘形状不能由一条本模型型面表达。
- 自然三次样条在内部为 $`C^2`$，采用零端矩；测量跨度之外的常值延拓使一阶导通常在两个边界跳变。端外延拓不代表存在额外材料。
- 等距快路径把落入容差的网格理想化为 $`y_0+i h_0`$。真实节点偏离理想网格时，这是一项有限精度几何近似；节点吸附也使它与一般路径的逐点浮点函数不同。
- `FromValues` 的斜率规则产生保形的分段 Hermite 曲线。`FromNodalSlopes` 只有在给定斜率满足相应单调 Hermite 条件时才有同一性质；任意有限斜率可能过冲。
- 借用自然样条节点斜率时，相同节点、值和区间宽度只保证精确算术中的分段多项式相同。节点吸附、局部参数夹制、右端求值顺序以及等距网格理想化都可能使公开求值结果不逐位相同。
- 弧长由每个样条段上的固定 16 点 Gauss–Legendre 规则近似，反查由固定 64 次二分近似。由于被积函数严格为正，弧长映射严格递增，反问题在给定节点区间内唯一；这并没有把求积结果变成解析弧长。
- 重采样沿两条弦长参数样条按等参数间隔取点，再由这些节点构造以横坐标为自变量的样条；后者一般不通过作者中间点。长度估计取内接折线，节点间距因此只是近似等于步长。重采样后的横坐标必须仍然严格递增。
- 轨距基准在铺设后右轨的参数样条曲线上测量，取测量水平以上部分的最靠内一点；左轨按构造是右轨的镜像，左右偏距相等、基准与滚转互为相反数。参数样条在作者点之间的形状进入结果，作者点稀疏处的轨距面位置受插值影响。
