[English](CONTACT_FORCE_PLAN_KINEMATICS.en.md)

# 轮轨接触力计划的运动学装配

本篇是轮轨接触链的收尾一篇，处在组件与完整右端之间。已发布的线路几何、不平顺谱、轮轨接触与力元各篇是组件；[多体动力学方程](../multibody_dynamics/MULTIBODY_EQUATIONS_OF_MOTION.md)把组件产生的体扳手与多体层自身的重力、关节阻尼合成完整右端 $`[N(q)v;\dot v;\dot z]`$，[起动状态装配](../multibody_dynamics/STARTUP_STATE_ASSEMBLY.md)构造初值 $`y_0`$，本篇说明多体状态如何变成每个轮轨接口的接触输入、接触结果如何变回作用于车轮刚体的一条等效扳手，[时间积分方法](../numerical_methods/TIME_INTEGRATION_METHODS.md)第 2.3 节说明时间积分如何对完整右端作差分。本篇不含接触力学：钢轨截面的放置与位姿标量、接触几何、法向力、蠕滑率与切向力分别由[轮轨位姿归约与不平顺输入](WHEEL_RAIL_POSE_REDUCTION.md)、[单轮接触模型组装与成对扳手](CONTACT_MODEL_ASSEMBLY_AND_WRENCH.md)及其上游各篇负责，本篇只形成它们的输入并消费它们的输出。载体站位的投影、轨型系中的位姿与速率、去自旋的几何姿态、型面刚体运动、钢轨截面站位的确定、逐斑扳手的合成，以及名义钢轨偏移的标定都在这里定义。实现是 [`wheel_rail_contact_force_plan.h`](../../../libs/forces/include/orvd/forces/wheel_rail_contact_force_plan.h) 与 [`wheel_rail_contact_force_plan.cc`](../../../libs/forces/src/wheel_rail_contact_force_plan.cc) 中的 `WheelRailContactForcePlan`。

## 1. 范围与记号

### 1.1 对象

本篇的对象是接触力计划：一个与已终结的多体模型绑定、构造后不再改变的力源。每次右端求值时，它把多体状态 $`(q,v)`$ 变成每个轮轨接口的接触输入，把接触结果写成作用于该接口车轮刚体的一条等效扳手。它自己不含任何接触力学，也不持有随时间演化的状态；它持有的是线路几何、可选的不平顺场、一个接触求解器与每一侧的固定几何量，以及载体与接口的定义。接触求解器就是单轮篇所称的接触理论，它接收与交回的量见该篇第 7 节；本篇对任何求解器相同。

载体分两类。刚性轮对：车轮刚体就是载体，自转包含在这个刚体的姿态与角速度里。带独立旋转车轮的车轴体：载体是不自转的车轴体，每个车轮是经一个回转副与之相连的独立刚体；车轮的原点速度与绝对角速度取自车轮刚体本身，不自转的型面姿态与站位历史仍取自载体。两类载体走同一条数学路径，只在第 5 节的接口运动学处分叉。

本篇回答五个问题：载体在线路上的站位如何确定并随时间延续；载体的位姿与速度如何换到轨型系并去掉自转；每个接口的型面刚体运动与钢轨截面放置如何形成；各接触斑的扳手如何合成一条体扳手；每个接口的名义钢轨偏移如何由目标轮载标定。第 2 节到第 8 节依次回答，第 9 节给出计算顺序，第 10 节列出适用条件。

### 1.2 记号表

| 记号 | 含义 | 来源 |
|---|---|---|
| $`I`$、$`T`$、$`T(s)`$ | 轨道惯性系；载体站位 $`s_c`$ 处的轨型系；任意站位 $`s`$ 处的轨型系 | 基座 §2.1–2.2 |
| $`B`$、$`W`$ | 载体的体系；不自转的轮型面系 | 基座 §2.3；本篇 §2.1 |
| $`R_{BW}`$ | 轮型面轴基在体系中的固定姿态，把 $`W`$ 系分量换成 $`B`$ 系分量 | 本篇新增 |
| $`\mathbf p_{Bo}`$、$`R_{IB}`$、$`\mathbf v_{IBo\_I}`$、$`\boldsymbol\omega_{IB\_I}`$ | 载体体原点在 $`I`$ 中的位置、载体姿态、体原点速度与角速度 | 基座 §4.1 |
| $`s_c`$、$`s_e`$ | 载体的共享站位；某一侧的钢轨截面站位 | 位姿归约篇 §2 |
| $`\mathbf C(s)`$、$`\mathbf C'(s)`$、$`R_{IT}(s)`$、$`\boldsymbol\omega_{IT}(s)`$ | 中心线位置、其站位导数、轨型系姿态、轨型系每米转动率，后两者在 $`I`$ 中表达 | 基座 §2.1、§3 |
| $`\mathbf c'`$、$`\boldsymbol\omega_T`$ | $`\mathbf C'(s_c)`$ 与 $`\boldsymbol\omega_{IT}(s_c)`$ 在 $`T`$ 中的表达 | 本篇新增 |
| $`\mathbf r_B`$、$`\mathbf v_B`$、$`\boldsymbol\omega_B`$ | 载体体原点在 $`T`$ 中的位置、惯性速度与惯性角速度，均在 $`T`$ 中表达 | 本篇新增 |
| $`y_B`$ | $`\mathbf r_B`$ 的横向分量；位姿归约篇把 $`\mathbf r_B`$ 记作 $`\mathbf o_B`$ | 位姿归约篇 §2 |
| $`\phi_w`$、$`\psi_w`$、$`\chi`$ | $`R_{TW}`$ 的 X-Z-Y 滚转、摇头与俯仰 | 位姿归约篇 §2、§3.8 |
| $`\bar R_{TW}`$ | 去自转的几何姿态 $`R_x(\phi_w)R_z(\psi_w)`$ | 本篇新增 |
| $`\mathbf a`$ | 车轴方向 $`\bar R_{TW}\mathbf e_2`$，在 $`T`$ 中表达 | 位姿归约篇 §3.4 |
| $`\dot s_c`$ | 载体的带符号站位速率 | 基座 §3 |
| $`\boldsymbol\omega_{TB\_T}`$ | 载体相对轨型系的角速度，在 $`T`$ 中表达 | 基座 §4.1 |
| $`\dot\chi`$ | 载体的 X-Z-Y 俯仰率 | 本篇新增 |
| $`\kappa`$ | 站位 $`s_c`$ 处的平面曲率 | 基座 §2.2 |
| $`\mathbf o_{\mathrm{wheel}}`$、$`\mathbf v_{\mathrm{wheel}}`$、$`\boldsymbol\omega_{\mathrm{wheel}}`$ | 车轮刚体原点在 $`T`$ 中的位置、惯性速度与惯性角速度 | 本篇新增 |
| $`\dot q_j`$、$`\mathbf u`$ | 独立车轮回转副的广义速度与其单位正轴 | 本篇新增 |
| $`\Omega`$ | 交给接触模型的蠕滑参考转速 | 蠕滑篇 §1 |
| $`\sigma`$ | 沿车轴带符号的轮型面横向基准 | 位姿归约篇 §2 |
| $`\mathbf o_W`$、$`\mathbf v_o`$ | 轮型面基准点的位置与速度 | 位姿归约篇 §3.4；单轮篇 §3 |
| $`Y_\epsilon'`$ | 该侧钢轨的方向斜率 | 位姿归约篇 §3.2 |
| $`I_T`$ | 线路的定义区间 | 位姿归约篇 §3.2 |
| $`\psi_e`$ | 以 $`s_c`$ 处方向斜率修正后的摇头 | 位姿归约篇 §3.7 |
| $`y_r`$、$`\phi_r`$ | 钢轨型面原点的名义横向基准与轨底坡滚转 | 位姿归约篇 §3.6 |
| $`z_{r,i}`$ | 第 $`i`$ 个接口的名义钢轨竖向偏移 | 位姿归约篇 §3.6；本篇 §8 |
| $`\mathbf o_c`$、$`R_{TT_\ell}`$ | 钢轨型面系的原点与姿态 | 位姿归约篇 §3.3 |
| $`\mathbf c`$ | 轮型面基准在钢轨型面系中的坐标 | 位姿归约篇 §3.5 |
| $`\varphi`$、$`\beta`$、$`d_y`$、$`d_z^{\uparrow}`$ | 四个位姿标量 | 基座 §2.6 |
| $`\mathbf x_k`$、$`\mathbf f_{T,k}`$、$`\mathbf m_k`$ | 第 $`k`$ 个接触斑的作用点，以及轨对轮的力与关于该点的力矩，在 $`T`$ 中表达 | 单轮篇 §3、§4、§7.2 |
| $`F_i^{\uparrow}`$、$`F_i^\ast`$ | 第 $`i`$ 个接口的竖向支承力与目标轮载 | 本篇 §8 |
| $`\mathcal W_Q^E=(\boldsymbol\tau_Q^E,\mathbf f^E)`$ | 关于 $`Q`$ 取矩、在 $`E`$ 中表达的扳手 | 基座 §5.2 |

### 1.3 与既有各篇记号的关系

坐标系、正号与旋转记号沿用[坐标与记号约定](../CONVENTIONS_AND_NOTATION.md)。$`T`$ 指 $`s_c`$ 处的轨型系，与位姿归约篇相同；同一载体的两侧接口共用这一个 $`T`$。$`\phi_w`$、$`\psi_w`$ 的下标 $`w`$ 沿用位姿归约篇，指不自转轮型面的载体，即本篇的载体；车轮刚体的量一律用下标 $`\mathrm{wheel}`$。俯仰角记 $`\chi`$，即位姿归约篇第 3.8 节中一般记为 $`\theta`$ 的第三个 X-Z-Y 角，改用 $`\chi`$ 是为了不与高低不平顺的斜率角 $`\widehat\theta_\epsilon`$ 混淆。$`R_{TW}`$ 与 $`\bar R_{TW}`$ 有意区分：前者由多体状态直接算出，刚性轮对时含自转；后者只保留滚转与摇头，就是位姿归约篇第 3.4 节与单轮篇第 3 节所用不含轮自转的轮型面姿态。源码把不自转的轮型面系称作 profile 系，本篇记 $`W`$。$`\Omega`$ 沿用蠕滑篇的记号，表示蠕滑参考转速，前进滚动时为负。本篇的 $`\boldsymbol\omega_T`$ 是轨型系每米转动率在 $`T`$ 中的表达，单位是弧度每米；蠕滑篇用同一字母表示接触处的相对角速度，二者不在同一篇出现。$`\dot q_j`$ 是一个回转副的广义速度，属于基座第 5.1 节连续状态的 $`v`$ 块。[多体动力学方程](../multibody_dynamics/MULTIBODY_EQUATIONS_OF_MOTION.md)第 2.1 节把回转副的轴记作 $`\mathbf a`$，本篇把 $`\mathbf a`$ 留给位姿归约篇第 3.4 节的车轴方向，回转副的正轴改记 $`\mathbf u`$。

## 2. 载体与车轮

### 2.1 载体

载体是站位参考刚体。一条载体定义由三样东西组成：一个刚体，其体系记 $`B`$；一个初始投影站位；一个常旋转 $`R_{BW}`$。$`R_{BW}`$ 是不自转的轮型面系 $`W`$ 的轴基在体系 $`B`$ 中的固定姿态，按基座第 4.1 节的约定把 $`W`$ 系分量换成 $`B`$ 系分量；$`W`$ 按基座第 2.3 节以 $`y`$ 轴沿车轴、$`z`$ 轴沿径向向下取轴。它是一个常量正交矩阵，只做坐标轴的重新对准；体系本身已按 $`W`$ 的轴向约定取轴时它就是单位阵。它不含、也不能含车轮的自转相位：自转由多体状态随时间携带，一个常矩阵去不掉它，去自转在第 4.2 节完成。

轮型面系在轨型系中的姿态由载体姿态与常旋转合成：

```math
R_{TW}=R_{TB}R_{BW},\qquad R_{TB}=R_{IT}^{\mathsf T}R_{IB}.
```

刚性轮对时 $`R_{TB}`$ 随车轮一起转动，$`R_{TW}`$ 因此含自转；车轴体时 $`R_{TB}`$ 是不自转体的姿态，$`R_{TW}`$ 只含它的滚转、摇头与小俯仰。

### 2.2 接口

接口由四项组成：一个载体、一个车轮刚体、左右侧之一、一个可选的回转副。刚性轮对的接口不带回转副，其车轮刚体就是载体刚体；带独立旋转车轮的接口必须命名从载体的体系直接连到车轮体系的回转副，该回转副恰有一个广义位置与一个广义速度，见[多体动力学方程](../multibody_dynamics/MULTIBODY_EQUATIONS_OF_MOTION.md)第 2.1 节。一个载体的左右两侧各可带一个接口，两侧共用第 3 节与第 4 节的全部载体量。

每一侧各有一组名义几何量：钢轨型面原点的横向基准 $`y_r`$，带符号轨底坡 $`\phi_r`$，轮型面横向基准 $`\sigma`$ 与标称滚动半径 $`r_0`$；接触求解器与钢轨型面纵向原点约定对两侧共用。这些量随计划构造一次确定。每个接口另有一个名义钢轨竖向偏移 $`z_{r,i}`$：它不属于计划，而由每次求值随投影种子一并给入，见第 8 节。这些几何量均不是积分状态。每个接口在每次求值中恰写出一条体扳手，因此计划写出的体扳手条数等于接口数。

## 3. 载体站位投影

### 3.1 投影问题

每次求值先把每个载体的体原点投影到线路。以多体层世界系查询得到的体原点位置 $`\mathbf p_{Bo}`$ 为空间点，本篇把多体层的世界系与轨道惯性系 $`I`$ 视为同一坐标系。投影是[线路几何与轨道坐标系](../track_geometry/TRACK_GEOMETRY_AND_FRAMES.md)第 3.6 节的局部分支问题：以

```math
f(s)=\tfrac12\left\lVert\mathbf p_{Bo}-\mathbf C(s)\right\rVert^2
```

为目标，从一个标识当前分支的种子出发，按该篇第 4.4 节至多两次 Newton 校正，接受满足尺度化驻点条件且 $`f''(s)>0`$ 的站位。所得站位记 $`s_c`$，称为该载体的共享站位：同一载体的两侧接口都以它为 $`T`$ 的站位。被投影的是体原点，不是任一侧的轮型面基准；两侧各自的钢轨截面站位 $`s_e`$ 在第 6.2 节由 $`s_c`$ 出发确定。

驻点条件 $`f'(s_c)=-(\mathbf p_{Bo}-\mathbf C(s_c))\cdot\mathbf C'(s_c)=0`$ 与基座第 2.2 节的 $`\mathbf C'=\sqrt{1+g^2}\,\mathbf x_0`$（$`g`$ 为该处的向上纵坡；超高滚转绕 $`\mathbf x_0`$ 进行，$`T`$ 的 $`x`$ 轴 $`\mathbf x_T`$ 就是 $`\mathbf x_0`$）合起来说明：在精确投影处，体原点在 $`T`$ 中的纵向坐标为零，即 $`\mathbf e_1^{\mathsf T}\mathbf r_B=0`$。第 4.3 节的站位速率用到这一点。

### 3.2 投影种子及其推进

种子取自被接受的步历史，不是连续状态的一部分。每个载体的种子初值是载体定义中的初始投影站位；系统的运行时上下文为每个载体各持一个种子。右端求值只读取种子数组：它用种子做投影、得到 $`s_c`$ 并向下游传递，但不把 $`s_c`$ 写回种子。每个被接受的内部步在其端点安装状态后，由一趟只做投影的求值以当前种子为出发点重新投影全部载体，并用所得站位整体替换种子；所有试算上下文都复制这一份已接受的种子。基座第 5.1 节把数值投影种子明确排除在 $`[q;v;z]`$ 之外，正是指这一组量。

初始投影站位取载体站位参考刚体的站位 $`s_B`$。该体以线路坐标给出初态，按线路几何篇第 3.8 节，$`s_B`$ 是其体原点投影目标函数的驻点，$`f''(s_B)>0`$ 时就是起动时刻的投影站位，种子与投影在起动瞬间一致。带闭链约束的系统在装配时可能移动该体（见[起动状态装配](../multibody_dynamics/STARTUP_STATE_ASSEMBLY.md)第 4.5 节）；种子仍取给定的 $`s_B`$，起动时刻的投影站位由它出发，按闭合后的体原点重新求得，两者之差主要取决于闭合位移沿线路切向的分量。给定的初始速度须使该体朝站位递增的方向运动，$`\mathbf e_1^{\mathsf T}\mathbf v_B>0`$。

这一安排的数学后果是：在一个内部步内种子固定，右端是 $`(t,y)`$ 的函数，与本步内的试算次序无关；跨步时种子随被接受的端点前移，局部分支得以延续，而线路几何层本身不保存任何时间历史。

## 4. 载体姿态与速率

### 4.1 换到轨型系

在 $`s_c`$ 处一次求出轨型系的位姿及其站位导数：中心线位置 $`\mathbf C(s_c)`$、姿态 $`R_{IT}`$、中心线导数 $`\mathbf C'(s_c)`$ 与每米转动率 $`\boldsymbol\omega_{IT}(s_c)`$，见线路几何篇第 3.4 节与第 4.3 节。以下 $`R_{IT}`$ 不带宗量时均指 $`R_{IT}(s_c)`$。载体的位置、速度与角速度换到 $`T`$：

```math
\mathbf r_B=R_{IT}^{\mathsf T}\left(\mathbf p_{Bo}-\mathbf C(s_c)\right),\qquad
\mathbf v_B=R_{IT}^{\mathsf T}\mathbf v_{IBo\_I},\qquad
\boldsymbol\omega_B=R_{IT}^{\mathsf T}\boldsymbol\omega_{IB\_I}.
```

$`\mathbf v_{IBo\_I}`$ 与 $`\boldsymbol\omega_{IB\_I}`$ 是多体层给出的体系相对世界系的空间速度，平动分量取在体原点，见[多体动力学方程](../multibody_dynamics/MULTIBODY_EQUATIONS_OF_MOTION.md)第 4.2 节。这三式只换基：$`\mathbf v_B`$、$`\boldsymbol\omega_B`$ 仍是惯性速度与惯性角速度，不是相对轨型系的速度，没有减去轨型系自身运动的运输项。这与单轮篇第 2 节的静止钢轨假设一致：钢轨固定在 $`I`$ 中，接触处的相对速度就是车轮材料的惯性速度，所以送入接触模型的必须是惯性速度。线路量同样换到 $`T`$：

```math
\mathbf c'=R_{IT}^{\mathsf T}\mathbf C'(s_c),\qquad
\boldsymbol\omega_T=R_{IT}^{\mathsf T}\boldsymbol\omega_{IT}(s_c).
```

因为 $`\mathbf C'`$ 沿 $`T`$ 的 $`x`$ 轴，精确算术下 $`\mathbf c'=(\sqrt{1+g^2},0,0)^{\mathsf T}`$；实现按上式由旋转形成，不代入这一闭式。

### 4.2 去自转的几何姿态

对 $`R_{TW}=R_{IT}^{\mathsf T}R_{IB}R_{BW}`$ 作基座第 4.4 节的 X-Z-Y 解析，得

```math
R_{TW}=R_x(\phi_w)\,R_z(\psi_w)\,R_y(\chi),\qquad \psi_w\in\left[-\tfrac{\pi}{2},\tfrac{\pi}{2}\right],
```

三个角的显式表达见位姿归约篇第 3.8 节。滚转与摇头保留，俯仰 $`\chi`$ 舍去，几何姿态按前两个角重建：

```math
\bar R_{TW}=R_x(\phi_w)\,R_z(\psi_w),\qquad R_{TW}=\bar R_{TW}\,R_y(\chi).
```

去掉自转的是这一步，不是常旋转 $`R_{BW}`$。刚性轮对的 $`R_{BW}`$ 是常量而车轮在转，$`R_{TW}`$ 里的自转全部落在 $`\chi`$ 中，只有舍去 $`\chi`$ 才能把它去掉；车轴体的 $`\chi`$ 是不自转体的小俯仰，同样被舍去。两类载体交给接触几何的型面姿态因此都不含绕车轴的转角，这是型面轴对称所允许的：轴对称型面绕车轴转动不改变其几何放置，见单轮篇第 3 节。

$`\bar R_{TW}`$ 有一个不依赖解析步骤的刻画。$`R_y(\chi)\mathbf e_2=\mathbf e_2`$，故车轴方向

```math
\mathbf a=R_{TW}\mathbf e_2=\bar R_{TW}\mathbf e_2=
\begin{bmatrix}-\sin\psi_w\\ \cos\phi_w\cos\psi_w\\ \sin\phi_w\cos\psi_w\end{bmatrix}
```

与 $`\chi`$ 无关，正是位姿归约篇第 3.4 节的 $`\mathbf a`$。在 $`\cos\psi_w>0`$ 时，$`\bar R_{TW}`$ 是形如 $`R_x(\cdot)R_z(\cdot)`$、摇头限于闭四分之一圈、把 $`\mathbf e_2`$ 转到 $`\mathbf a`$ 的唯一旋转：去自转的几何姿态由车轴方向唯一决定，与体系绕车轴转到了哪个相位无关。

### 4.3 载体站位速率

体原点位置可分解为 $`\mathbf p_{Bo}=\mathbf C(s_c)+R_{IT}(s_c)\,\mathbf r_B`$，投影使 $`\mathbf e_1^{\mathsf T}\mathbf r_B`$ 恒为零。按线路几何篇第 3.7 节，体原点惯性速度的纵向分量等于该节的 $`D`$ 乘以站位速率，于是

```math
\dot s_c=\frac{\mathbf e_1^{\mathsf T}\mathbf v_B}{\mathbf e_1^{\mathsf T}\left(\mathbf c'+\boldsymbol\omega_T\times\mathbf r_B\right)}.
```

分子是体原点惯性速度沿轨型系纵轴的分量；分母就是 $`\boldsymbol\rho=\mathbf r_B`$ 处的 $`D`$，在超高为零的平面曲线上退化为熟悉的 $`1-\kappa y_B`$，并等于 $`f''(s_c)/\lVert\mathbf C'(s_c)\rVert`$，在精确投影处与投影的正则性条件 $`f''>0`$ 同号。$`\dot s_c`$ 带符号，符号即行进方向。

纵坡通过上式分母中的 $`\mathbf c'`$ 影响站位速率。$`\dot s_c`$ 既用于计算轨型系的角速度，也直接作为蠕滑篇第 3.1 节参考速度的平动项。

### 4.4 相对角速度与俯仰率

轨型系 $`T`$ 随 $`s_c(t)`$ 移动，它在 $`I`$ 中的角速度是 $`\boldsymbol\omega_{IT}\dot s_c`$。载体相对轨型系的角速度在 $`T`$ 中为

```math
\boldsymbol\omega_{TB\_T}=\boldsymbol\omega_B-\boldsymbol\omega_T\,\dot s_c.
```

$`R_{BW}`$ 是常量，这也是 $`W`$ 相对 $`T`$ 的角速度。把它与已解析的 $`(\phi_w,\psi_w)`$ 一起送入位姿归约篇第 3.8 节的 X-Z-Y 速率逆映射，三个角速率中只保留俯仰率：

```math
\dot\chi=\frac{\omega_y\cos\phi_w+\omega_z\sin\phi_w}{\cos\psi_w},
```

其中 $`\omega_y`$、$`\omega_z`$ 是 $`\boldsymbol\omega_{TB\_T}`$ 的分量。滚转率与摇头率不进入下游。$`\chi`$ 在几何上被舍去，它的变化率却被保留：刚性轮对时 $`\dot\chi`$ 是车轮自转角（第三个 X-Z-Y 角）相对轨型系的变化率，车轴体时是该体相对轨型系的俯仰率。只有刚性轮对直接以它作为蠕滑参考转速。最后取该站位的平面曲率 $`\kappa=\kappa(s_c)`$，供第 6.2 节使用。

## 5. 接口运动学

### 5.1 刚性轮对

车轮刚体就是载体，车轮量就是载体量：

```math
\mathbf o_{\mathrm{wheel}}=\mathbf r_B,\qquad
\mathbf v_{\mathrm{wheel}}=\mathbf v_B,\qquad
\boldsymbol\omega_{\mathrm{wheel}}=\boldsymbol\omega_B,\qquad
\Omega=\dot\chi.
```

同一轮对的两侧接口共用这四个量，型面姿态也共用 $`\bar R_{TW}`$。

### 5.2 带独立旋转车轮的车轴体

车轮刚体不是载体。对车轮刚体重复第 4.1 节的三个换基，用的是载体的同一个 $`R_{IT}`$ 与同一个 $`\mathbf C(s_c)`$，得到车轮原点在 $`T`$ 中的位置 $`\mathbf o_{\mathrm{wheel}}`$、惯性速度 $`\mathbf v_{\mathrm{wheel}}`$ 与惯性角速度 $`\boldsymbol\omega_{\mathrm{wheel}}`$。车轮刚体自身的姿态不被读取：它的型面姿态是载体的 $`\bar R_{TW}`$，它的站位是载体的 $`s_c`$，它不单独投影。蠕滑参考转速取

```math
\Omega=-\dot q_j,
```

其中 $`\dot q_j`$ 是接口所命名回转副的广义速度，即 $`v`$ 中属于该回转副的那一个分量。

### 5.3 独立车轮参考转速的符号

第 2.2 节的回转副以载体为父体、车轮为子体。记其单位正轴在载体系中的分量为 $`\mathbf u_B`$。连接约定要求它在轮型面系中沿负 $`y`$ 轴，即 $`\mathbf u_W=R_{BW}^{\mathsf T}\mathbf u_B=-\mathbf e_2`$。由第 4.2 节的车轴方向 $`\mathbf a=R_{TW}\mathbf e_2`$ 得

```math
\boldsymbol\omega_{\mathrm{wheel}}-\boldsymbol\omega_B
=\dot q_j\,R_{TW}\mathbf u_W=-\dot q_j\,\mathbf a.
```

关节转动不改变车轴方向，车轮与载体可以共用 $`\bar R_{TW}`$。$`\mathbf a`$ 是 X-Z-Y 解析的第三转轴，在 $`\cos\psi_w\ne0`$ 时，上式唯一对应于滚转率、摇头率之差均为零，俯仰率之差为 $`-\dot q_j`$。

蠕滑参考转速取车轮相对载体绕车轴的转速，故

```math
\Omega=\mathbf a^{\mathsf T}
\left(\boldsymbol\omega_{\mathrm{wheel}}-\boldsymbol\omega_B\right)=-\dot q_j.
```

载体俯仰率不计入这个相对转速。计算接触处的材料速度和自旋时用完整的 $`\boldsymbol\omega_{\mathrm{wheel}}`$，其中保留了载体的角运动。

## 6. 接触输入

以下各量按接口逐个形成，所用固定几何量取自该接口所在侧。接触输入由三部分组成：轮型面基准的刚体运动、钢轨型面系的放置、四个位姿标量。

### 6.1 轮型面刚体运动

轮型面基准从载体原点沿去自转后的车轴方向伸出 $`\sigma`$，其速度由车轮刚体的量搬移得到：

```math
\mathbf o_W=\mathbf r_B+\sigma\,\bar R_{TW}\mathbf e_2=\mathbf r_B+\sigma\,\mathbf a,\qquad
\mathbf v_o=\mathbf v_{\mathrm{wheel}}+\boldsymbol\omega_{\mathrm{wheel}}\times\left(\mathbf o_W-\mathbf o_{\mathrm{wheel}}\right).
```

基准的位置以载体原点为起点：车轴与型面姿态都属于载体，基准因此落在载体的车轴上；刚性轮对时 $`\mathbf r_B=\mathbf o_{\mathrm{wheel}}`$。姿态取 $`\bar R_{TW}`$，角速度取 $`\boldsymbol\omega_{\mathrm{wheel}}`$。随刚体运动传入的两个标量为第 4.3 节的站位速率 $`\dot s_c`$ 与第 5 节的蠕滑参考转速 $`\Omega`$。第二式是刚体上两点速度的搬移，与[力元连接运动学与空间扳手](../force_elements/FORCE_ELEMENT_KINEMATICS_AND_WRENCHES.md)第 2.2 节同一公式，取的是车轮刚体上与基准重合的材料点。

这里要分清几何去自转与材料去自转。姿态 $`\bar R_{TW}`$ 不含自转，因为轴对称型面的放置不需要它；角速度 $`\boldsymbol\omega_{\mathrm{wheel}}`$ 含自转，因为单轮篇第 3 节在钢轨材料参考点处的材料速度 $`\mathbf v_o+\boldsymbol\omega_{\mathrm{wheel}}\times(\mathbf x_R-\mathbf o_W)`$ 需要它，力臂 $`\mathbf x_R-\mathbf o_W`$ 有径向分量，自转由此进入蠕滑。刚性轮对的基准点速度中的搬移项 $`\boldsymbol\omega_{\mathrm{wheel}}\times\sigma\mathbf a`$ 却不含自转率：把 $`\boldsymbol\omega_{\mathrm{wheel}}`$ 分解为沿车轴的分量与垂直于车轴的分量，$`\sigma\mathbf a`$ 与前者平行，叉积只剩后者的贡献；自转沿 $`\mathbf a`$，搬移项因此只由摇头、滚转与随线路转动的角速度分量决定。第 5.3 节轴向条件下独立车轮的关节转动同样沿 $`\mathbf a`$；车轮原点位于载体车轴上时结论相同。蠕滑篇第 3.1 节另用 $`\Omega`$ 与各斑的局部滚动半径形成轮周速度。

### 6.2 钢轨截面站位与放置

钢轨截面按位姿归约篇第 3.7 节选取站位。先在共享站位 $`s_c`$ 取该侧方向斜率 $`Y_\epsilon'=y_\epsilon'-\varsigma g_\epsilon'/2`$（右侧 $`\varsigma=+1`$，左侧 $`-1`$），修正载体摇头，再由修正后的方向给出站位初值：

```math
\psi_e=\psi_w-\arctan Y_\epsilon'(s_c),\qquad
s_e^{(0)}=s_c+\frac{-\sigma\sin\psi_e}{1-\kappa\left(y_B+\sigma\cos\psi_e\right)}.
```

分子是按 $`\psi_e`$ 算出的基准纵向伸出；分母是平面曲率修正因子，只在平面条件下与第 4.3 节站位速率的分母同形。$`s_c`$ 落在 $`I_T`$ 之外或没有不平顺场时，$`s_c`$ 处的斜率取零，$`\psi_e=\psi_w`$。

在任一站位 $`s`$ 上，钢轨截面按位姿归约篇第 3.3 节放置：以该接口的名义钢轨偏移 $`z_{r,i}`$ 作为型面原点的名义竖向坐标，由该站位的四个不平顺分量及方向、高低斜率得到 $`T(s)`$ 中的原点与姿态，再经 $`\mathbf C(s)`$ 与 $`R_{IT}(s)`$ 换到 $`T`$，得 $`\mathbf o_c`$ 与 $`R_{TT_\ell}`$。$`s`$ 是否在 $`I_T`$ 内与 $`s_c`$ 分别判定。随后形成轮型面基准在钢轨型面系中的坐标

```math
\mathbf c=R_{TT_\ell}^{\mathsf T}\left(\mathbf o_W-\mathbf o_c\right).
```

轨道站位约定下截面取在 $`s_e=s_e^{(0)}`$。型面坐标约定下以位姿归约篇第 3.7 节的割线迭代移动站位，每次重新放置截面，直到 $`|c_x|\le10^{-10}\ \mathrm m`$：轮型面基准与钢轨型面原点于是落在垂直于该处钢轨纵向的同一个横截面内。迭代所判定的是已含 $`\sigma`$ 的基准 $`\mathbf o_W`$ 的纵向坐标，截面的姿态在每个试探站位上重新求值，含线路方向、坡度、超高与不平顺斜率的变化。

钢轨截面的放置不读任何速度；钢轨没有材料速度，接触模型按单轮篇第 2 节取钢轨材料速度为零。

### 6.3 位姿标量

四个位姿标量按位姿归约篇第 3.5 节由 $`\mathbf c`$、$`\mathbf a'=R_{TT_\ell}^{\mathsf T}\mathbf a`$ 与 $`r_0`$ 读出。带独立旋转车轮时，车轴方向与基准位置仍取载体的量，不取车轮刚体的。

轮型面刚体运动、钢轨型面系的放置与四个位姿标量合起来就是单轮篇第 7.1 节的接触输入。求解器给出零个、一个或多个承载接触斑的载荷。

## 7. 等效体扳手

### 7.1 逐斑换点与累加

设某接口得到 $`K`$ 个承载的接触斑，$`K=0`$ 也允许。第 $`k`$ 个斑的轨对轮扳手 $`(\mathbf m_k,\mathbf f_{T,k})`$ 关于求解器给出的作用点 $`\mathbf x_k`$ 取矩、在 $`T`$ 中表达。单轮篇所述的模型以钢轨材料参考点 `R` 为作用点，且不输出斑内直接自旋力矩，$`\mathbf m_k=\mathbf 0`$，见该篇第 3、4 节；其他求解器可以给出别的作用点与非零的 $`\mathbf m_k`$，下式按一般形式写出。先按基座第 5.2 节把每个斑的扳手搬到车轮刚体原点：

```math
\boldsymbol\tau_k=\mathbf m_k+\left(\mathbf x_k-\mathbf o_{\mathrm{wheel}}\right)\times\mathbf f_{T,k},
```

力臂从新取矩点指向旧取矩点，与单轮篇第 5.1 节一致。再累加：

```math
\mathbf f_T=\sum_{k=1}^{K}\mathbf f_{T,k},\qquad
\boldsymbol\tau_T=\sum_{k=1}^{K}\boldsymbol\tau_k.
```

先搬再加的次序不可颠倒：关于不同点取矩的扳手不能相加。取矩点是车轮刚体的原点，不是型面基准 $`\mathbf o_W`$；带独立旋转车轮时按车轮刚体而非载体取，两者原点在空间中是否重合由连接决定，不改变取矩点的定义。$`K=0`$ 时两个和为零向量。

### 7.2 换基与写出

累加后的扳手仍在 $`T`$ 中，按基座第 5.2 节只换基不换点，旋到惯性系：

```math
\mathbf f^I=R_{IT}\,\mathbf f_T,\qquad
\boldsymbol\tau^I=R_{IT}\,\boldsymbol\tau_T.
```

用的是载体站位 $`s_c`$ 处的 $`R_{IT}`$，与第 4.1 节换入 $`T`$ 时同一个矩阵。结果写成一条作用于车轮刚体的体扳手条目：作用点是体系中的原点 $`\mathbf 0`$，表达系是世界系，力矩关于该点取，即

```math
\mathcal W^{I}_{\mathrm{wheel}\,o}=\left(\boldsymbol\tau^I,\ \mathbf f^I\right).
```

多体层如何接纳这条条目见[多体动力学方程](../multibody_dynamics/MULTIBODY_EQUATIONS_OF_MOTION.md)第 4.3 节：条目已在体原点，多体层只需累加到该刚体的空间力，广义力投影发生在前向动力学的递推中，不在本篇。每个接口恰写一条；无接触的接口写零扳手而不是不写，因此条目列表的长度与次序在构造时就固定，不随接触状态变化。

### 7.3 钢轨侧

单轮篇第 5.3 节的成对扳手含轨对轮与轮对轨两半；求解器接口只交回轨对轮一半，本篇也只消费这一半：钢轨是线路携带的几何，属于固定的世界，没有状态与惯量，多体树中没有可以承受轮对轨载荷的刚体，与单轮篇第 2 节的静止钢轨假设一致。因此接触力计划的全部输出就是每接口一条车轮体扳手，钢轨侧载荷不进入多体系统。

## 8. 名义钢轨偏移与有效滚动半径

### 8.1 竖向支承力

接口 $`i`$ 的竖向支承力定义为钢轨作用于车轮的合力沿 $`T`$ 的 $`-z`$ 方向的分量：

```math
F_i^{\uparrow}=-\,\mathbf e_3^{\mathsf T}\sum_{k=1}^{K}\mathbf f_{T,k}.
```

它在载体站位的轨型系中计量；计算结果中逐接口给出的竖向支承力就是这个量。

### 8.2 由目标轮载标定偏移

名义钢轨偏移 $`z_{r,i}`$ 把接口 $`i`$ 的钢轨型面沿型面原点的名义竖向整体移动，见位姿归约篇第 3.6 节。在一个给定的多体状态下，其余输入不变，$`F_i^{\uparrow}`$ 只是 $`z_{r,i}`$ 的函数：钢轨越高（偏移越负），互穿越深，支承力越大。标定就是对每个接口各解一个标量方程

```math
F_i^{\uparrow}(z_{r,i})=F_i^\ast,
```

其中 $`F_i^\ast`$ 是该车轮的目标轮载。各接口的方程互不耦合：状态固定时，一个接口的接触只依赖它自己的偏移。偏移限定在闭区间 $`[-2\ \mathrm{mm},\,2\ \mathrm{mm}]`$ 之内，方程只在这个区间上求解。

记残差 $`r_i(z)=F_i^{\uparrow}(z)-F_i^\ast`$。求解从区间的两个端点出发，$`z_a=-2\ \mathrm{mm}`$ 是钢轨较高的一端，$`z_b=+2\ \mathrm{mm}`$ 是较低的一端。目标须被两端的支承力夹住，即 $`r_i(z_a)\ge0\ge r_i(z_b)`$，也就是 $`F_i^{\uparrow}(-2\ \mathrm{mm})\ge F_i^\ast\ge F_i^{\uparrow}(+2\ \mathrm{mm})`$。条件不成立时标定以错误终止，指出接口名称、两端的支承力与目标。

区间随后用带 [Illinois 修正](https://doi.org/10.1007/BF01934364)的试位法收缩，两端的残差保持一正一负。两端各带一个权 $`w_a`$、$`w_b`$，初值是该端的残差。下一个试探点取两端按权连线的零点

```math
z^{+}=\frac{z_a\,w_b-z_b\,w_a}{w_b-w_a},
```

试探点不严格落在 $`(z_a,z_b)`$ 之内时改取区间中点。$`r_i(z^{+})>0`$ 时试探点替换 $`z_a`$，否则替换 $`z_b`$，被替换一端的权取新的残差。上一步替换的也是同一端时，另一端已连续两次被保留，它的权减半；试探点因此移向被保留的一端，这一端不致停滞。权只用于选取试探点。残差恰为零，或区间缩到相邻浮点数、不能再分时，迭代停止。每个试探点严格落在区间内并替换一端，区间逐步严格缩小，迭代在有限步内停止，不另设次数上限。

支承力对偏移有跳变：位姿变化时接触斑数跳变，分箱胜者的更替也使接触几何成为分段的，见[接触几何](CONTACT_GEOMETRY.md)第 5 节。区间收缩到残差变号的位置；支承力在该处跳变时，两侧的残差可以都不为零。标定的结果取两个端点与全部试探点中残差绝对值最小的一个；端点的残差最小时，结果在区间的边界上。最小残差超过 $`10^{-5}F_i^\ast`$ 时标定以错误终止，指出接口名称、目标与残差。$`10^{-5}`$ 是相对于目标轮载的容差，它容许支承力的数值跳变在最接近目标的试探点处留下的差。

标定只读取多体状态与投影种子。偏移与投影种子一样不属于连续状态：运行时上下文为每个接口各持一个偏移，未经标定时为零；右端求值只读取它，积分不改变它。

标定有两处使用，各在自己的状态上独立进行：

- 装配初始系统时，在写入初始状态 $`y_0`$ 之后标定一次，目标轮载取各轮对给定的左右目标值。右端此后使用的就是这一组偏移，见[起动状态装配](../multibody_dynamics/STARTUP_STATE_ASSEMBLY.md)第 5.4 节。
- 钢轨车辆起动状态的求解先在输入给定的位置与速度上标定一次，再在这组偏移下求各接口的有效滚动半径（第 8.3 节），由其中相应的接口确定各独立的转速，见[预载与起动状态的求解](../multibody_dynamics/PRELOAD_AND_RUNNING_START.md)第 5 节。

后一组偏移只在该求解之内使用，不在它给出的初始量之中；用这些初始量装配系统时，偏移按前一处在新的初始状态上重新标定。起动状态的求解在赋予运行速度之前标定，装配则在含这些速度的初始状态上标定；支承力经法向接近速度与蠕滑率依赖速度，两组偏移因此不必相同。

### 8.3 有效滚动半径

给定状态与偏移，每个接口的有效滚动半径由接触求解器在该接口的接触输入（第 6 节）上给出，见单轮篇第 7.3 节。它不进入右端；起动状态的求解由它确定车辆以给定速度起动时各独立的转速，见[预载与起动状态的求解](../multibody_dynamics/PRELOAD_AND_RUNNING_START.md)第 5 节。

## 9. 计算实现

一次求值分两段。第一段由多体状态形成各载体与各接口的运动学量，全部多体查询都在这一段：

1. 对每个载体：读体原点位姿，以种子作局部分支投影得到 $`s_c`$（第 3 节）。
2. 对每个载体：读体系空间速度，在 $`s_c`$ 处求轨型系位姿及其站位导数，形成 $`\mathbf r_B`$、$`\mathbf v_B`$、$`\boldsymbol\omega_B`$、$`(\phi_w,\psi_w)`$、$`\dot s_c`$、$`\dot\chi`$ 与 $`\kappa`$（第 4 节）。
3. 对每个接口：刚性轮对直接复用载体量；独立车轮读车轮刚体的位姿与空间速度并换到载体的 $`T`$，读回转副速度，形成 $`\Omega`$（第 5 节）。

第二段只读第一段准备好的量，对每个接口依次做三件事：

1. 形成接触输入：求截面站位的初值，重建 $`\bar R_{TW}`$ 并形成轮型面刚体运动，放置钢轨截面，型面坐标约定下迭代截面站位，再求四个位姿标量（第 6 节）。
2. 由接触求解器求出各承载接触斑的载荷。
3. 把各斑扳手搬到车轮原点、累加、旋到惯性系并写出（第 7 节）。

各接口的第二段彼此不交换数据：一个接口的结果只依赖第一段的输出、线路与不平顺场、该接口所在侧的固定几何量和它的名义钢轨偏移。

被接受的内部步端点另有一趟只做第一段第 1 步的求值：以当前种子为出发点重新投影全部载体并整体替换种子（第 3.2 节），不求速度、不求轨型系姿态、不求接触。

名义钢轨偏移的标定（第 8.2 节）与有效滚动半径的求取（第 8.3 节）都先做一遍第一段。标定随后对每个接口在每个试探偏移上重做第二段的第 1、2 步，由所得载荷求竖向支承力；状态固定，偏移只经钢轨截面的放置进入第二段。有效滚动半径的求取对每个接口做第二段的第 1 步，把接触输入交给求解器。

## 10. 数学性质与适用条件

- **局部分支的有效性。** 站位由种子标识的局部分支给出，不是全线最近点。前提是当前体原点位于某个满足 $`f''>0`$ 的正则根附近，且种子落在至多两次 Newton 校正可达的吸引域内；该域的大小依赖曲率、纵坡与体原点到中心线的距离，线路几何篇第 4.4 节未给出统一半径。种子随被接受的步前移，分支因此连续；线路几何层不保存历史。
- **右端的函数性质。** 种子与名义钢轨偏移固定时，从 $`(q,v)`$ 到体扳手的映射是确定的函数，投影结果不改变任何被积分的量；种子只在被接受的端点更新，右端在一个内部步内因此是 $`(t,y)`$ 的单值函数。
- **两个分母。** 站位速率的分母 $`\mathbf e_1^{\mathsf T}(\mathbf c'+\boldsymbol\omega_T\times\mathbf r_B)`$ 在精确投影处等于 $`f''(s_c)/\lVert\mathbf C'(s_c)\rVert`$，投影正则时为正；截面站位初值的分母 $`1-\kappa(y_B+\sigma\cos\psi_e)`$ 须非零，它趋近零时横向偏置到中心线站位的局部映射发生几何奇异，位姿归约篇第 5 节已列出。两者在无纵坡、无超高的平面曲线上同为 $`1-\kappa y`$ 形，分别采用体原点横坐标 $`y_B`$ 与站位映射中的横向坐标 $`y_B+\sigma\cos\psi_e`$；后者按 $`\psi_e`$ 而非 $`\psi_w`$ 形成，不是第 6.1 节真实型面基准的横坐标。
- **X-Z-Y 的奇点。** 姿态解析在 $`\cos\psi_w=0`$ 处奇异，俯仰率的分母同为 $`\cos\psi_w`$；解析把 $`\psi_w`$ 限制在闭的四分之一圈内。$`\lvert\psi_w\rvert=\pi/2`$ 意味着车轴沿线路纵向，是公式的边界而不是轨道车辆的运行姿态。第 5.3 节的唯一性论证同样要求 $`\cos\psi_w\ne0`$。
- **场的定义区。** 不平顺在各通道定义域之外与线路定义区间之外取零，$`s_c`$ 与各截面站位的区间判定彼此独立；边界处若位移非零，场在那里不连续，见位姿归约篇第 5 节。线路自身在定义区间外按切线延长，投影与轨型系在区间外仍有定义，只是不平顺为零。
- **几何去自转与材料去自转的区别。** 型面姿态 $`\bar R_{TW}`$ 不含自转，依据是型面轴对称；角速度 $`\boldsymbol\omega_{\mathrm{wheel}}`$ 含自转，依据是材料速度需要它。刚性轮对，以及车轮原点位于载体车轴上的独立车轮，基准点速度 $`\mathbf v_o`$ 中的搬移项不含自转率。蠕滑参考速度所用的转速 $`\Omega`$ 按第 5 节分别确定。对不轴对称的型面，舍去 $`\chi`$ 不再成立，本模型不覆盖。
- **速度的性质。** 送入接触模型的 $`\mathbf v_o`$ 与 $`\boldsymbol\omega_{\mathrm{wheel}}`$ 是惯性量在 $`T`$ 中的表达，不减运输项；唯一相对轨型系的量是形成俯仰率所用的 $`\boldsymbol\omega_{TB\_T}`$。这与钢轨固定在 $`I`$ 中相符：钢轨材料的惯性速度为零，轮材料的惯性速度就是相对速度。
- **单一轨型系。** 一个载体及其两侧接口的全部量都在 $`T(s_c)`$ 中表达，截面站位 $`s_e`$ 处的轨型系只进入钢轨截面的放置，经 $`\mathbf C(s_e)`$ 与 $`R_{IT}(s_e)`$ 换到 $`T`$；等效扳手也以 $`R_{IT}(s_c)`$ 旋回惯性系。$`s_e`$ 处的轨型系不用于表达任何速度。
- **截面站位的迭代。** 型面坐标约定下的割线迭代至多修正 8 次，达不到 $`10^{-10}\ \mathrm m`$ 的容差时求值以错误终止并指出接口名称，见位姿归约篇第 3.7 节。
- **标定的前提。** 名义钢轨偏移的标定要求目标轮载落在偏移 $`\pm2\ \mathrm{mm}`$ 两端的支承力之间。支承力对偏移可以有跳变，标定因此以残差最小的试探点为结果并检验其残差；给定状态的位姿与目标轮载相差过大时标定失败，偏移不会越出这一区间。
- **轴向条件。** 独立车轮取 $`\Omega=-\dot q_j`$ 的前提是回转副从载体体系直接连到车轮体系，且正轴沿轮型面系的 $`-\mathbf e_2`$。反向取轴会改变关节速率的符号。若轴线不平行于车轴，关节转动一般还会改变车轴方向，第 5.3 节共用型面姿态的条件便不成立。
- **常旋转的作用域。** $`R_{BW}`$ 只重新对准坐标轴，它不去自转、不含时间，也不改变体原点；型面基准的偏置 $`\sigma`$ 不是 $`R_{BW}`$ 的一部分，它在第 6.1 节沿去自转后的车轴方向 $`\mathbf a`$ 施加。

## 11. 源码映射

| 理论对象 | 主要实现 |
|---|---|
| 载体定义、回转副定义与接口定义 | `WheelRailContactCarrierDefinition`、`IndependentWheelRevoluteJointDefinition`、`WheelRailContactInterfaceDefinition`，见 [`wheel_rail_contact_force_plan.h`](../../../libs/forces/include/orvd/forces/wheel_rail_contact_force_plan.h) |
| 独立车轮的父子连接与轴向条件 | `RequireIndependentWheelJoint`，见 [`vehicle_contact_topology.cc`](../../../libs/configuration/src/vehicle_contact_topology.cc) |
| 初始投影站位取 $`s_B`$ 与正向起动 | 赋值见 [`assembled_vehicle_system.cc`](../../../libs/configuration/src/assembled_vehicle_system.cc)；`RequireForwardContactCarrier`，见 [`assemble_resolved_initial_context.cc`](../../../libs/configuration/src/assemble_resolved_initial_context.cc) |
| 接触求解器、每侧固定几何量与钢轨纵向原点约定 | `WheelRailContactRuntimePersonality`，见 [`wheel_rail_contact_runtime_personality.h`](../../../libs/wheel_rail_contact/include/orvd/wheel_rail_contact/wheel_rail_contact_runtime_personality.h)；`WheelRailPoseConstants`、`RailProfileOriginMode`，见 [`wheel_rail_pose.h`](../../../libs/wheel_rail_contact/include/orvd/wheel_rail_contact/wheel_rail_pose.h) |
| 载体与车轮刚体在世界系中的位姿与空间速度 | `MultibodyModel::CalcPoseInWorld`、`MultibodyModel::CalcBodyFrameSpatialVelocityRelativeToWorldExpressedInWorld`，见 [`multibody_model.h`](../../../libs/multibody_model/include/orvd/multibody_model/multibody_model.h) |
| 载体站位 $`s_c`$ 的局部分支投影 | `WheelRailContactForcePlan::EvaluateCarrierProjections`，见 [`wheel_rail_contact_force_plan.cc`](../../../libs/forces/src/wheel_rail_contact_force_plan.cc)；`TrackGeometry::ProjectPointOntoSeededBranch`，见 [`track_geometry.cc`](../../../libs/track_geometry/src/track_geometry.cc) |
| 种子的初值、右端只读与被接受端点的更新 | `SystemRuntimeContext` 的构造、`SystemInstance::UpdateWheelRailProjectionStationHints`，见 [`system_instance.cc`](../../../libs/system_assembly/src/system_instance.cc)；`CompiledSystemPlan::CalcStateTimeDerivatives`，见 [`compiled_system_plan.cc`](../../../libs/system_assembly/src/compiled_system_plan.cc)；`WheelRailContactForcePlan::CalcProjectionStationHints`，见 [`wheel_rail_contact_force_plan.cc`](../../../libs/forces/src/wheel_rail_contact_force_plan.cc)；`AdvanceToImpl`，见 [`system_continuous_state_advancer.cc`](../../../libs/integrators/src/system_continuous_state_advancer.cc) |
| 轨型系位姿及其站位导数 | `TrackGeometry::EvaluateTrackFrame`、`TrackFrameKinematics`，见 [`track_geometry.cc`](../../../libs/track_geometry/src/track_geometry.cc) 与 [`track_frame_pose.h`](../../../libs/track_geometry/include/orvd/track_geometry/track_frame_pose.h) |
| 换到轨型系、X-Z-Y 解析、站位速率与载体俯仰率 | `WheelRailContactForcePlan::CompleteCarrierKinematics`，见 [`wheel_rail_contact_force_plan.cc`](../../../libs/forces/src/wheel_rail_contact_force_plan.cc)；`ResolveRollYawPitch`、`ResolveRollYawPitchRates`，见 [`roll_yaw_pitch.cc`](../../../libs/wheel_rail_contact/src/roll_yaw_pitch.cc) |
| 接口运动学与蠕滑参考转速 $`\Omega`$ | `WheelRailContactForcePlan::CompleteInterfaceKinematics`，见 [`wheel_rail_contact_force_plan.cc`](../../../libs/forces/src/wheel_rail_contact_force_plan.cc) |
| $`\bar R_{TW}`$ 的重建、轮型面刚体运动、截面站位的确定、钢轨截面放置与位姿标量 | `WheelRailContactForcePlan::PrepareInterface`，见 [`wheel_rail_contact_force_plan.cc`](../../../libs/forces/src/wheel_rail_contact_force_plan.cc)；`PlaceRailSectionAtStation`、`RailAlignmentSlope`、`BuildContactPoseScalars`，见 [`wheel_rail_pose.cc`](../../../libs/wheel_rail_contact/src/wheel_rail_pose.cc)；`TrackIrregularityField`，见 [`track_irregularity_field.h`](../../../libs/wheel_rail_contact/include/orvd/wheel_rail_contact/track_irregularity_field.h)；`IrregularityOnLineAt`，见 [`track_irregularity_on_line.h`](../../../libs/forces/include/orvd/forces/track_irregularity_on_line.h) |
| 接触输入的三部分与逐斑载荷 | `WheelRailContactInput`、`RailProfileFrame`、`WheelProfileRigidMotion`、`ContactPatchLoad`，见 [`wheel_rail_contact_solver.h`](../../../libs/wheel_rail_contact/include/orvd/wheel_rail_contact/wheel_rail_contact_solver.h) |
| 接触求解器的求值 | `WheelRailContactSolver::Evaluate`，见 [`wheel_rail_contact_solver.h`](../../../libs/wheel_rail_contact/include/orvd/wheel_rail_contact/wheel_rail_contact_solver.h)；由 `WheelRailContactForcePlan::SolvePrepared` 调用，见 [`wheel_rail_contact_force_plan.cc`](../../../libs/forces/src/wheel_rail_contact_force_plan.cc) |
| 名义钢轨偏移的标定与有效滚动半径 | `WheelRailContactForcePlan::CalcNominalRailOffsets`、`CalcEffectiveRollingRadii`，见 [`wheel_rail_contact_force_plan.cc`](../../../libs/forces/src/wheel_rail_contact_force_plan.cc)；`WheelRailContactSolver::CalcEffectiveRollingRadius`，见 [`wheel_rail_contact_solver.h`](../../../libs/wheel_rail_contact/include/orvd/wheel_rail_contact/wheel_rail_contact_solver.h)；`SystemInstance::CalibrateNominalRailOffsets`、`SetNominalRailOffsets`，见 [`system_instance.cc`](../../../libs/system_assembly/src/system_instance.cc) |
| 标定的两处使用 | 装配：`CalibrateNominalRailOffsets`、`AssembleMechanicalSystem`，见 [`assemble_mechanical_system.cc`](../../../libs/configuration/src/assemble_mechanical_system.cc)，以及 `AssembleResolvedInitialContext`，见 [`assemble_resolved_initial_context.cc`](../../../libs/configuration/src/assemble_resolved_initial_context.cc)；起动状态的求解：`StartOnRails`，见 [`solve_running_start.cc`](../../../libs/equilibrium/src/solve_running_start.cc) |
| 竖向支承力 $`F_i^{\uparrow}`$ 的输出 | `WheelRailContactInterfaceObservation::vertical_support_force_on_wheel_newtons`，见 [`wheel_rail_contact_force_plan.h`](../../../libs/forces/include/orvd/forces/wheel_rail_contact_force_plan.h) |
| 逐斑换点、累加与换基 | `TransportWrench`、`RotateWrench`，见 [`contact_wrench.h`](../../../libs/wheel_rail_contact/include/orvd/wheel_rail_contact/contact_wrench.h) 与 [`contact_wrench.cc`](../../../libs/wheel_rail_contact/src/contact_wrench.cc) |
| 作用于车轮刚体的体扳手条目 | `AppliedBodyWrench`，见 [`multibody_applied_forces.h`](../../../libs/multibody_model/include/orvd/multibody_model/multibody_applied_forces.h) |
