[English](POINT_TO_POINT_HYSTERETIC_SPRING.en.md)

# 点对点迟滞弹簧

点对点迟滞弹簧用来表示伸长与缩短时轴力可以不同的弹性连接。轴力沿两安装点的连线作用，是弹簧力与迟滞力之和。迟滞力的最大幅值与弹簧力的大小成正比。迟滞力不为零时，其方向总是阻碍伸缩运动，使元件耗散能量。

本篇给出本构关系与轴力的上下包络，说明名义力的影响，由两安装点的功率推导储能、耗散与一次往返的耗能上界，最后讨论运动速率对回线面积的影响与模型的适用条件。两端的运动学与功率关系见[力元连接运动学与空间扳手](FORCE_ELEMENT_KINEMATICS_AND_WRENCHES.md)。

## 1. 几何与本构

两端坐标系、相对运动、扳手与功率的记号沿用《力元连接运动学与空间扳手》。本篇的向量均在惯性系中表达。设参考端安装点 $`A_o`$ 与对端安装点 $`C_o`$ 的位置为 $`\mathbf p_A`$、$`\mathbf p_C`$。记长度为 $`l`$，由参考端指向对端的单位向量为 $`\mathbf e`$，相对名义长度 $`l_0`$ 的伸缩量为 $`x`$，伸缩速度为 $`v`$，则

```math
\mathbf d=\mathbf p_C-\mathbf p_A,\qquad
l=\|\mathbf d\|>0,\qquad
\mathbf e=\frac{\mathbf d}{l},\qquad
x=l-l_0,
```

```math
v=\dot x=\dot l
=\mathbf e\cdot(\dot{\mathbf p}_C-\dot{\mathbf p}_A).
```

两安装点重合时，连线方向无定义，故 $`x>-l_0`$。轴力 $`F`$ 以受拉为正，正力使两点趋于靠近。下列各量均须有限。

| 记号 | 含义 |
|---|---|
| $`l_0>0`$ | 名义长度，m |
| $`k\ge0`$ | 弹簧刚度，N/m |
| $`0\le\eta\le1`$ | 无量纲迟滞比 |
| $`\epsilon>0`$ | 过渡速度，m/s |
| $`F_0`$ | 名义力，即名义长度处的弹簧力，N |

名义力 $`F_0`$ 对每个元件分别给定，在运动中保持不变，给定的方式见[起动状态装配](../multibody_dynamics/STARTUP_STATE_ASSEMBLY.md)第 5.1 节。刚度为正时，它也可以由预载求解确定，见[预载与起动状态的求解](../multibody_dynamics/PRELOAD_AND_RUNNING_START.md)第 3 节。初始轴力除名义力外，还取决于初始长度和伸缩速度。

迟滞力随伸缩方向改变正负。若直接采用符号函数 $`\mathop{\mathrm{sgn}}(v)`$，在迟滞幅值不为零处换向时，轴力会发生跳变。这里采用库仑摩擦模型常用的速度正则化（[Marques et al., 2016](https://doi.org/10.1007/s11071-016-2999-3)），使迟滞力在 $`|v|<\epsilon`$ 的过渡带内连续变化。为此定义无量纲函数

```math
S(\xi)=
\begin{cases}
-1,&\xi\le-1,
\\ \xi,&-1<\xi<1,
\\ 1,&\xi\ge1.
\end{cases}
```

弹簧力 $`F_s`$、迟滞力 $`F_h`$ 与总轴力 $`F`$ 的关系为

```math
F_s(x)=kx+F_0,\qquad
F(x,v)=F_s(x)+F_h(x,v),\qquad
F_h(x,v)=\eta\,|F_s(x)|\,S(v/\epsilon).
```

迟滞力的最大幅值为 $`\eta|F_s|`$，名义力因而也影响迟滞。在名义长度处，即 $`x=0`$ 时，最大幅值为 $`\eta|F_0|`$。若 $`F_0=0`$，最大幅值与 $`|x|`$ 成正比，在名义长度处为零。给定名义力后，当前的 $`x`$ 与 $`v`$ 就能确定轴力，无须另设内变量。

## 2. 包络与过渡

给定伸缩量时，轴力的下包络 $`F_-`$ 和上包络 $`F_+`$ 满足

```math
F_-(x)=F_s-\eta|F_s|,\qquad
F_+(x)=F_s+\eta|F_s|,\qquad
F_-(x)\le F(x,v)\le F_+(x).
```

当 $`v\le-\epsilon`$ 时，力取下包络的值。当 $`v\ge\epsilon`$ 时，力取上包络的值。在过渡带内作线性插值，得到

```math
F(x,v)=F_s+\frac{\eta|F_s|}{\epsilon}v,
\qquad |v|\le\epsilon.
```

故 $`F(x,0)=F_s(x)`$。在 $`v=\pm\epsilon`$ 处，两侧的取值相同。在 $`F_s=0`$ 处，两条包络相交，任意速度下轴力都为零。若 $`k>0`$，零点 $`x=-F_0/k`$ 位于允许范围内的条件为 $`F_0/k<l_0`$。力在这些边界上连续，导数可以跳变。

由迟滞比的取值范围可得

```math
F\,F_s\ge(1-\eta)F_s^2\ge0,
```

所以轴力不会与弹簧力反向。若 $`\eta<1`$ 且 $`F_s\ne0`$，二者同号。若 $`\eta=1`$，则在 $`|v|\ge\epsilon`$ 且 $`F_sv<0`$ 时，迟滞力恰好抵消弹簧力。

区分加载与卸载要看弹簧力的大小怎样变化。当 $`k>0`$ 且 $`|v|\ge\epsilon`$ 时，$`F_sv>0`$ 表示加载，$`|F_s|`$ 增大，$`F=(1+\eta)F_s`$。反之，$`F_sv<0`$ 表示卸载，$`|F_s|`$ 减小，$`F=(1-\eta)F_s`$。这个判据对受拉与受压都适用。

## 3. 安装点载荷、储能与耗散

以 $`\mathcal A,\mathcal C`$ 表示参考端与对端所在的刚体。两端的扳手分别以各自的安装点为作用点，在惯性系 I 中表达为

```math
\mathcal W_{A_o}^{I}[\mathcal A]=(\mathbf 0,\ F\mathbf e),\qquad
\mathcal W_{C_o}^{I}[\mathcal C]=(\mathbf 0,\ -F\mathbf e).
```

两力大小相等、方向相反且共线，合力与关于任意点的合力矩均为零，无须附加力矩。两端扳手对两刚体的总功率为

```math
\mathcal P=F\mathbf e\cdot\dot{\mathbf p}_A
-F\mathbf e\cdot\dot{\mathbf p}_C=-Fv.
```

它等于元件吸收的功率 $`Fv`$ 的相反数，满足《力元连接运动学与空间扳手》第 4.5 节的功率一致性条件。以名义长度处为储能零点，取储能 $`\mathcal V=\tfrac12kx^2+F_0x`$，则 $`\dot{\mathcal V}=F_sv`$。其余吸收的功率由迟滞力耗散，故耗散率 $`\mathcal D`$ 与功率平衡式为

```math
\mathcal D=F_hv
=\eta\,|F_s|\,|v|\min\!\left(\frac{|v|}{\epsilon},1\right)\ge0,
\qquad
\mathcal P+\dot{\mathcal V}+\mathcal D=0.
```

耗散非负只需 $`\eta\ge0`$ 和 $`\epsilon>0`$。限制 $`\eta\le1`$ 的作用是保证轴力不会与弹簧力反向。当 $`k>0`$，或 $`k=0`$ 且 $`F_0\ge0`$ 时，储能在 $`x>-l_0`$ 上有下界，元件无源。

## 4. 循环耗能、速率依赖与适用条件

若一段伸缩运动满足 $`x(T)=x(0)`$，弹性储能的净变化为零。一个循环中输入元件的净功即为循环耗能，故

```math
E_{\mathrm{cyc}}=\oint F\,dx
=\int_0^T\mathcal D\,dt
=\eta\int_0^T|F_s|\,|v|
\min\!\left(\frac{|v|}{\epsilon},1\right)dt\ge0.
```

若 $`x`$ 从 $`a`$ 单调增至 $`b`$ 再单调返回 $`a`$，其中 $`-l_0<a<b`$，则

```math
E_{\mathrm{cyc}}\le2\eta\int_a^b|k\xi+F_0|\,d\xi.
```

右端为两条包络在区间 $`[a,b]`$ 内围成的面积。$`F_0=0`$ 时，该面积为 $`\eta k(b|b|-a|a|)`$。若再取对称往返 $`a=-A`$、$`b=A`$ 且 $`0<A<l_0`$，面积便为 $`2\eta kA^2`$。

这个面积给出耗能上界，实际耗能还取决于运动速率。保持 $`\epsilon`$ 不变，将同一光滑伸缩循环均匀放慢，行程总长不变，积分中的因子 $`\min(|v|/\epsilon,1)`$ 逐点不增。随着最大速率趋于零，这个因子一致趋于零，故准静态极限下回线面积也趋于零。

**适用条件。** 由于速度正则化，模型的迟滞在过渡带内与速率有关。若循环的大部分行程满足 $`|v|\ge\epsilon`$，且过渡带内的行程所对应的包络面积只占总面积的很小一部分，循环耗能就接近上述上界，回线近似与速率无关。用本模型近似与速率无关的迟滞时，$`\epsilon`$ 应远小于所关心的伸缩速率。进入过渡带后，运动越慢，迟滞力越小，静止时为零。模型不包含静摩擦，不能用来求静止时由摩擦保持的力。

## 5. 源码映射

| 理论对象 | 实现 |
|---|---|
| 力元的类型、两端与参数 $`l_0`$、$`k`$、$`\eta`$、$`\epsilon`$ | `PointToPointHystereticSpring`、`PointToPointHystereticSpringParameters`，见 [vehicle_force_elements.h](../../../libs/forces/include/orvd/forces/vehicle_force_elements.h) |
| 长度 $`l`$ 与伸缩速度 $`v`$ | `CalcPointToPointMotion`，见 [vehicle_force_plan.cc](../../../libs/forces/src/vehicle_force_plan.cc) |
| 弹簧力 $`F_s`$、迟滞力 $`F_h`$ 与轴力 $`F`$ | `EvaluateHystereticPointToPoint`，见 [vehicle_force_plan.cc](../../../libs/forces/src/vehicle_force_plan.cc) |
| 惯性系中参考端所受的力 $`F\mathbf e`$ | `CalcForce`，见 [vehicle_force_plan.cc](../../../libs/forces/src/vehicle_force_plan.cc) |
| 作用于两端的扳手 | `VehicleForcePlan::CalcAppliedForces`，见 [vehicle_force_plan.cc](../../../libs/forces/src/vehicle_force_plan.cc) |
| 名义力 $`F_0`$ | `SystemInstance::SetNominalForce`，见 [system_instance.h](../../../libs/system_assembly/include/orvd/system_assembly/system_instance.h) |
