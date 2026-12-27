[English](POINT_TO_POINT_HYSTERETIC_SPRING.en.md)

# 点对点迟滞弹簧

无质量轴向元件沿两个安装点的连线传力。其弹性中线与上下包络由伸缩量与名义力确定，伸缩速度控制包络之间的连续过渡。

## 1. 几何与本构

设两个安装点在同一惯性系中的位置为 $`\mathbf p_A,\mathbf p_C`$，定义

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

名义长度为 $`l_0>0`$，故 $`x>-l_0`$。长度与伸缩量的单位为 m，长度率的单位为 m/s。
标量轴力 $`F`$（N）以拉伸为正，正力使两个安装点相互靠近。

取有限参数：中线刚度 $`k\ge0`$（N/m）、无量纲迟滞比 $`0\le\eta\le1`$、过渡速度 $`\epsilon>0`$（m/s）。名义力 $`F_0`$（N）是名义长度处的弹簧力，受拉为正；它不是元件的固定参数，而是逐元件给定的起动量，不随时间演化，见[起动状态装配](../multibody_dynamics/STARTUP_STATE_ASSEMBLY.md)第 5.1 节。令

```math
S(\xi)=
\begin{cases}
-1,&\xi\le-1,
\\ \xi,&-1<\xi<1,
\\ 1,&\xi\ge1.
\end{cases}
```

弹簧力与本构为

```math
F_s(x)=kx+F_0,\qquad
F(x,v)=F_s(x)+F_h(x,v),\qquad
F_h(x,v)=\eta\,|F_s(x)|\,S(v/\epsilon).
```

迟滞项的幅值随弹簧力的大小变化，而不随伸缩量的大小变化：带预载的元件在名义长度处同样有迟滞。$`F_0=0`$ 时 $`F_s=kx`$，迟滞幅值为 $`\eta k|x|`$。力由当前的 $`x,v`$ 与 $`F_0`$ 确定，不引入独立演化的内部变量。$`l=0`$ 时连线方向无定义。

## 2. 包络与过渡

固定伸缩量时，力位于下、上包络之间：

```math
F_-(x)=F_s-\eta|F_s|,\qquad
F_+(x)=F_s+\eta|F_s|,\qquad
F_-(x)\le F(x,v)\le F_+(x).
```

$`v\le-\epsilon`$ 时取下包络，$`v\ge\epsilon`$ 时取上包络。速度带内为

```math
F(x,v)=F_s+\frac{\eta|F_s|}{\epsilon}v,
\qquad |v|\le\epsilon.
```

因此 $`F(x,0)=F_s(x)`$；弹簧力为零处，即 $`k>0`$ 且 $`F_0/k<l_0`$ 时的 $`x=-F_0/k`$，对任何 $`v`$ 都有 $`F=0`$。力在 $`F_s=0`$ 与 $`v=\pm\epsilon`$ 处连续，分段导数可发生跳变。
参数域保证

```math
F\,F_s\ge(1-\eta)F_s^2\ge0,
```

即轴力与弹簧力不异号；$`\eta<1`$ 且 $`F_s\ne0`$ 时二者同号，$`\eta=1`$ 时轴力在 $`|v|\ge\epsilon`$、$`F_sv<0`$ 的分支上为零。

在 $`|v|\ge\epsilon`$ 的分支上，$`F_sv>0`$ 对应 $`F=(1+\eta)F_s`$，$`F_sv<0`$ 对应 $`F=(1-\eta)F_s`$。
$`k>0`$ 时前者是弹簧力的大小增长的加载过程，后者是弹簧力的大小减小的卸载过程。这两个条件同时适用于拉伸与压缩。

## 3. 端点载荷、储能与耗散

作用于两安装点的力为

```math
\mathbf f_A=F\mathbf e,\qquad
\mathbf f_C=-F\mathbf e.
```

两端无附加力偶。合力为零，关于任意共同参考点的合矩为 $`-\mathbf d\times(F\mathbf e)=\mathbf0`$。
元件的端点总功率（W）为

```math
\mathcal P=\mathbf f_A\cdot\dot{\mathbf p}_A
+\mathbf f_C\cdot\dot{\mathbf p}_C=-Fv.
```

取弹性储能 $`U=\tfrac12kx^2+F_0x`$（J），以名义长度处为零点，有 $`\dot U=F_sv`$。耗散率（W）为

```math
\mathcal D=F_hv
=\eta\,|F_s|\,|v|\min\!\left(\frac{|v|}{\epsilon},1\right)\ge0,
\qquad
\mathcal P+\dot U+\mathcal D=0.
```

该恒等式给出两端总功率、储能变化与耗散之间的平衡。耗散非负由 $`\eta\ge0`$ 和 $`\epsilon>0`$ 保证；
$`\eta\le1`$ 进一步保证轴力与弹簧力不异号。

## 4. 循环耗能与速率依赖

对 $`x(T)=x(0)`$ 的闭合伸缩历程，储能净变化为零。输入元件的净功为

```math
E_{\mathrm{cyc}}=\oint F\,dx
=\int_0^T\mathcal D\,dt
=\eta\int_0^T|F_s|\,|v|
\min\!\left(\frac{|v|}{\epsilon},1\right)dt\ge0.
```

若历程从 $`a`$ 单调增至 $`b`$ 再单调返回 $`a`$，其中 $`-l_0<a<b`$，则

```math
E_{\mathrm{cyc}}\le2\eta\int_a^b|k\xi+F_0|\,d\xi.
```

右端为上下包络围成的面积；速度过渡带使实际回线位于包络之内。
$`F_0=0`$ 时该面积为 $`\eta k\bigl(b|b|-a|a|\bigr)`$，对称往返 $`a=-A,b=A`$（$`0<A<l_0`$）时为 $`2\eta kA^2`$。

固定 $`\epsilon`$，将同一光滑闭合伸缩路径均匀放慢，耗能随之不增，并在准静态极限趋于零。
这是因为 $`\sup|v|\to0`$ 时，上述积分中的速度因子一致趋于零，而路径的总变差保持不变。
迟滞回线因而具有速率依赖；饱和包络面积给出该单次往返的耗能上界。

## 5. 源码映射

| 理论对象 | 实现 |
|---|---|
| 两端与参数 $`l_0`$、$`k`$、$`\eta`$、$`\epsilon`$ | `PointToPointHystereticSpring`，见 [vehicle_force_elements.h](../../../libs/forces/include/orvd/forces/vehicle_force_elements.h) |
| 长度率、弹簧力、迟滞力与端点载荷 | `CalcPointToPointMotion`、`EvaluateHystereticPointToPoint`、`VehicleForcePlan::CalcAppliedForces`，见 [vehicle_force_plan.cc](../../../libs/forces/src/vehicle_force_plan.cc) |
| 名义力 $`F_0`$ | `SystemInstance::SetNominalForce`，见 [system_instance.h](../../../libs/system_assembly/include/orvd/system_assembly/system_instance.h) |
