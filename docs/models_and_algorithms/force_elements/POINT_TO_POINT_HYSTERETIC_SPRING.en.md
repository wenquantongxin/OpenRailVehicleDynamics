[简体中文](POINT_TO_POINT_HYSTERETIC_SPRING.md)

# Point-to-point hysteretic spring

A massless axial element transmits force along the line joining two attachment points. Extension and the nominal force determine its elastic centreline and upper and lower envelopes; extension rate controls the continuous transition between the envelopes.

## 1. Geometry and constitutive law

Let $`\mathbf p_A,\mathbf p_C`$ be the attachment-point positions in the same inertial frame. Define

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

The nominal length is $`l_0>0`$, so $`x>-l_0`$. Length and extension are measured in m, and length rate in m/s.
The scalar axial force $`F`$ (N) is positive in tension: a positive force pulls the attachment points together.

The finite parameters are centreline stiffness $`k\ge0`$ (N/m), dimensionless hysteresis ratio $`0\le\eta\le1`$, and transition speed $`\epsilon>0`$ (m/s). The nominal force $`F_0`$ (N) is the spring force at the nominal length, positive in tension; it is not a fixed parameter of the element but a start-up quantity given for each element, and it does not evolve in time; see Section 5.1 of [Startup state assembly](../multibody_dynamics/STARTUP_STATE_ASSEMBLY.en.md). Let

```math
S(\xi)=
\begin{cases}
-1,&\xi\le-1,
\\ \xi,&-1<\xi<1,
\\ 1,&\xi\ge1.
\end{cases}
```

The spring force and the constitutive law are

```math
F_s(x)=kx+F_0,\qquad
F(x,v)=F_s(x)+F_h(x,v),\qquad
F_h(x,v)=\eta\,|F_s(x)|\,S(v/\epsilon).
```

The amplitude of the hysteresis term varies with the magnitude of the spring force, not with the magnitude of the extension: a preloaded element has hysteresis at its nominal length as well. For $`F_0=0`$, $`F_s=kx`$ and the hysteresis amplitude is $`\eta k|x|`$. The current $`x,v`$ and $`F_0`$ determine the force, with no independently evolving internal variable. The attachment-line direction is undefined at $`l=0`$.

## 2. Envelopes and transition

At a fixed extension, the force lies between the lower and upper envelopes:

```math
F_-(x)=F_s-\eta|F_s|,\qquad
F_+(x)=F_s+\eta|F_s|,\qquad
F_-(x)\le F(x,v)\le F_+(x).
```

The lower envelope is attained for $`v\le-\epsilon`$, and the upper envelope for $`v\ge\epsilon`$. Within the speed band,

```math
F(x,v)=F_s+\frac{\eta|F_s|}{\epsilon}v,
\qquad |v|\le\epsilon.
```

Thus $`F(x,0)=F_s(x)`$; where the spring force is zero, that is, at $`x=-F_0/k`$ when $`k>0`$ and $`F_0/k<l_0`$, $`F=0`$ for every $`v`$. The force is continuous at $`F_s=0`$ and $`v=\pm\epsilon`$, where the piecewise derivatives may jump.
The parameter domain ensures

```math
F\,F_s\ge(1-\eta)F_s^2\ge0,
```

that is, the axial force and the spring force are never of opposite sign; for $`\eta<1`$ and $`F_s\ne0`$ they have the same sign, and for $`\eta=1`$ the axial force is zero on the branch with $`|v|\ge\epsilon`$ and $`F_sv<0`$.

On the branches with $`|v|\ge\epsilon`$, $`F_sv>0`$ gives $`F=(1+\eta)F_s`$ and $`F_sv<0`$ gives $`F=(1-\eta)F_s`$.
When $`k>0`$ the former is loading, in which the magnitude of the spring force grows, and the latter is unloading, in which it decreases. These conditions apply to both tension and compression.

## 3. Attachment loads, storage and dissipation

The forces applied at the two attachment points are

```math
\mathbf f_A=F\mathbf e,\qquad
\mathbf f_C=-F\mathbf e.
```

There are no additional endpoint couples. The resultant force is zero, and the resultant moment about any common reference point is $`-\mathbf d\times(F\mathbf e)=\mathbf0`$.
The total endpoint power delivered by the element (W) is

```math
\mathcal P=\mathbf f_A\cdot\dot{\mathbf p}_A
+\mathbf f_C\cdot\dot{\mathbf p}_C=-Fv.
```

With elastic storage $`U=\tfrac12kx^2+F_0x`$ (J), taken as zero at the nominal length, its rate is $`\dot U=F_sv`$. The dissipation rate (W) is

```math
\mathcal D=F_hv
=\eta\,|F_s|\,|v|\min\!\left(\frac{|v|}{\epsilon},1\right)\ge0,
\qquad
\mathcal P+\dot U+\mathcal D=0.
```

This identity balances total endpoint power, change in stored energy and dissipation. Non-negative dissipation follows from $`\eta\ge0`$ and $`\epsilon>0`$;
the additional bound $`\eta\le1`$ ensures that the axial force and the spring force are never of opposite sign.

## 4. Cycle dissipation and rate dependence

For a closed extension history with $`x(T)=x(0)`$, the net change in stored energy is zero. The net work supplied to the element is

```math
E_{\mathrm{cyc}}=\oint F\,dx
=\int_0^T\mathcal D\,dt
=\eta\int_0^T|F_s|\,|v|
\min\!\left(\frac{|v|}{\epsilon},1\right)dt\ge0.
```

For one monotone excursion from $`a`$ to $`b`$ and back to $`a`$, with $`-l_0<a<b`$,

```math
E_{\mathrm{cyc}}\le2\eta\int_a^b|k\xi+F_0|\,d\xi.
```

The right-hand side is the area enclosed by the two envelopes; the speed-transition band keeps the actual loop within them.
For $`F_0=0`$ this area is $`\eta k\bigl(b|b|-a|a|\bigr)`$, and for a symmetric excursion $`a=-A,b=A`$ ($`0<A<l_0`$) it is $`2\eta kA^2`$.

At fixed $`\epsilon`$, uniformly slowing the same smooth closed extension path makes the dissipated energy non-increasing, with a zero quasistatic limit.
Indeed, as $`\sup|v|\to0`$, the speed factor in the integral above converges uniformly to zero while the path's total variation remains unchanged.
The hysteresis loop is therefore rate dependent; the saturated envelope area bounds the dissipation of that single excursion.

## 5. Source mapping

| Theoretical object | Implementation |
|---|---|
| Endpoints and parameters $`l_0`$, $`k`$, $`\eta`$, $`\epsilon`$ | `PointToPointHystereticSpring`, in [vehicle_force_elements.h](../../../libs/forces/include/orvd/forces/vehicle_force_elements.h) |
| Length rate, spring force, hysteresis force and attachment loads | `CalcPointToPointMotion`, `EvaluateHystereticPointToPoint`, `VehicleForcePlan::CalcAppliedForces`, in [vehicle_force_plan.cc](../../../libs/forces/src/vehicle_force_plan.cc) |
| Nominal force $`F_0`$ | `SystemInstance::SetNominalForce`, in [system_instance.h](../../../libs/system_assembly/include/orvd/system_assembly/system_instance.h) |
