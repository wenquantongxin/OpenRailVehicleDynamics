[中文](POINT_TO_POINT_HYSTERETIC_SPRING.md)

# Point-to-point hysteretic spring

A point-to-point hysteretic spring represents an elastic connection whose axial force can differ between extension and contraction. The axial force acts along the line joining the attachment points and is the sum of an elastic force and a hysteretic force. The maximum magnitude of the hysteretic force is proportional to the magnitude of the elastic force. Whenever it is nonzero, the hysteretic force opposes extension or contraction and dissipates energy.

This chapter states the constitutive law and the envelopes of the axial force, explains the influence of the nominal force, and derives the stored energy, the dissipation and an upper bound on the loss over one excursion and return from the power at the attachment points. It closes with the effect of the rate of motion on the loop area and the conditions of applicability. See [Force-element kinematics and spatial wrenches](FORCE_ELEMENT_KINEMATICS_AND_WRENCHES.en.md) for the kinematics and power relations.

## 1. Geometry and constitutive law

Notation for frames, relative motion, wrenches and power follows the chapter on force-element kinematics. All vectors here are expressed in the inertial frame. Let $`\mathbf p_A`$ and $`\mathbf p_C`$ be the positions of the reference attachment point $`A_o`$ and the opposite attachment point $`C_o`$. Denote the length by $`l`$, the unit vector from the reference to the opposite end by $`\mathbf e`$, the extension relative to nominal length $`l_0`$ by $`x`$ and its rate by $`v`$. Then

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

The direction of the line requires distinct points, so $`x>-l_0`$. Axial force $`F`$ is positive in tension, tending to draw the points together. The following quantities must be finite.

| Symbol | Meaning |
|---|---|
| $`l_0>0`$ | Nominal length, in m |
| $`k\ge0`$ | Spring stiffness, in N/m |
| $`0\le\eta\le1`$ | Dimensionless hysteresis ratio |
| $`\epsilon>0`$ | Transition speed, in m/s |
| $`F_0`$ | Nominal force, the elastic force at the nominal length, in N |

The nominal force $`F_0`$ is specified separately for each element and stays constant during motion; Section 5.1 of [Startup state assembly](../multibody_dynamics/STARTUP_STATE_ASSEMBLY.en.md) describes how it is given. For positive stiffness it can also be determined by the preload calculation, see Section 3 of [Solving for the preload and the start-up state](../multibody_dynamics/PRELOAD_AND_RUNNING_START.en.md). Besides the nominal force, the initial axial force depends on the initial length and extension rate.

The hysteretic force changes sign with the direction of motion. If it were expressed directly with the sign function $`\mathop{\mathrm{sgn}}(v)`$, the axial force would jump at every reversal at which the hysteretic amplitude is nonzero. The velocity regularization commonly used in models of Coulomb friction ([Marques et al., 2016](https://doi.org/10.1007/s11071-016-2999-3)) is adopted here, so that the hysteretic force varies continuously within the transition band $`|v|<\epsilon`$. For this purpose define the dimensionless function

```math
S(\xi)=
\begin{cases}
-1,&\xi\le-1,
\\ \xi,&-1<\xi<1,
\\ 1,&\xi\ge1.
\end{cases}
```

The elastic force $`F_s`$, hysteretic force $`F_h`$ and total axial force $`F`$ are related by

```math
F_s(x)=kx+F_0,\qquad
F(x,v)=F_s(x)+F_h(x,v),\qquad
F_h(x,v)=\eta\,|F_s(x)|\,S(v/\epsilon).
```

The maximum magnitude of the hysteretic force is $`\eta|F_s|`$, so the nominal force also affects the hysteresis. At the nominal length, $`x=0`$, the maximum magnitude is $`\eta|F_0|`$. For $`F_0=0`$ it is proportional to $`|x|`$ and vanishes at the nominal length. Once the nominal force is specified, the current $`x`$ and $`v`$ determine the axial force without a separate internal variable.

## 2. Envelopes and transition

At a given extension the lower and upper force envelopes $`F_-`$ and $`F_+`$ satisfy

```math
F_-(x)=F_s-\eta|F_s|,\qquad
F_+(x)=F_s+\eta|F_s|,\qquad
F_-(x)\le F(x,v)\le F_+(x).
```

For $`v\le-\epsilon`$ the force lies on the lower envelope, and for $`v\ge\epsilon`$ it lies on the upper one. Within the transition band the force interpolates linearly between them,

```math
F(x,v)=F_s+\frac{\eta|F_s|}{\epsilon}v,
\qquad |v|\le\epsilon.
```

Thus $`F(x,0)=F_s(x)`$. The expressions agree at $`v=\pm\epsilon`$. Wherever $`F_s=0`$ the envelopes meet and the axial force vanishes at every velocity. For $`k>0`$ the zero at $`x=-F_0/k`$ lies in the admissible range if and only if $`F_0/k<l_0`$. The force is continuous at these boundaries although its derivatives can jump.

The range of the hysteresis ratio gives

```math
F\,F_s\ge(1-\eta)F_s^2\ge0,
```

The axial force therefore never opposes the elastic force. For $`\eta<1`$ and $`F_s\ne0`$ their signs agree. For $`\eta=1`$ the hysteretic force exactly cancels the elastic force when $`|v|\ge\epsilon`$ and $`F_sv<0`$.

Loading and unloading are distinguished by the change in the magnitude of the elastic force. For $`k>0`$ and $`|v|\ge\epsilon`$, loading occurs when $`F_sv>0`$, so $`|F_s|`$ increases and $`F=(1+\eta)F_s`$. During unloading $`F_sv<0`$, so $`|F_s|`$ decreases and $`F=(1-\eta)F_s`$. This criterion applies in tension and compression alike.

## 3. Loads at the attachment points, stored energy and dissipation

Let $`\mathcal A,\mathcal C`$ denote the bodies that carry the reference end and the opposite end. The wrenches at the two ends, each applied at its own attachment point and expressed in the inertial frame I, are

```math
\mathcal W_{A_o}^{I}[\mathcal A]=(\mathbf 0,\ F\mathbf e),\qquad
\mathcal W_{C_o}^{I}[\mathcal C]=(\mathbf 0,\ -F\mathbf e).
```

The forces are equal, opposite and collinear, so their resultant force and their resultant moment about any point vanish and no additional moment is needed. The total power that the wrenches deliver to the two bodies is

```math
\mathcal P=F\mathbf e\cdot\dot{\mathbf p}_A
-F\mathbf e\cdot\dot{\mathbf p}_C=-Fv.
```

This is the negative of the power $`Fv`$ absorbed by the element, which satisfies the power-consistency condition in Section 4.5 of the chapter on force-element kinematics. With the nominal length as the zero of stored energy, take $`\mathcal V=\tfrac12kx^2+F_0x`$, so that $`\dot{\mathcal V}=F_sv`$. The hysteretic force dissipates the remaining absorbed power, and the dissipation rate $`\mathcal D`$ and the power balance are

```math
\mathcal D=F_hv
=\eta\,|F_s|\,|v|\min\!\left(\frac{|v|}{\epsilon},1\right)\ge0,
\qquad
\mathcal P+\dot{\mathcal V}+\mathcal D=0.
```

Nonnegative dissipation requires only $`\eta\ge0`$ and $`\epsilon>0`$. The upper bound $`\eta\le1`$ keeps the axial force from reversing relative to the elastic force. For $`k>0`$, or for $`k=0`$ with $`F_0\ge0`$, the stored energy is bounded below on $`x>-l_0`$ and the element is passive.

## 4. Energy loss per cycle, rate dependence and conditions of applicability

For a motion with $`x(T)=x(0)`$ the net change in stored energy vanishes. All net work supplied to the element over the cycle is dissipated,

```math
E_{\mathrm{cyc}}=\oint F\,dx
=\int_0^T\mathcal D\,dt
=\eta\int_0^T|F_s|\,|v|
\min\!\left(\frac{|v|}{\epsilon},1\right)dt\ge0.
```

If $`x`$ increases monotonically from $`a`$ to $`b`$ and returns monotonically to $`a`$, with $`-l_0<a<b`$,

```math
E_{\mathrm{cyc}}\le2\eta\int_a^b|k\xi+F_0|\,d\xi.
```

The right-hand side is the area between the envelopes over $`[a,b]`$. For $`F_0=0`$ it equals $`\eta k(b|b|-a|a|)`$. A symmetric excursion with $`a=-A`$, $`b=A`$ and $`0<A<l_0`$ then gives $`2\eta kA^2`$.

This area bounds the energy loss. The actual loss also depends on the rate of motion. Slowing the same smooth cycle uniformly at fixed $`\epsilon`$ leaves the total distance travelled unchanged and can only reduce the factor $`\min(|v|/\epsilon,1)`$ at each stage. As the maximum speed tends to zero this factor tends uniformly to zero, so the loop area vanishes in the quasistatic limit.

**Conditions of applicability.** Velocity regularization makes the hysteresis of the model rate-dependent within the transition band. If $`|v|\ge\epsilon`$ over most of the travel in a cycle, and the part of the envelope area that corresponds to motion within the transition band is a small fraction of the total area, the loss is close to the upper bound above and the loop is approximately independent of the rate. To represent rate-independent hysteresis with this model, $`\epsilon`$ should be much smaller than the extension and contraction speeds of interest. Within the transition band the hysteretic force decreases as the motion slows and is zero at rest. The model contains no static friction and cannot give the force that friction maintains at rest.

## 5. Source mapping

| Theoretical object | Implementation |
|---|---|
| Element type, attachment frames and parameters $`l_0`$, $`k`$, $`\eta`$, $`\epsilon`$ | `PointToPointHystereticSpring`, `PointToPointHystereticSpringParameters`, in [vehicle_force_elements.h](../../../libs/forces/include/orvd/forces/vehicle_force_elements.h) |
| Length $`l`$ and its rate $`v`$ | `CalcPointToPointMotion`, in [vehicle_force_plan.cc](../../../libs/forces/src/vehicle_force_plan.cc) |
| Elastic force $`F_s`$, hysteretic force $`F_h`$ and axial force $`F`$ | `EvaluateHystereticPointToPoint`, in [vehicle_force_plan.cc](../../../libs/forces/src/vehicle_force_plan.cc) |
| Force $`F\mathbf e`$ on the reference end in the inertial frame | `CalcForce`, in [vehicle_force_plan.cc](../../../libs/forces/src/vehicle_force_plan.cc) |
| Wrenches at the two ends | `VehicleForcePlan::CalcAppliedForces`, in [vehicle_force_plan.cc](../../../libs/forces/src/vehicle_force_plan.cc) |
| Nominal force $`F_0`$ | `SystemInstance::SetNominalForce`, in [system_instance.h](../../../libs/system_assembly/include/orvd/system_assembly/system_instance.h) |
