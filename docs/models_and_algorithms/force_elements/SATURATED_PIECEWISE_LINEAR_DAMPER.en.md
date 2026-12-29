[中文](SATURATED_PIECEWISE_LINEAR_DAMPER.md)

# Odd-symmetric saturated piecewise-linear damper

An odd-symmetric saturated piecewise-linear damper has the same characteristic in extension and compression and a constant limiting force at high speed. The force–velocity relation acts along one axis of the reference-end frame. Specifying the curve for nonnegative velocities suffices, since reversing the motion reverses the force.

This chapter constructs the force law from the curve points, derives the wrenches and dissipation rate, and explains how the damper can dissipate energy even where the curve slopes downwards. See [Force-element kinematics and spatial wrenches](FORCE_ELEMENT_KINEMATICS_AND_WRENCHES.en.md) for the kinematics and power relations.

## 1. Element and notation

### 1.1 Attachment frames and axis of action

The reference-end frame A and the opposite-end frame C are fixed to bodies $`\mathcal A`$ and $`\mathcal C`$, respectively. The damping force acts along axis $`j`$ of A, with $`j=1,2,3`$ denoting the x, y and z axes of A, the longitudinal, lateral and vertical axes of action. This axis rotates with A and is generally oblique to the line joining the attachment points.

### 1.2 Notation

The notation for the two frames, relative motion, wrenches and power follows the chapter on force-element kinematics. Matrix entries and standard basis vectors follow [Conventions and notation](../CONVENTIONS_AND_NOTATION.en.md).

| Symbol | Meaning |
|---|---|
| $`u`$, $`w`$ | Relative velocity along the axis and its magnitude $`w=\lvert u\rvert`$ |
| $`(u_i,g_i)`$ | Point $`i`$ on the nonnegative half of the curve, with velocity in m/s and force in N |
| $`c_i`$ | Slope of segment $`i`$, the tangent damping coefficient of that segment |
| $`g(w)`$, $`F(u)`$ | Force magnitude at speed $`w`$ and signed force component on the reference end |

### 1.3 Positive directions of velocity and force

Positive $`u`$ denotes motion of the opposite end relative to the reference end along the positive axis. Positive $`F`$ denotes a force on the reference end in that same direction. The opposite end experiences the reverse force, so like signs of $`F`$ and $`u`$ mean that damping opposes relative motion.

## 2. Model and derivation

### 2.1 Curve $`g`$ for nonnegative velocities

Specify the curve by $`n+1`$ points $`(u_i,g_i)`$ with finite velocities and forces satisfying

```math
0=u_0< u_1<\cdots< u_n,
\qquad
g_i\ge0\ (i=0,\dots,n),
\qquad
g_0=0,
\qquad n\ge1.
```

The slope between adjacent points is

```math
c_i=\frac{g_i-g_{i-1}}{u_i-u_{i-1}},\qquad i=1,\dots,n.
```

Linear interpolation between points and constant continuation beyond the last point give

```math
g(w)=
\begin{cases}
g_{i-1}+c_i\left(w-u_{i-1}\right),& u_{i-1}\le w\le u_i,\quad i=1,\dots,n,
\\ g_n,& w>u_n.
\end{cases}
```

Adjacent segments agree at their common point, where both give $`g_i`$. The curve is also continuous at its last point, with zero slope to the right.

### 2.2 Odd extension and the force law near zero

Extending the curve by point symmetry about the origin gives the force law for all velocities,

```math
F(u)=\mathop{\mathrm{sgn}}(u)\,g(|u|),
\qquad
F(0)=0,
\qquad
F(-u)=-F(u).
```

Since $`g_0=0`$, the two halves join continuously at the origin. Substitution of the first segment gives

```math
F(u)=c_1\,u,\qquad |u|\le u_1,
```

so $`F'(0)=c_1`$ and there is no corner at the origin. A positive force at the first point would introduce a jump of $`2g_0`$ under odd extension.

### 2.3 Force bounds and tangent damping

Interpolation within a segment gives a convex combination of its end values. Hence $`0\le g(w)\le\max_i g_i`$ and $`F(u)u=|u|g(|u|)\ge0`$. At $`|u|\ge u_n`$ the force magnitude is constant at $`g_n`$.

The point values may decrease as speed increases. On a descending segment $`c_i<0`$, yet the force still has the sign of the velocity or is zero. The saturation value $`g_n`$ can also be below the peak force.

### 2.4 Axial relative velocity and force on the reference end

In A let $`\mathbf d_A`$ be the vector from the reference attachment point to the opposite attachment point. Project its derivative $`\mathbf u_A=\dot{\mathbf d}_A`$ onto the axis of action and apply the force along that axis,

```math
u=\mathbf e_j\cdot\mathbf u_A=u_{A,j},
\qquad
\mathbf f_A=F(u)\,\mathbf e_j .
```

The velocity $`\mathbf u_A`$ already has the transport term due to rotation of A subtracted. The projection of this term onto the axis vanishes when the axis lies along the line joining the attachment points. In general this projection is nonzero, and projecting the difference between the absolute velocities of the attachment points directly then gives a wrong damping force.

### 2.5 Wrenches at the two ends

Transform the force on the reference end to the inertial frame I. Let $`\mathbf d_I`$ point from attachment point $`A_o`$ to $`C_o`$. The forces at the two points are equal and opposite, and the reference end also carries an additional moment,

```math
\mathbf f_I=R_{IA}\mathbf f_A=F(u)\,R_{IA}\mathbf e_j,
\qquad
\mathcal W_{A_o}^{I}[\mathcal A]=\left(\mathbf d_I\times\mathbf f_I,\ \mathbf f_I\right),
\qquad
\mathcal W_{C_o}^{I}[\mathcal C]=\left(\mathbf 0,\ -\mathbf f_I\right).
```

About $`A_o`$ the force on the opposite end produces a moment $`-\mathbf d_I\times\mathbf f_I`$ that cancels the additional moment. The resultant force and the resultant moment about any point therefore vanish.

### 2.6 Power-consistency condition

The power of the additional moment accounts for the transport term in the velocity. Including this moment, the total power delivered by the wrenches to the bodies is

```math
\mathcal P=-\mathbf f_A\cdot\mathbf u_A=-F(u)\,\mathbf e_j\cdot\mathbf u_A=-F(u)\,u=-|u|\,g(|u|)\le0 .
```

This is the negative of the power $`F(u)u`$ absorbed by the damper, which satisfies the power-consistency condition in Section 4.5 of the chapter on force-element kinematics. Dissipation vanishes only when $`u=0`$ or $`g(|u|)=0`$. This follows from the nonnegative values of $`g`$ regardless of the signs of the slopes.

## 3. Computation

### 3.1 Velocity input

Compute $`u=u_{A,j}`$ from the relative motion and locate the speed $`w=|u|`$ on the curve. The force depends only on the current axial relative velocity and requires no internal variable.

### 3.2 Interpolation and saturation

For $`w\ge u_n`$ use $`g_n`$. Otherwise, starting at $`i=1`$, find the first point with $`w\le u_i`$. Set $`\lambda=(w-u_{i-1})/(u_i-u_{i-1})`$ and compute $`g(w)=g_{i-1}+\lambda(g_i-g_{i-1})`$.

At an interior point use the end value of the segment on the left, and at the last point use the saturation value. Each agrees with the adjoining segment. Finally take $`F=-g(w)`$ for $`u<0`$ and $`F=g(w)`$ otherwise, giving zero force at rest.

### 3.3 Loads at the two ends

Multiply column $`j`$ of $`R_{IA}`$ by $`F`$ to get the force on the reference end. Compute the additional moment from the separation of the attachment points to obtain the wrenches of Section 2.5.

## 4. Mathematical properties and conditions of applicability

**Applicability.** Odd symmetry requires the same characteristic in extension and compression. The axis is fixed to the reference end, so interchanging the ends generally changes the damping force. The element only dissipates energy and has no stored energy, nominal force or hysteresis. For relaxation due to compliance in series, see [Series spring-viscous-damper element](SERIES_SPRING_VISCOUS_DAMPER.en.md).

**Linearization.** On the first segment the response is that of a linear viscous damper along the selected axis. The tangent damping coefficient is $`c_i`$ on each subsequent segment and zero in saturation. At an operating point on a descending segment an increase in velocity gives a negative force increment, so the element acts as negative damping on small perturbations. The total power of the two wrenches is still nonpositive, and the element still dissipates energy.

**Dissipation potential.** The integral $`\Phi(u)=\int_0^u F(\xi)\,d\xi=\int_0^{|u|}g(w)\,dw`$ defines a nonnegative, even, piecewise quadratic function with a continuous derivative $`\Phi'=F`$. It is convex if and only if all $`c_i\ge0`$.

**Smoothness.** The force law is continuous on the entire velocity axis with Lipschitz constant $`\max_i|c_i|`$. Corners occur only at points with unequal slopes on either side and at their reflections. When such a point is crossed the force remains continuous, but the velocity derivative of the right-hand side of the equations of motion can jump.

**Special cases.** For $`n=1`$ the linear damping force saturates at $`|u|=u_1`$. If all point values are zero the element has no effect on motion.

## 5. Source mapping

| Theoretical object | Principal implementation |
|---|---|
| Element type, attachment frames and curve points | `SaturatedPiecewiseLinearDamper`, `SaturatedPiecewiseLinearDamperParameters`, `SaturatedPiecewiseLinearDamperPoint`, in [`vehicle_force_elements.h`](../../../libs/forces/include/orvd/forces/vehicle_force_elements.h) |
| Axis of action | `ForceElementAxis`, in [`vehicle_force_elements.h`](../../../libs/forces/include/orvd/forces/vehicle_force_elements.h) |
| Conditions on the curve points | `ValidateSaturatedDamperCurve`, in [`vehicle_force_plan.cc`](../../../libs/forces/src/vehicle_force_plan.cc) |
| Relative velocity, reference-end attitude and separation of the attachment points | `CalcRelativeMotion`, in [`vehicle_force_plan.cc`](../../../libs/forces/src/vehicle_force_plan.cc) |
| Linear interpolation, saturation and odd extension | `EvaluateValidatedSaturatedDamperCurve`, in [`vehicle_force_plan.cc`](../../../libs/forces/src/vehicle_force_plan.cc) |
| Public function for the scalar force law $`F(u)`$ | `VehicleForcePlan::SaturatedPiecewiseLinearDamperForce`, in [`vehicle_force_plan.h`](../../../libs/forces/include/orvd/forces/vehicle_force_plan.h) |
| Force $`\mathbf f_A`$ on the reference end | `CalcForce`, in [`vehicle_force_plan.cc`](../../../libs/forces/src/vehicle_force_plan.cc) |
| Force in the inertial frame, additional moment at the reference end and wrenches at the two ends | `VehicleForcePlan::CalcAppliedForces`, in [`vehicle_force_plan.cc`](../../../libs/forces/src/vehicle_force_plan.cc) |
| Representation of the wrench and the body coordinates of its point of application | `AppliedBodyWrench`, `BodyFixedPoint`, in [`multibody_applied_forces.h`](../../../libs/multibody_model/include/orvd/multibody_model/multibody_applied_forces.h) |
