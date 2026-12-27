[中文](TYRE_ROAD_CONTACT_PACEJKA_SIMILARITY.md)

# Tyre-road contact: the Pacejka similarity model

This chapter explains how ORVD obtains the force and moment acting on one tyre on a level road from the pose and velocity of its wheel. The model is a single-contact-point steady-state force law with one lateral relaxation state: the normal force comes from a linear spring and damper, the longitudinal and lateral forces come from one reference curve by similarity scaling, and the lateral force, after first-order relaxation, is combined with the longitudinal and normal forces into a wrench acting at the wheel centre.

## 1. Scope

The object is the contact between one tyre and the road. The inputs are the wheel-centre position, wheel-centre velocity, angular velocity and axle direction of the wheel body, the unit normal of the road with its longitudinal and lateral friction coefficients, and the lateral-force state of the tyre; the outputs are one wrench acting at the wheel centre and the derivative of the lateral-force state.

The idea of similarity scaling is in Section 4.2 of [Chapter 4](https://doi.org/10.1016/B978-0-08-097016-5.00004-8) of Pacejka, *Tire and Vehicle Dynamics*; theoretical slip and the brush model are in [Chapter 3](https://doi.org/10.1016/B978-0-08-097016-5.00003-6) of that book, and single-contact-point relaxation in [Chapter 7](https://doi.org/10.1016/B978-0-08-097016-5.00007-3). The reference curve of Section 6.1 is the specific form this library uses.

Road unevenness, lift-off, zero speed and a locked wheel are outside this chapter, see Section 10. How the loads enter the multibody equations is in Section 7 of [Multibody equations of motion](../multibody_dynamics/MULTIBODY_EQUATIONS_OF_MOTION.en.md), and the initial value of the state in [Startup state assembly](../multibody_dynamics/STARTUP_STATE_ASSEMBLY.en.md).

## 2. Notation

The world frame, units and the writing of wrenches follow [Conventions and notation](../CONVENTIONS_AND_NOTATION.en.md). The table lists only the notation this chapter adds.

| Symbol | Meaning | Unit |
|---|---|---|
| $`\mathbf n`$ | Unit normal of the road, pointing upward | — |
| $`\mathbf a`$ | Unit vector of the spin axis, pointing to the wheel's left | — |
| $`\mathbf e_x`$, $`\mathbf e_y`$ | Forward and leftward axes of the contact axes, in the road plane | — |
| $`\gamma`$ | Camber angle | rad |
| $`h`$, $`\delta`$ | Height of the wheel centre above the road; radial deflection | m |
| $`r_0`$, $`r_e`$, $`k_r`$ | Free radius, effective rolling radius, effective-radius coefficient | m, m, — |
| $`c_z`$, $`d_z`$ | Vertical stiffness and vertical damping | N/m, N·s/m |
| $`F_z`$ | Normal force, positive upward from the road on the tyre | N |
| $`\Omega`$ | Component of the wheel's absolute angular velocity along the spin axis | rad/s |
| $`v_x`$, $`v_y`$ | Components of the wheel-centre velocity along $`\mathbf e_x`$ and $`\mathbf e_y`$ | m/s |
| $`\kappa`$, $`\tan\alpha`$ | Longitudinal slip; tangent of the sideslip angle | — |
| $`\sigma_x`$, $`\sigma_y`$, $`\sigma`$ | Longitudinal and lateral theoretical slips and their resultant | — |
| $`F_{z0}`$, $`\mu_0`$, $`F_0`$ | Nominal load, nominal friction coefficient and nominal friction force $`F_0=\mu_0F_{z0}`$ | N, —, N |
| $`C_x`$, $`C_y`$, $`C_y'`$ | Longitudinal and lateral slip stiffness parameters at the nominal load, slope of the lateral slip stiffness with load | N, N, — |
| $`\sigma_s`$, $`F_s`$, $`F_\infty`$ | Sliding slip of the reference curve, the sliding-force parameter and the asymptotic-force parameter | —, N, N |
| $`\mu_x`$, $`\mu_y`$ | Longitudinal and lateral friction coefficients of the road | — |
| $`\Phi(s)`$ | Reference curve | N |
| $`p`$, $`w`$, $`a`$, $`t`$ | Inflation pressure, nominal width, contact half-length and pneumatic trail | Pa, m, m, m |
| $`\ell`$ | Lateral relaxation length | m |
| $`c_y`$, $`f_r`$ | Lateral carcass stiffness; rolling-resistance coefficient | N/m, — |
| $`F_x^{\mathrm{ss}}`$, $`F_y^{\mathrm{ss}}`$ | Steady-state longitudinal and lateral forces | N |
| $`F_y`$ | Relaxed lateral force, the internal variable of this chapter | N |
| $`d`$ | Direction of travel, $`d=\mathop{\mathrm{sgn}}(v_x)`$ | — |

## 3. Frames and signs

The road is the horizontal plane through the origin of the world frame. The world $`+z`$ axis points downward, so the upward normal of the road is $`\mathbf n=-\mathbf e_z^{W}`$ and the road is $`z=0`$.

The body origin of the wheel body is the wheel centre, and the body $`+y`$ axis lies along the axle and points to the wheel's right. The spin axis is its opposite, $`\mathbf a=-\mathbf y_B`$, pointing to the left; a wheel rolling forward has positive angular velocity about $`\mathbf a`$. The contact axes follow from the spin axis and the road normal:

```math
\mathbf e_x=\frac{\mathbf a\times\mathbf n}{\lVert\mathbf a\times\mathbf n\rVert},
\qquad
\mathbf e_y=\mathbf n\times\mathbf e_x.
```

$`(\mathbf e_x,\mathbf e_y,\mathbf n)`$ is right-handed and points forward, left and up; $`\mathbf e_x`$ is the direction of the line in which the wheel plane meets the road. Forces, velocities and slips are resolved in these axes, and every force is the force of the road on the wheel.

The camber angle is the elevation of the spin axis above the road:

```math
\gamma=\arcsin(\mathbf a\cdot\mathbf n).
```

For $`\gamma>0`$ the left end of the axle is raised and the top of the wheel leans to the right.

## 4. Geometry and normal force

Let the wheel centre have position $`\mathbf p_c`$ and velocity $`\mathbf v_c`$ in the world frame. The centre height, the deflection and its rate are

```math
h=\mathbf p_c\cdot\mathbf n,
\qquad
\delta=r_0-h,
\qquad
\dot\delta=-\mathbf v_c\cdot\mathbf n.
```

The deflection is taken from the centre height and is not corrected for camber. The normal force is the sum of a linear spring and a linear damper:

```math
F_z=c_z\,\delta+d_z\,\dot\delta.
```

The effective rolling radius varies linearly with the deflection:

```math
r_e=r_0-k_r\,\delta.
```

With $`k_r=1`$, $`r_e`$ is the centre height. The slip forces below use the total normal force $`F_z`$, damping term included.

## 5. Slip

The spin rate and the two components of the wheel-centre velocity are

```math
\Omega=\boldsymbol\omega\cdot\mathbf a,
\qquad
v_x=\mathbf v_c\cdot\mathbf e_x,
\qquad
v_y=\mathbf v_c\cdot\mathbf e_y,
```

where $`\boldsymbol\omega`$ is the angular velocity of the wheel body relative to the world. $`\Omega`$ is a component of the absolute angular velocity, not the relative rate of the wheel joint. The longitudinal slip and the tangent of the sideslip angle are

```math
\kappa=\frac{\Omega\,r_e-v_x}{v_x},
\qquad
\tan\alpha=-\frac{v_y}{v_x}.
```

Driving gives $`\kappa>0`$ and braking $`\kappa<0`$. The force law uses the theoretical slips:

```math
\sigma_x=\frac{\kappa}{1+\kappa},
\qquad
\sigma_y=\frac{\tan\alpha}{1+\kappa},
\qquad
\sigma=\sqrt{\sigma_x^{2}+\sigma_y^{2}}.
```

Since $`1+\kappa=\Omega r_e/v_x`$, the two theoretical slips are the ratios of sliding velocity to rolling velocity: $`\sigma_x=(\Omega r_e-v_x)/(\Omega r_e)`$ and $`\sigma_y=-v_y/(\Omega r_e)`$.

## 6. Steady-state force law

### 6.1 Reference curve

The reference curve $`\Phi(s)`$ gives the force as a function of slip $`s`$ at the nominal load $`F_{z0}`$ and the nominal friction coefficient $`\mu_0`$. It is odd and is the product of a base curve and a friction factor. With $`y=\lvert s\rvert/\sigma_s`$,

```math
\Phi(s)=\mathop{\mathrm{sgn}}(s)\,B(y)\,m(y).
```

The base curve is a cubic polynomial within the sliding slip and a constant beyond it:

```math
B(y)=
\begin{cases}
F_0\left(a_1y+a_2y^{2}+a_3y^{3}\right), & y\le1,
\\ F_0, & y>1,
\end{cases}
\qquad
a_1=\frac{\bar C_y\,\sigma_s}{F_0},\quad a_2=3-2a_1,\quad a_3=a_1-2.
```

As a function of slip magnitude $`\lvert s\rvert`$, the base curve has an initial slope equal to the capped lateral slip stiffness $`\bar C_y`$ of Section 6.2. At $`y=1`$ it reaches $`F_0`$ with zero slope. The friction factor $`m(y)`$ describes how friction varies with slip. Its general form is

```math
m(y)=\frac{P+R\,y}{P+y},
\qquad
R=\frac{F_\infty}{F_s},
\qquad
P=\frac{f-R}{1-f},
\qquad
f=\frac{F_s}{F_0}.
```

The friction factor has three cases: for $`f=1`$ or $`R=1`$, $`m\equiv1`$; otherwise, for $`P=0`$, $`m\equiv\lvert R\rvert`$; in the remaining case the expression above applies, with $`m(0)=1`$, $`m(1)=f`$ and $`m(\infty)=R`$. The slope of the reference curve at the origin, its value at the sliding slip and its far asymptote are accordingly

| Case | $`\Phi'(0)`$ | $`\Phi(\sigma_s)`$ | $`\lim_{s\to\infty}\Phi(s)`$ |
|---|---|---|---|
| $`f=1`$ or $`R=1`$ | $`\bar C_y`$ | $`F_0`$ | $`F_0`$ |
| $`P=0`$ | $`\lvert R\rvert\,\bar C_y`$ | $`\lvert R\rvert F_0`$ | $`\lvert R\rvert F_0`$ |
| Remaining | $`\bar C_y`$ | $`F_s`$ | $`F_0F_\infty/F_s`$ |

### 6.2 Slip stiffness

The longitudinal and lateral slip stiffnesses are first capped by one common bound:

```math
\bar C_y=\min\left(C_y,\ \frac{3F_0}{\sigma_s}\right),
\qquad
\bar C_x=\min\left(C_x,\ \frac{3F_0}{\sigma_s}\right).
```

The bound $`3F_0/\sigma_s`$ follows from the brush-model relation $`\sigma_s=3\mu F_z/C`$ between sliding slip and stiffness. When the lateral slip stiffness reaches this bound, $`a_1=3`$ and the cubic part of the base curve reduces to the brush-model expression $`F_0\left(1-(1-y)^{3}\right)`$.

The lateral slip stiffness varies linearly with normal force. The longitudinal stiffness varies in the same proportion, giving

```math
C_y(F_z)=\bar C_y+C_y'\,(F_z-F_{z0}),
\qquad
\lambda=\frac{C_y(F_z)}{\bar C_y},
\qquad
C_x(F_z)=\lambda\,\bar C_x.
```

### 6.3 Similarity scaling and combined slip

The longitudinal and lateral directions share the reference curve $`\Phi`$ and have friction force scales $`\mu_xF_z`$ and $`\mu_yF_z`$, respectively. The ratio of slip stiffness to force scale in each direction determines how the resultant slip $`\sigma`$ maps to the two equivalent slips

```math
s_y=\lambda\,\frac{F_0}{\mu_yF_z}\,\sigma,
\qquad
s_x=\frac{\bar C_x}{\bar C_y}\,\lambda\,\frac{F_0}{\mu_xF_z}\,\sigma.
```

Evaluating the reference curve at $`s_x`$ and $`s_y`$ and applying the respective force scales and slip direction components gives the longitudinal and lateral steady-state forces

```math
F_x^{\mathrm{ss}}=d\,\mathop{\mathrm{sgn}}(\kappa)\,\frac{\lvert\sigma_x\rvert}{\sigma}\,\frac{\mu_xF_z}{F_0}\,\bigl\lvert\Phi(s_x)\bigr\rvert,
\qquad
F_y^{\mathrm{ss}}=d\,\frac{\sigma_y}{\sigma}\,\frac{\mu_yF_z}{F_0}\,\Phi(s_y).
```

Both forces vanish at $`\sigma=0`$. The scaling can differ between directions, so the resultant steady-state force in the road plane need not be parallel to the slip vector $`(\sigma_x,\sigma_y)`$. In forward travel $`d=1`$ and a nonzero longitudinal force has the sign of $`\kappa`$. When $`1+\kappa>0`$ and $`\Phi(s_y)>0`$, the steady-state lateral force opposes the lateral sliding velocity.

At small slip, $`\Phi(s)\approx\Phi'(0)\,s`$. If $`\Phi'(0)=\bar C_y`$, then $`F_x^{\mathrm{ss}}\approx d\,C_x(F_z)\,\sigma_x`$ and $`F_y^{\mathrm{ss}}\approx d\,C_y(F_z)\,\sigma_y`$. In the $`P=0`$ branch, both slopes acquire an additional factor of $`\lvert R\rvert`$. At a given load the slopes at the origin are independent of the road friction coefficients.

### 6.4 Pneumatic trail

The contact half-length is estimated by spreading the contact area $`F_z/p`$ over the nominal width, and the trail takes the brush-model form with the lateral theoretical slip as argument:

```math
a=\frac{F_z}{2\,p\,w},
\qquad
x=\frac{\lvert\sigma_y\rvert}{\sigma_s},
\qquad
t=
\begin{cases}
\dfrac{a}{3}\,\dfrac{(1-x)^{3}}{1-x+x^{2}/3}, & x<1,
\\[2mm] 0, & x\ge1.
\end{cases}
```

At zero slip $`t=a/3`$. The trail does not vary with road friction.

## 7. Lateral relaxation

The lateral force is not taken at its steady-state value directly. Each tyre has one internal variable $`F_y`$ that follows the steady-state lateral force with the relaxation length $`\ell`$:

```math
\dot F_y=\frac{\lvert v_x\rvert}{\ell}\left(F_y^{\mathrm{ss}}-F_y\right).
```

While the steady-state lateral force is constant, the difference between $`F_y`$ and it shrinks to $`1/e`$ for every relaxation length the wheel travels; the time constant $`\ell/\lvert v_x\rvert`$ varies with speed, and the relaxation length does not vary with load. The longitudinal force has no state and is $`F_x^{\mathrm{ss}}`$ directly.

$`F_y`$ is in N, positive along $`\mathbf e_y`$, and is a component of the $`z`$ of Section 5.1 of [Conventions and notation](../CONVENTIONS_AND_NOTATION.en.md); its initial value is a given initial quantity.

## 8. Wrench at the wheel centre

The model uses an effective point of application to compute the moment of the resultant tyre force about the wheel centre. The vector from the wheel centre to this point is

```math
\mathbf r_c=\left(r_e\tan\gamma+\frac{F_y^{\mathrm{ss}}}{c_y}\right)\mathbf e_y-r_e\,\mathbf n.
```

The offset from the wheel centre along $`-\mathbf n`$ is the effective rolling radius $`r_e`$. The signed distance of the point from the road plane is therefore $`h-r_e=(k_r-1)\delta`$, positive along $`\mathbf n`$. Camber and carcass deformation together determine the offset along $`\mathbf e_y`$. For $`c_y=0`$ the model omits the carcass shift, leaving only the camber term in parentheses.

Adding the steady-state longitudinal force, the relaxed lateral force and the normal force gives the resultant force at this point

```math
\mathbf F=F_x^{\mathrm{ss}}\,\mathbf e_x+F_y\,\mathbf e_y+F_z\,\mathbf n.
```

The moment about the wheel centre is the moment of that force about the centre plus two pure couples, the aligning moment and the rolling-resistance moment:

```math
\mathbf M_c=\mathbf r_c\times\mathbf F-d\,t\,F_y\,\mathbf n-d\,f_r\,r_e\,F_z\,\mathbf e_y.
```

The aligning moment acts about the road normal and is given by the trail and the relaxed lateral force; the rolling-resistance moment acts about $`\mathbf e_y`$, with its sign set by the direction of travel and independent of the direction of spin. The wrench $`(\mathbf M_c;\mathbf F)`$ is applied at the wheel centre, expressed in the world frame, and acts on the wheel body.

## 9. Computation

One evaluation proceeds, for each tyre, in this order:

1. From the pose and spatial velocity of the wheel body take $`\mathbf p_c`$, $`\mathbf v_c`$, $`\boldsymbol\omega`$ and $`\mathbf a`$, and form the contact axes and the camber angle (Section 3).
2. Compute $`\delta`$, $`\dot\delta`$, $`F_z`$ and $`r_e`$ (Section 4).
3. Compute $`\Omega`$, $`v_x`$, $`v_y`$ and the slips (Section 5).
4. Compute the capped stiffnesses, the equivalent slips, the steady-state forces and the trail (Section 6).
5. From the current state $`F_y`$ compute $`\dot F_y`$ (Section 7).
6. Assemble the wrench at the wheel centre (Section 8).

Each tyre writes one body wrench and one state derivative. The tyres are evaluated independently of one another and read only the multibody state and their own state component.

## 10. Mathematical properties and conditions of applicability

- **Road.** The road is a horizontal plane without unevenness; the two friction coefficients of each tyre are positive constants that vary with neither position nor speed.
- **Normal force, travel and rolling.** The model requires $`F_z>0`$, $`v_x\ne0`$ and $`1+\kappa\ne0`$. $`F_z`$ is the sum of the spring and damper forces, and its being positive is not a criterion of geometric contact: for $`\delta<0`$ the damping term can still make it positive; the model has no switching between lift-off and renewed contact. At zero speed $`\kappa`$ and $`\tan\alpha`$ are undefined, and with a locked wheel $`\Omega r_e=0`$ and the theoretical slips are undefined. These conditions vary with the state and must hold at every evaluation.
- **Smoothness.** The base curve is continuous in value and first derivative at $`y=1`$; the trail reaches zero at $`x=1`$ with a triple zero. $`d=\mathop{\mathrm{sgn}}(v_x)`$ changes only at the excluded zero speed.
- **Friction factor.** In the last case of Section 6.1, $`P>0`$ means that $`f`$ lies strictly between $`R`$ and $`1`$; the friction factor then has no pole and varies monotonically from $`1`$ to $`R`$. For $`P<0`$ it has a pole at $`y=-P`$, and such parameters do not describe a usable force-slip curve. This condition depends on the parameters alone and can be decided as soon as they are given, like the requirement that the lateral slip stiffness, the relaxation length and the inflation pressure among the parameters be positive.
- **Load similarity.** The slip stiffness varies linearly with the normal force and $`C_y(F_z)>0`$ must be kept. The relaxation length and the sliding slip of the trail do not vary with load.
- **Camber.** Camber only shifts the effective point of application laterally. It produces no additional lateral force and does not alter the deflection.
- **Relaxation.** Only the lateral force carries a state. The aligning moment uses the relaxed lateral force; the trail and the carcass shift use the steady-state quantities at the current slip.
- **Direction of travel.** In reverse travel the steady-state forces, the aligning moment and the rolling-resistance moment change sign through $`d`$, and the relaxation rate uses $`\lvert v_x\rvert`$.

## 11. Source mapping

| Theoretical object | Main implementation |
|---|---|
| Tyre parameters | `Fe253Parameters`, in [`fe253.h`](../../../libs/tyre_road_contact/include/orvd/tyre_road_contact/fe253.h) |
| Contact axes, camber, normal force, slips, relaxation rate and the wrench at the wheel centre | `CalcFe253Contact`, in [`fe253.cc`](../../../libs/tyre_road_contact/src/fe253.cc) |
| Stiffness cap, equivalent slips and steady-state forces | `CalcFe253Steady`, in [`fe253.cc`](../../../libs/tyre_road_contact/src/fe253.cc) |
| Reference curve and pneumatic trail | `ReferenceForce`, `PneumaticTrail`, in [`fe253.cc`](../../../libs/tyre_road_contact/src/fe253.cc) |
| Binding of a tyre to its wheel body and road friction | `TyreRoadContactDefinition`, in [`tyre_road_contact_definition.h`](../../../libs/forces/include/orvd/forces/tyre_road_contact_definition.h) |
| Level road, per-tyre body wrench and state derivative | `TyreRoadContactForcePlan::CalcAppliedForces`, in [`tyre_road_contact_force_plan.cc`](../../../libs/forces/src/tyre_road_contact_force_plan.cc) |
| Position of the lateral forces within the continuous state | `SystemInstance::tyre_lateral_force_state_range`, in [`system_instance.h`](../../../libs/system_assembly/include/orvd/system_assembly/system_instance.h) |
| Wrenches and state derivatives entering the complete right-hand side | `CompiledSystemPlan::CalcStateTimeDerivatives`, in [`compiled_system_plan.cc`](../../../libs/system_assembly/src/compiled_system_plan.cc) |
