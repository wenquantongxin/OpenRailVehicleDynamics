[中文](SERIES_SPRING_VISCOUS_DAMPER.md)

# Series spring-viscous-damper element

A linear spring in series with a viscous damper can represent the compliance of the damper mounting. The two components transmit the same force, but a change in the extension of one can offset a change in the other. Even at fixed relative position, the spring can gradually retract and the force relaxes.

This chapter derives the internal force equation from the series connection, finds the responses to step and sinusoidal inputs, and relates the end wrenches to storage and dissipation of energy. See [Force-element kinematics and spatial wrenches](FORCE_ELEMENT_KINEMATICS_AND_WRENCHES.en.md) for the kinematics and power relations.

## 1. Element and notation

### 1.1 Axis of action and internal force

The reference-end frame A and the opposite-end frame C are fixed to bodies $`\mathcal A`$ and $`\mathcal C`$, respectively. The force acts along axis $`j`$ of A, where $`j=1,2,3`$ denote the x, y and z axes of A, the longitudinal, lateral and vertical axes of action. For positive internal force $`F`$, the force on the reference end acts along the positive axis and that on the opposite end in the reverse direction.

### 1.2 Notation

The notation for the two frames, relative motion, wrenches and power follows the chapter on force-element kinematics. Matrix entries and standard basis vectors follow [Conventions and notation](../CONVENTIONS_AND_NOTATION.en.md).

| Symbol | Meaning |
|---|---|
| $`k`$, $`c`$ | Spring stiffness and viscous damping coefficient |
| $`\delta_k`$, $`\delta_c`$ | Extensions of the spring and damper |
| $`u`$ | Total extension rate along the axis of action |
| $`F`$, $`F(t_0)`$ | Internal force in the series connection and its value at the initial time $`t_0`$ |
| $`\tau_{\mathrm r}`$ | Relaxation time |

### 1.3 Initial internal force

The initial force $`F(t_0)`$ specifies the initial spring extension $`F(t_0)/k`$, and the internal force $`F`$ then evolves with the motion. $`F(t_0)`$ is only the initial value of the internal-force equation. It differs from the nominal force of the three-axis translational spring-damper, which is a constant contribution to the elastic force in the reference-end frame.

## 2. Model and derivation

### 2.1 From the series connection to the Maxwell relaxation equation

The spring and damper carry the same force, and their extension rates add to the total extension rate. Thus

```math
F=k\,\delta_k,
\qquad
F=c\,\dot\delta_c,
\qquad
\dot\delta_k+\dot\delta_c=u.
```

Differentiating the first relation and eliminating the damper extension rate using the other two gives

```math
\dot F=k\,\dot\delta_k=k\left(u-\dot\delta_c\right)=k\left(u-\frac{F}{c}\right),
```

or, equivalently, the Maxwell relaxation equation ([Maxwell, 1867](https://doi.org/10.1098/rstl.1867.0004)),

```math
\dot F=k\,u-\frac{k}{c}\,F.
```

Introducing the relaxation time

```math
\tau_{\mathrm r}=\frac{c}{k},
```

gives $`\tau_{\mathrm r}\dot F+F=c\,u`$. The motion of the ends specifies the total extension rate but leaves the division of extension between spring and damper undetermined. Taking $`F`$ as the internal variable gives the spring extension $`F/k`$ and the damper extension rate $`F/c`$ without requiring the damper extension itself.

### 2.2 Extension rate along the axis of action

Denote the vector from the reference attachment point $`A_o`$ to the opposite point $`C_o`$ by $`\mathbf d_I`$ in the inertial frame I and by $`\mathbf d_A`$ in A. Then $`u=\mathbf e_j^{\mathsf T}\dot{\mathbf d}_A=\mathbf e_j^{\mathsf T}\mathbf u_A`$. Since the axis rotates with A, $`u`$ is the component along the axis of the difference between the absolute velocities of the attachment points less the transport term $`\boldsymbol\omega_A\times\mathbf d_I`$.

### 2.3 Analytical response

For initial force $`F(t_0)`$ and any integrable velocity input $`u`$, variation of constants gives

```math
F(t)=F(t_0)\,e^{-(t-t_0)/\tau_{\mathrm r}}+k\int_{t_0}^{t}e^{-(t-\sigma)/\tau_{\mathrm r}}\,u(\sigma)\,d\sigma.
```

The relaxation function $`k\,e^{-t/\tau_{\mathrm r}}`$ weights the contribution of past velocities to the present force. Three inputs illustrate relaxation, the steady force and the frequency response.

**Displacement step.** This is the limit in which the velocity input becomes an impulse. Let $`F_0`$ be the force before the step, and suppose the total extension increases instantaneously by $`\Delta`$ at $`t=0`$ and then stays fixed. For bounded force the damper extension cannot jump. The spring takes the entire increment, so the force jumps from $`F_0`$ to $`F_0+k\Delta`$ and then decays to zero,

```math
F(t)=\left(F_0+k\,\Delta\right)e^{-t/\tau_{\mathrm r}},\qquad t>0.
```

**Velocity step.** For constant $`u=u_0`$ from $`t=0`$ onwards and $`F(0)=F_0`$,

```math
F(t)=c\,u_0+\left(F_0-c\,u_0\right)e^{-t/\tau_{\mathrm r}},\qquad t\ge0.
```

Starting from zero force, the initial slope is $`k\,u_0`$, as for the spring alone. After relaxation the force approaches $`c\,u_0`$, the damper force at this velocity.

**Sinusoidal steady state.** For $`u(t)=\hat u\sin\omega t`$, once the transient has decayed,

```math
F(t)=\frac{c\,\hat u}{1+(\omega\tau_{\mathrm r})^2}\left(\sin\omega t-\omega\tau_{\mathrm r}\cos\omega t\right)
=\frac{c\,\hat u}{\sqrt{1+(\omega\tau_{\mathrm r})^2}}\,\sin\left(\omega t-\vartheta\right),
\qquad
\tan\vartheta=\omega\tau_{\mathrm r},
```

where $`0\le\vartheta<\pi/2`$ is the phase lag of force behind velocity. The ratio of the force phasor to the velocity phasor is $`c/(1+\mathrm i\omega\tau_{\mathrm r})`$. Multiplication by $`\mathrm i\omega`$ gives the force-to-displacement ratio, or complex stiffness,

```math
k^*(\omega)=\frac{\mathrm i\omega c}{1+\mathrm i\omega\tau_{\mathrm r}}
=k\,\frac{(\omega\tau_{\mathrm r})^2}{1+(\omega\tau_{\mathrm r})^2}
+\mathrm i\,k\,\frac{\omega\tau_{\mathrm r}}{1+(\omega\tau_{\mathrm r})^2}.
```

As frequency increases, the real part, the storage stiffness, rises from zero towards $`k`$. The imaginary part, the loss stiffness, peaks at $`k/2`$ when $`\omega\tau_{\mathrm r}=1`$. The element approaches a damper of coefficient $`c`$ at low frequencies and a spring of stiffness $`k`$ at high frequencies. The mean dissipation rate over a cycle is

```math
\bar{\mathcal D}=\frac{c\,\hat u^2}{2\left(1+(\omega\tau_{\mathrm r})^2\right)}.
```

### 2.4 Forces at the two ends and additional moment at the reference end

The force on the reference end, expressed in A and in the inertial frame I, is

```math
\mathbf f_A=F\,\mathbf e_j,
\qquad
\mathbf f_I=R_{IA}\mathbf f_A=F\,R_{IA}\mathbf e_j.
```

Equal and opposite forces act at the attachment points $`A_o`$ and $`C_o`$. To make the resultant moment vanish, the reference end also carries the additional moment $`\mathbf d_I\times\mathbf f_I`$, giving

```math
\mathcal W_{A_o}^{I}[\mathcal A]=\left(\mathbf d_I\times\mathbf f_I,\ \mathbf f_I\right),
\qquad
\mathcal W_{C_o}^{I}[\mathcal C]=\left(\mathbf 0,\ -\mathbf f_I\right).
```

The additional moment is perpendicular to the axis of action. Its magnitude equals $`|F|`$ times the length of the projection of the separation vector onto the plane normal to that axis.

### 2.5 Power-consistency condition, stored energy and dissipation

Including the additional moment, the total power delivered by the wrenches to the two bodies is $`-\mathbf f_A\cdot\mathbf u_A`$, or

```math
\mathcal P=-F\,\mathbf e_j^{\mathsf T}\mathbf u_A=-F\,u.
```

This is the negative of the absorbed power $`F\,u`$, which satisfies the power-consistency condition in Section 4.5 of the chapter on force-element kinematics. The power of the additional moment corresponds exactly to the transport term in the extension rate. Resolving the absorbed power between the two components gives

```math
F\,u=F\dot\delta_k+F\dot\delta_c
=k\,\delta_k\dot\delta_k+c\,\dot\delta_c^{\,2}
=\frac{d}{dt}\left(\frac{F^2}{2k}\right)+\frac{F^2}{c}.
```

Defining the stored energy and dissipation rate by

```math
\mathcal V=\frac{F^2}{2k},
\qquad
\mathcal D=\frac{F^2}{c}=c\,\dot\delta_c^{\,2},
```

gives

```math
-\mathcal P=\dot{\mathcal V}+\mathcal D.
```

Since $`\mathcal V`$ and $`\mathcal D`$ are nonnegative, the net energy delivered to the bodies cannot exceed the initial spring energy $`F(t_0)^2/(2k)`$. The element is therefore passive.

## 3. Computation

### 3.1 Kinematic input

Compute $`u`$ from the relative motion. The reference-end attitude $`R_{IA}`$ determines the force direction and the separation $`\mathbf d_I`$ determines the moment arm.

### 3.2 Internal force and its derivative

Given the current force $`F`$, use $`u`$ to compute its derivative

```math
\dot F=k\,u-\frac{k}{c}\,F,
```

while the instantaneous force is $`\mathbf f_A=F\mathbf e_j`$. The loads do not depend on $`\dot F`$, and the internal force equation requires no prior evaluation of the wrenches. There is no algebraic loop.

### 3.3 Wrenches at the two ends

Transform $`\mathbf f_A`$ to the inertial frame. Taking moments about the attachment points gives force $`\mathbf f_I`$ and additional moment $`\mathbf d_I\times\mathbf f_I`$ at the reference end, and only force $`-\mathbf f_I`$ at the opposite end.

### 3.4 Coupling of the internal force to the multibody motion

Each element contributes one component $`F`$ in N to the internal variables $`z`$. Its wrenches affect the accelerations, while the motion affects $`\dot F`$ through $`u`$. The force is therefore integrated together with the generalized coordinates and velocities. Each element needs an initial force in addition to the initial configuration and velocities.

## 4. Mathematical properties and conditions of applicability

**Parameters and limits.** Both $`k`$ and $`c`$ must be finite and positive, with finite $`k/c`$. If either vanishes the connection cannot sustain a nonzero force. For fixed $`c`$ and smooth input, as $`k\to\infty`$ the force approaches $`c\,u`$ after the initial transient. For fixed $`k`$, as $`c\to\infty`$ the damper extension becomes constant and the force increment equals $`k`$ times the change in total extension.

**Initial force and static load.** The equation is linear in $`u`$ and $`F`$, so responses to inputs and initial conditions superpose. At a constant extension rate $`u_0`$ the steady force is $`c\,u_0`$. If the initial force equals the steady value, the force remains constant. Otherwise the difference between the force and the steady value decays exponentially. The steady force at rest is zero, so other elements or constraints must carry static loads.

**Continuity and time scale.** For integrable input the force is continuous. Continuous input gives a continuously differentiable force. A finite jump in velocity changes only its slope. The eigenvalue $`-1/\tau_{\mathrm r}`$ of the isolated force equation is the corresponding diagonal entry of the coupled system Jacobian, generally distinct from its eigenvalues. When the relaxation time is much shorter than the characteristic times of the multibody motion, the rapid decay of the internal force can make the coupled equations stiff. Sections 2.4 and 3.4 of [Time integration methods](../numerical_methods/TIME_INTEGRATION_METHODS.en.md) treat the stability of the BDF and Radau5 methods for stiff equations.

**Mounting direction.** The force acts along the selected axis of A. Relative velocity normal to this axis contributes nothing to $`u`$, whereas the offset between the attachment points normal to the axis is the moment arm of the additional moment. Interchanging the ends generally changes the axis and the extension rate.

## 5. Source mapping

| Theoretical object | Principal implementation |
|---|---|
| Element type, attachment frames, axis of action and constants $`k`$, $`c`$ | `SeriesSpringViscousDamper`, `SeriesSpringViscousDamperParameters`, `ForceElementAxis`, in [`vehicle_force_elements.h`](../../../libs/forces/include/orvd/forces/vehicle_force_elements.h) |
| Relative velocity, reference-end attitude and separation of the attachment points | `CalcRelativeMotion`, in [`vehicle_force_plan.cc`](../../../libs/forces/src/vehicle_force_plan.cc) |
| Force $`\mathbf f_A`$ on the reference end and internal force derivative $`\dot F`$ | `CalcForce`, in [`vehicle_force_plan.cc`](../../../libs/forces/src/vehicle_force_plan.cc) |
| Force in the inertial frame, additional moment at the reference end and wrenches at the two ends | `VehicleForcePlan::CalcAppliedForces`, in [`vehicle_force_plan.cc`](../../../libs/forces/src/vehicle_force_plan.cc) |
| Number of internal force states and derivatives of their components | `VehicleForcePlan::CalcAppliedForces`, `VehicleForcePlan::series_spring_damper_force_state_count`, in [`vehicle_force_plan.h`](../../../libs/forces/include/orvd/forces/vehicle_force_plan.h) |
| Location of the internal forces in the system state | `SystemInstance::series_spring_damper_force_state_range`, in [`system_instance.h`](../../../libs/system_assembly/include/orvd/system_assembly/system_instance.h) |
| Right-hand side of the coupled equations of motion | `CompiledSystemPlan::CalcStateTimeDerivatives`, in [`compiled_system_plan.cc`](../../../libs/system_assembly/src/compiled_system_plan.cc) |
| Representation of the wrench | `AppliedBodyWrench`, in [`multibody_applied_forces.h`](../../../libs/multibody_model/include/orvd/multibody_model/multibody_applied_forces.h) |
