[中文](TRANSLATIONAL_SPRING_DAMPER.md)

# Three-axis translational spring-damper element

A three-axis translational spring-damper represents a connection whose stiffness and damping can differ in three directions. One example is a suspension mount with distinct longitudinal, lateral and vertical properties. A spring and a viscous damper act in parallel along each axis. The axes rotate with the reference-end frame.

Starting from the deformation along each axis, this chapter relates nominal force to the position of zero elastic force. It derives the wrenches at the two ends, the stored energy and the dissipation, then examines how rotation of the reference end affects the loads. See [Force-element kinematics and spatial wrenches](FORCE_ELEMENT_KINEMATICS_AND_WRENCHES.en.md) for the kinematics and power relations.

## 1. Element and notation

### 1.1 Attachment points and directions of action

The origins of the reference-end frame A and the opposite-end frame C are the attachment points $`A_o`$ and $`C_o`$. Their positions in the inertial frame I are $`\mathbf p_A,\mathbf p_C`$. Resolving the vector $`\mathbf d_I=\mathbf p_C-\mathbf p_A`$ from $`A_o`$ to $`C_o`$ along the axes of A gives the deformation of each spring and its parallel damper.

### 1.2 Notation

The notation for the two frames, relative motion, wrenches and power follows the chapter on force-element kinematics. Matrix entries and standard basis vectors follow [Conventions and notation](../CONVENTIONS_AND_NOTATION.en.md).

| Symbol | Meaning |
|---|---|
| $`\mathbf k=(k_1,k_2,k_3)`$, $`\mathbf c=(c_1,c_2,c_3)`$ | Stiffness (N/m) and damping coefficient (N·s/m) along each axis |
| $`\mathbf f_0`$ | Nominal force expressed in A (N) |
| $`\mathbf f_A^{\mathrm{el}},\mathbf f_A^{\mathrm d}`$ | Elastic and damping components of the force on the reference end |
| $`\mathbf d_{0,A}`$ | Relative position at zero elastic force (m) |
| $`\mathop{\mathrm{diag}}(\mathbf k)`$ | Diagonal matrix with entries $`k_i`$ |

### 1.3 Force sign and subscripts

The final subscripts in $`\mathbf f_A`$ and $`\mathbf f_I`$ identify the frames in which the same force on the reference end is expressed. A positive $`f_{A,i}`$ acts in the positive direction of axis $`i`$ of A. The subscript 0 in $`\mathbf f_0`$ denotes a nominal value. Its three components $`f_{0,i}`$ are always specified in A.

## 2. Model and derivation

### 2.1 Deformation and deformation rate

Let $`R_{IA}`$ be the rotation matrix of A relative to I. Denote the velocities of the attachment points by $`\mathbf v_{Ao},\mathbf v_{Co}`$ and the angular velocity of A by $`\boldsymbol\omega_A`$, all expressed in I. Resolving the relative position in A and differentiating with respect to time gives

```math
\mathbf d_A=R_{IA}^{\mathsf T}\left(\mathbf p_C-\mathbf p_A\right),
\qquad
\mathbf u_A=R_{IA}^{\mathsf T}\left(\mathbf v_{Co}-\mathbf v_{Ao}-\boldsymbol\omega_A\times\mathbf d_I\right)=\dot{\mathbf d}_A.
```

Deformation vanishes when the attachment points coincide. Even at constant distance between the points, rotation of A can change the deformation along each axis. Subtracting the transport term $`\boldsymbol\omega_A\times\mathbf d_I`$ gives the velocity of the opposite attachment point relative to the reference-end frame. Its components in A are the deformation rates.

### 2.2 Constitutive law for the parallel connection

On each axis the spring and damper undergo the same displacement, and their forces add. Including the nominal force, the reference end receives

```math
\mathbf f_A=\mathbf k\circ\mathbf d_A+\mathbf c\circ\mathbf u_A+\mathbf f_0,
\qquad
f_{A,i}=k_i\,d_{A,i}+c_i\,u_{A,i}+f_{0,i},
\quad i=1,2,3.
```

Here $`\circ`$ denotes componentwise multiplication. For a given nominal force, the force along axis $`i`$ depends only on displacement and velocity along that axis. Grouping the two terms independent of velocity gives the elastic part of the force,

```math
\mathbf f_A=\mathbf f_A^{\mathrm{el}}+\mathbf f_A^{\mathrm{d}},
\qquad
\mathbf f_A^{\mathrm{el}}=\mathbf k\circ\mathbf d_A+\mathbf f_0,
\qquad
\mathbf f_A^{\mathrm{d}}=\mathbf c\circ\mathbf u_A.
```

For example, if $`d_{A,i}>0`$ and $`u_{A,i}<0`$, the displacement term $`k_i d_{A,i}`$ is nonnegative and the damping term $`c_i u_{A,i}`$ is nonpositive. The sign of their sum with the nominal force determines the direction of the force on the reference end.

### 2.3 Nominal force and position of zero elastic force

When the attachment points coincide and are at relative rest, the force on the reference end is $`\mathbf f_0`$. The nominal force is specified separately for each element and remains constant in A; Section 5.1 of [Startup state assembly](../multibody_dynamics/STARTUP_STATE_ASSEMBLY.en.md) describes how it is given. Its components along axes of positive stiffness can also be determined by the preload calculation, which makes the accelerations of the vehicle on release from rest at a given pose as small as possible, see Section 3 of [Solving for the preload and the start-up state](../multibody_dynamics/PRELOAD_AND_RUNNING_START.en.md). On an axis of positive stiffness, specifying the nominal force is equivalent to specifying the relative position at which the elastic force is zero:

```math
d_{0,A,i}=-\frac{f_{0,i}}{k_i},
\qquad
k_i\,d_{A,i}+f_{0,i}=k_i\left(d_{A,i}-d_{0,A,i}\right),
\qquad k_i>0.
```

With positive stiffness on all three axes, the unique relative position of zero elastic force is $`\mathbf d_{0,A}=-\mathop{\mathrm{diag}}(\mathbf k)^{-1}\mathbf f_0`$. If $`k_i=0`$, the elastic force on that axis is $`f_{0,i}`$ at every displacement.

### 2.4 Forces at the attachment points and the additional moment

The resultant of the three force components need not lie along the line joining the attachment points. Equal and opposite forces at the two points would then leave a resultant moment. An additional moment at the reference end makes the wrenches cancel about any common point. For bodies $`\mathcal A,\mathcal C`$, with moments taken about their respective attachment points, the wrenches are

```math
\mathbf f_I=R_{IA}\mathbf f_A,
\qquad
\mathcal W_{A_o}^{I}[\mathcal A]=\left(\mathbf d_I\times\mathbf f_I,\ \mathbf f_I\right),
\qquad
\mathcal W_{C_o}^{I}[\mathcal C]=\left(\mathbf 0,\ -\mathbf f_I\right).
```

The additional moment in A is $`\mathbf d_A\times\mathbf f_A`$. It vanishes when the points coincide, when the force is zero or when it acts along the connecting line. Section 3.2 of the chapter on force-element kinematics explains why the whole additional moment acts at the reference end.

### 2.5 Power-consistency condition

The rate at which the two wrenches do work on the bodies is

```math
\mathcal P
=\mathbf f_I\cdot\mathbf v_{Ao}+\left(\mathbf d_I\times\mathbf f_I\right)\cdot\boldsymbol\omega_A-\mathbf f_I\cdot\mathbf v_{Co}
=-\mathbf f_I\cdot\left(\mathbf v_{Co}-\mathbf v_{Ao}-\boldsymbol\omega_A\times\mathbf d_I\right)
=-\mathbf f_A\cdot\mathbf u_A.
```

The total power is the negative dot product of the force on the reference end and the deformation rate, which satisfies the power-consistency condition in Section 4.5 of the chapter on force-element kinematics. Within it, the power of the additional moment corresponds exactly to the transport term, and omitting the additional moment generally invalidates this relation. If the additional moment is retained but the damping force is calculated from the difference between the velocities of the attachment points, the relation still holds. The power of the damping force, however, generally differs from $`-\sum_i c_i u_{A,i}^2`$ and may even be positive.

### 2.6 Stored energy, dissipation and passivity

Substituting the constitutive law gives

```math
\mathcal P=-\mathbf u_A\cdot\left(\mathbf k\circ\mathbf d_A\right)-\mathbf f_0\cdot\mathbf u_A-\mathbf u_A\cdot\left(\mathbf c\circ\mathbf u_A\right).
```

The first two terms arise from elasticity and the last from damping. Define the stored energy and dissipation rate by

```math
\mathcal V(\mathbf d_A)=\tfrac12\,\mathbf d_A\cdot\left(\mathbf k\circ\mathbf d_A\right)+\mathbf f_0\cdot\mathbf d_A
=\sum_{i=1}^{3}\left(\tfrac12\,k_i\,d_{A,i}^2+f_{0,i}\,d_{A,i}\right),
\qquad
\mathcal D(\mathbf u_A)=\mathbf u_A\cdot\left(\mathbf c\circ\mathbf u_A\right)=\sum_{i=1}^{3}c_i\,u_{A,i}^2.
```

Since $`\mathbf u_A=\dot{\mathbf d}_A`$, the power delivered to the bodies by the elastic force is $`-\dot{\mathcal V}`$. Integration over $`[t_0,t_1]`$ gives

```math
\mathcal P=-\dot{\mathcal V}-\mathcal D,
\qquad
\int_{t_0}^{t_1}\mathcal P\,dt
=\mathcal V\!\left(\mathbf d_A(t_0)\right)-\mathcal V\!\left(\mathbf d_A(t_1)\right)-\int_{t_0}^{t_1}\mathcal D\,dt.
```

**Extractable work.** Nonnegative damping coefficients give $`\mathcal D\ge0`$, so the work delivered to the two bodies cannot exceed the decrease in stored energy. A bound on extractable work from a given initial state also requires a lower bound on stored energy. For positive stiffness on all three axes, completing the square gives

```math
\mathcal V(\mathbf d_A)=\tfrac12\sum_{i=1}^{3}k_i\left(d_{A,i}-d_{0,A,i}\right)^2-\tfrac12\sum_{i=1}^{3}\frac{f_{0,i}^2}{k_i},
```

so the minimum occurs at $`\mathbf d_{0,A}`$. If the displacement along each axis can independently take any real value, passivity requires zero nominal force along every axis of zero stiffness. Otherwise the potential has a linear term unbounded below, and sufficiently slow motion along that axis can extract arbitrarily large work. When this requirement holds, choosing the minimum energy as zero gives the nonnegative storage function $`\tfrac12\sum_{k_i>0}k_i(d_{A,i}-d_{0,A,i})^2`$.

**Wrenches from stored energy.** Give the attachment points virtual displacements $`\delta\mathbf p_A,\delta\mathbf p_C`$ and the reference end a virtual rotation $`\delta\boldsymbol\theta_A`$, all expressed in the inertial frame. The variation of relative position in A includes the rotation of its axes,

```math
\delta\mathbf d_A=R_{IA}^{\mathsf T}\left(\delta\mathbf p_C-\delta\mathbf p_A-\delta\boldsymbol\theta_A\times\mathbf d_I\right),
```

where the rotation term contributes to the virtual work. With $`\mathbf f_I^{\mathrm{el}}=R_{IA}\mathbf f_A^{\mathrm{el}}`$, cyclic permutation of the scalar triple product gives the virtual work of the elastic force,

```math
-\delta\mathcal V=-\mathbf f_A^{\mathrm{el}}\cdot\delta\mathbf d_A
=\mathbf f_I^{\mathrm{el}}\cdot\delta\mathbf p_A+\left(\mathbf d_I\times\mathbf f_I^{\mathrm{el}}\right)\cdot\delta\boldsymbol\theta_A-\mathbf f_I^{\mathrm{el}}\cdot\delta\mathbf p_C.
```

The coefficients of the two virtual displacements are the forces at the attachment points. Even with both points fixed, rotating A can change the deformation. The coefficient of the virtual rotation is the corresponding additional moment. Rotating C alone leaves the deformation unchanged, so there is no such moment at that end. The damping force acts in the same way and delivers power $`-\mathcal D`$ to the bodies.

### 2.7 Stiffness and damping in the inertial frame

Expressing the constitutive law in the inertial frame with $`\mathbf u_I=R_{IA}\mathbf u_A`$ gives

```math
\mathbf f_I=R_{IA}\mathop{\mathrm{diag}}(\mathbf k)R_{IA}^{\mathsf T}\,\mathbf d_I+R_{IA}\mathop{\mathrm{diag}}(\mathbf c)R_{IA}^{\mathsf T}\,\mathbf u_I+R_{IA}\mathbf f_0.
```

Both coefficient matrices are symmetric. Their eigenvalues along the principal direction $`R_{IA}\mathbf e_i`$ are $`k_i`$ and $`c_i`$, respectively. The principal directions rotate with A, as does the nominal force in space. Even with both attachment points fixed, rotating A generally changes the elastic force.

Expressing the same stiffness matrix in C gives $`R_{CA}\mathop{\mathrm{diag}}(\mathbf k)R_{CA}^{\mathsf T}`$, where $`R_{CA}`$ maps components from A to C. This matrix is generally no longer diagonal. Interchanging the ends while keeping the same axial coefficients also changes the angular velocity in the transport term and the body that receives the additional moment.

### 2.8 Special cases

**Pure elasticity and pure damping.** With $`\mathbf c=\mathbf 0`$, the element is conservative and $`\mathcal P=-\dot{\mathcal V}`$. With $`\mathbf k=\mathbf f_0=\mathbf 0`$, the power is $`\mathcal P=-\mathcal D\le0`$. Pure damping can still oppose transverse relative motion and produce an additional moment.

**Action along one axis.** If only the stiffness $`k_j`$, the damping coefficient $`c_j`$ and the nominal force $`f_{0,j}`$ along axis $`j`$ can be nonzero, then

```math
\mathbf f_A=\left(k_j\,d_{A,j}+c_j\,u_{A,j}+f_{0,j}\right)\mathbf e_j,
\qquad
\mathbf d_I\times\mathbf f_I=\left(k_j\,d_{A,j}+c_j\,u_{A,j}+f_{0,j}\right)R_{IA}\left(\mathbf d_A\times\mathbf e_j\right).
```

The force acts along the selected axis. Whenever it is nonzero and its line of action through $`C_o`$ does not pass through $`A_o`$, the reference end carries an additional moment.

**Isotropy.** For $`k_1=k_2=k_3`$ and $`c_1=c_2=c_3`$, both coefficient matrices are multiples of the identity, giving

```math
\mathbf f_I=k_1\,\mathbf d_I+c_1\,\mathbf u_I+R_{IA}\mathbf f_0.
```

Setting $`c_1=0`$ and $`\mathbf f_0=\mathbf 0`$ gives a central spring of zero natural length, with stored energy $`\tfrac12 k_1\lVert\mathbf d_I\rVert^2`$ and no additional moment. This is the only case in which the force lies along the connecting line for arbitrary displacements and velocities. The velocity $`\mathbf u_I`$ used by isotropic damping still has the transport term subtracted and can have a component normal to the connecting line.

## 3. Computation

### 3.1 Relative motion

Given the positions and velocities of the attachment points and the attitude and angular velocity of the reference end, compute $`\mathbf d_A,\mathbf u_A`$ as in Section 2.1. The law has no separate dependence on the attitude or angular velocity of the opposite end.

### 3.2 Force on the reference end

Sum the displacement term, the damping term and the nominal force along each axis to obtain $`\mathbf f_A`$. The nominal force keeps its given value throughout the motion, and the element has no internal variable.

### 3.3 Wrenches at the two ends

Transform the force to the inertial frame and compute the additional moment at the reference end as in Section 2.4. Transfer each moment from its attachment point to the body origin for forward dynamics. If an end is fixed to the world, the world carries its load.

## 4. Mathematical properties and conditions of applicability

Stiffness and damping coefficients must be finite and nonnegative, and the nominal force must be finite. Negative stiffness would make the potential unbounded below along that axis. Negative damping would supply energy. A nominal force is allowed on an axis of zero stiffness, subject to the passivity implications in Section 2.6.

The law is a smooth affine function of relative position and velocity. When the attachment points coincide, the force is still $`\mathbf c\circ\mathbf u_A+\mathbf f_0`$ and the additional moment vanishes. The two frames must be distinct. If both are fixed to the same body, their relative position is constant and the resultant force and moment on the body vanish.

In A the derivatives of force with respect to displacement and velocity are the constant matrices $`\mathop{\mathrm{diag}}(\mathbf k)`$ and $`\mathop{\mathrm{diag}}(\mathbf c)`$. In generalized coordinates the principal directions and moment arms vary with configuration, so the tangent stiffness generally includes a geometric contribution. Apart from the central spring of zero natural length in Section 2.8, this element generally also transmits forces normal to the line joining the attachment points. A connection that transmits force only along this line, as a function of the distance and its rate, is best represented by the corresponding point-to-point element.

## 5. Source mapping

| Theoretical object | Principal implementation |
|---|---|
| Element type, attachment frames, stiffness and damping along each axis | `TranslationalSpringDamper`, `TranslationalSpringDamperParameters`, in [`vehicle_force_elements.h`](../../../libs/forces/include/orvd/forces/vehicle_force_elements.h) |
| Relative position, relative velocity and reference-end attitude | `CalcRelativeMotion`, in [`vehicle_force_plan.cc`](../../../libs/forces/src/vehicle_force_plan.cc) |
| Velocity and angular velocity of the opposite-end frame relative to the reference-end frame | `MultibodyModel::CalcFrameSpatialVelocityRelativeToFrameExpressedInFrame`, in [`multibody_model.h`](../../../libs/multibody_model/include/orvd/multibody_model/multibody_model.h) |
| Force $`\mathbf f_A`$ on the reference end | `CalcForce`, in [`vehicle_force_plan.cc`](../../../libs/forces/src/vehicle_force_plan.cc) |
| Force in the inertial frame, additional moment at the reference end and wrenches at the two ends | `VehicleForcePlan::CalcAppliedForces`, in [`vehicle_force_plan.cc`](../../../libs/forces/src/vehicle_force_plan.cc) |
| Nominal force $`\mathbf f_0`$ of each element | `SystemInstance::SetNominalForce`, in [`system_instance.h`](../../../libs/system_assembly/include/orvd/system_assembly/system_instance.h) |
| Representation of the wrench and the body coordinates of its point of application | `AppliedBodyWrench`, `BodyFixedPoint`, in [`multibody_applied_forces.h`](../../../libs/multibody_model/include/orvd/multibody_model/multibody_applied_forces.h) |
| Moments about the body origins and contributions of the wrenches to forward dynamics | `MultibodyModel::CalcStateTimeDerivatives`, in [`multibody_model.cc`](../../../libs/multibody_model/src/multibody_model.cc) |
