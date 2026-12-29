[中文](FORCE_ELEMENT_KINEMATICS_AND_WRENCHES.md)

# Force-element kinematics and spatial wrenches

A force element acts between two frames and produces loads that depend on their relative motion. This chapter derives the relative motion of the two ends, the wrenches the element applies to them and the power relations between the two. A wrench is the resultant force on a body together with the resultant moment about a stated point. These results are the common basis of the constitutive laws of the individual elements.

## 1. Objects and notation

### 1.1 Two ends, two bodies and three frames

The reference-end frame A and the opposite-end frame C are fixed to bodies $`\mathcal A`$ and $`\mathcal C`$, with the attachment points $`A_o`$ and $`C_o`$ as their origins. The origin and attitude of either frame may differ from those of the body frame. The first, second and third axes of the reference-end frame are its x, y and z axes. In vehicle models they are also called the longitudinal, lateral and vertical axes of action, and their directions in space follow from the mounting attitude. I is the inertial frame; the rotation matrix $`R_{IA}`$ maps components from A to I.

Either end may instead be fixed to the world, that is, at rest relative to the inertial frame I. Its velocity and angular velocity are then zero, so the relative motion of Section 2 and the power relations of Section 4 hold unchanged; the load at that end is carried by the world and does not enter the multibody equations.

The force of an element may act along the axes of the reference-end frame or along the instantaneous line joining the attachment points, as its constitutive law prescribes. One particular force element of a model is called an element.

If the attitude of an attachment frame is prescribed by an input angle, the kinematic and power relations of this chapter apply over intervals on which that angle is held constant, see Section 2.1 of [Multibody equations of motion](../multibody_dynamics/MULTIBODY_EQUATIONS_OF_MOTION.en.md).

### 1.2 Notation

| Symbol | Meaning |
|---|---|
| $`\mathbf p_A,\mathbf p_C`$ | Positions of the two attachment points in I |
| $`\mathbf d_I,\mathbf d_A`$ | Position of the opposite attachment point relative to the reference attachment point, expressed in I and A |
| $`R_{IA},R_{IC},R_{AC}`$ | Attitudes of the two ends and their relative attitude |
| $`\mathbf v_{Ao},\mathbf v_{Co}`$ | Velocities of the two attachment points relative to I, expressed in I |
| $`\boldsymbol\omega_A,\boldsymbol\omega_C`$ | Angular velocities of the two bodies relative to I, expressed in I |
| $`\mathbf u_A,\mathbf u_I`$ | Velocity of the opposite attachment point relative to the reference-end frame, expressed in A and I |
| $`\boldsymbol\omega_{rel,A},\boldsymbol\omega_{rel,I}`$ | Angular velocity of C relative to A, expressed in A and I |
| $`l,\mathbf e_I,\mathbf e_A`$ | Distance between the attachment points, and the unit vector from $`A_o`$ to $`C_o`$ |
| $`\mathbf f,\mathbf m`$ | Force and couple on the reference end; the final subscript denotes the frame of expression |
| $`\mathcal W_Q^E[\mathcal A]`$ | Wrench on body $`\mathcal A`$ with its moment taken about point Q, expressed in E |
| $`\mathbf x_B,R_{IB},\mathbf r_Q^{B}`$ | Origin position and attitude of the body frame B of the loaded body, and the coordinates of point Q in B |
| $`\mathbf v^{(\mathcal A)}(\mathbf x)`$ | Velocity of body $`\mathcal A`$ at the spatial point $`\mathbf x`$ |
| $`\mathcal P,\mathcal V,\mathcal D`$ | Total power the element delivers to the two bodies, and its stored energy and dissipation rate |

### 1.3 Frames and signs

Rotations, wrenches and units follow [Conventions and notation](../CONVENTIONS_AND_NOTATION.en.md). Define $`\mathop{\mathrm{skew}}(\mathbf w)\mathbf x=\mathbf w\times\mathbf x`$; $`\mathbf a\circ\mathbf b`$ denotes componentwise multiplication and $`\mathbf e_i`$, $`i=1,2,3`$, is the $`i`$-th standard basis vector. The scalar stiffness and damping of an element are $`k,c`$; coefficients in matrix or vector form are defined in the respective chapters.

In the full notation of those conventions, $`\mathbf v_{Ao}=\mathbf v_{IAo\_I}`$, $`\boldsymbol\omega_A=\boldsymbol\omega_{IA\_I}`$, $`\mathbf u_A=\mathbf v_{ACo\_A}`$ and $`\boldsymbol\omega_{rel,A}=\boldsymbol\omega_{AC\_A}`$. In the chapters on force elements the letter C denotes the opposite-end frame. The components of a wrench are ordered as moment and force; taken about a common point, the wrenches at the two ends are opposites of each other.

## 2. Relative motion

### 2.1 Relative position and relative attitude

The position of the opposite attachment point relative to the reference attachment point and the attitude of C relative to A are

```math
\mathbf d_I=\mathbf p_C-\mathbf p_A,\qquad
\mathbf d_A=R_{IA}^{\mathsf T}\mathbf d_I,\qquad
R_{AC}=R_{IA}^{\mathsf T}R_{IC}.
```

The three-axis translational spring-damper and the reference-frame linear bushing take the three components of $`\mathbf d_A`$ as their deformation; point-to-point elements use the length and direction of $`\mathbf d_I`$; the roll spring-damper couple measures the relative roll from $`R_{AC}`$.

### 2.2 Velocity of a point of a rigid body

The velocity of body $`\mathcal A`$ at the spatial point $`\mathbf x`$ is

```math
\mathbf v^{(\mathcal A)}(\mathbf x)
=\mathbf v_{Ao}+\boldsymbol\omega_A\times(\mathbf x-\mathbf p_A).
```

The point $`\mathbf x`$ may lie on a rigid extension of the body. The velocity of body $`\mathcal C`$ has the same form, with its own position and angular velocity.

### 2.3 Velocity of the opposite attachment point relative to the reference-end frame

With $`\dot R_{IA}=\mathop{\mathrm{skew}}(\boldsymbol\omega_A)R_{IA}`$, differentiating the relative position gives

```math
\dot{\mathbf d}_A
=R_{IA}^{\mathsf T}
(\mathbf v_{Co}-\mathbf v_{Ao}-\boldsymbol\omega_A\times\mathbf d_I).
```

Define

```math
\mathbf u_I=\mathbf v_{Co}-\mathbf v_{Ao}-\boldsymbol\omega_A\times\mathbf d_I,\qquad
\mathbf u_A=R_{IA}^{\mathsf T}\mathbf u_I=\dot{\mathbf d}_A.
```

The sum $`\mathbf v_{Ao}+\boldsymbol\omega_A\times\mathbf d_I`$ is the transport velocity of the reference-end frame at the point $`C_o`$, that is, $`\mathbf v^{(\mathcal A)}(\mathbf p_C)`$ of Section 2.2. Hence $`\mathbf u_I=\mathbf v_{Co}-\mathbf v^{(\mathcal A)}(\mathbf p_C)`$ is the absolute velocity of the opposite attachment point minus the transport velocity, which is its velocity relative to the reference-end frame. Compared with the difference $`\mathbf v_{Co}-\mathbf v_{Ao}`$ between the velocities of the two attachment points, $`\mathbf u_I`$ also subtracts $`\boldsymbol\omega_A\times\mathbf d_I`$. This term is caused by the rotation of the reference-end frame, is perpendicular to the line joining the attachment points and is called the transport term below.

### 2.4 Relative angular velocity and the derivative of the relative attitude

The angular velocity of C relative to A is

```math
\boldsymbol\omega_{rel,I}=\boldsymbol\omega_C-\boldsymbol\omega_A,\qquad
\boldsymbol\omega_{rel,A}=R_{IA}^{\mathsf T}\boldsymbol\omega_{rel,I}.
```

Differentiating $`R_{AC}=R_{IA}^{\mathsf T}R_{IC}`$ and using the fact that rotations preserve the cross product gives

```math
\dot R_{AC}
=R_{IA}^{\mathsf T}\mathop{\mathrm{skew}}(\boldsymbol\omega_C-\boldsymbol\omega_A)R_{IC}
=\mathop{\mathrm{skew}}(\boldsymbol\omega_{rel,A})R_{AC}.
```

The relative angular velocity is determined directly by the motion of the two bodies. If the relative attitude is described by a set of angles, the relative angular velocity is in general not equal to the time derivatives of these angles; the two are related by a linear map that depends on the attitude.

### 2.5 Distance between the attachment points and its rate

When the attachment points are apart, that is, $`l=\|\mathbf d_I\|>0`$, the unit vector of the connecting line and the rate of the distance are

```math
\mathbf e_I=\frac{\mathbf d_I}{l},\qquad
\mathbf e_A=\frac{\mathbf d_A}{l},\qquad
\dot l=\mathbf e_I\cdot(\mathbf v_{Co}-\mathbf v_{Ao})
=\mathbf e_A\cdot\mathbf u_A.
```

The last equality follows from $`\mathbf d_I\cdot(\boldsymbol\omega_A\times\mathbf d_I)=0`$: the transport term is perpendicular to the connecting line and does not change the distance. The rate of the distance can therefore be obtained either from the difference between the velocities of the attachment points or from the velocity of the opposite attachment point relative to the reference-end frame. In a point-to-point element, $`\dot l`$ is the extension rate of the element.

### 2.6 Rates of elastic deformation

When a vehicle runs smoothly at constant speed, the deformation of each spring should stay constant. Finding the velocities of such a motion requires the relation between the elastic deformations and the velocities of the two ends. Every elastic force that is determined directly by the relative position or relative attitude of the two ends has a corresponding deformation. With $`\mathbf a_i=R_{IA}\mathbf e_i`$ denoting the unit vector of axis $`i`$ of A in I, the deformations and their rates are

| Elastic force | Deformation | Rate |
|---|---|---|
| Three-axis translational spring-damper and reference-frame linear bushing, along axis $`i`$ of A | $`d_{A,i}`$ | $`u_{A,i}=\mathbf a_i\cdot(\mathbf v_{Co}-\mathbf v_{Ao})+(\mathbf a_i\times\mathbf d_I)\cdot\boldsymbol\omega_A`$ |
| Point-to-point linear spring-damper and point-to-point hysteretic spring, with nominal length $`l_0`$ | $`l-l_0`$ | $`\dot l=\mathbf e_I\cdot(\mathbf v_{Co}-\mathbf v_{Ao})`$ |
| Roll spring-damper couple | $`(R_{AC})_{32}=\mathbf a_3\cdot R_{IC}\mathbf e_2`$ | $`\left(R_{IC}\mathbf e_2\times\mathbf a_3\right)\cdot(\boldsymbol\omega_C-\boldsymbol\omega_A)`$ |

All rates are linear in the velocities and angular velocities of the two ends, and the motion of the ends is linear in the generalized velocities $`v`$. Each positive stiffness in the table contributes one row, and the rows form a matrix $`E(q)`$ that depends only on the configuration; the components of $`E(q)v`$ are the deformation rates of the springs. The deformation rate of the roll spring differs in general from the component $`\omega_{rel,A,1}`$ of the relative angular velocity that the damping of the same element uses; the two are equal for every relative angular velocity if and only if the y axes of the two ends point in the same direction.

In a series element the deformation of the spring is determined by the internal force and cannot be found from the positions of the two ends alone, so it is not part of $`E(q)`$. While the extension rate along the direction of action stays constant, the internal force tends to the value at which its derivative is zero, which is the force of the damper at that velocity: $`c\,u_{A,i}`$ for the series spring-viscous-damper element, and the value of the damping law at $`\dot l`$ for the point-to-point series spring–bilinear damper.

In constructing the velocities of a vehicle running at a given speed, satisfying the constraints takes priority over achieving $`E(q)v=0`$. The internal forces of the series elements take their steady values for the resulting motion. For the method see Section 4 of [Solving for the preload and the start-up state](../multibody_dynamics/PRELOAD_AND_RUNNING_START.en.md); its Sections 5 and 6 treat starting on rails and on a road, respectively.

## 3. Wrenches at the two ends and change of the moment reference point

### 3.1 Point of application

Each wrench specifies the body it acts on, its point of application, the frame of expression, and the moment about the point of application together with the force. The point of application Q is fixed to the loaded body and has the spatial position $`\mathbf x_Q`$. With B denoting the body frame of this body, the coordinates of Q in B are

```math
\mathbf r_Q^{B}
=R_{IB}^{\mathsf T}(\mathbf x_Q-\mathbf x_B).
```

The wrenches of a force element are applied at the two attachment points, whose body coordinates are constant, and are expressed in I.

### 3.2 Force along the axes of the reference-end frame and the additional moment

Let $`\mathbf f_I=R_{IA}\mathbf f_A`$. The opposite body receives the force $`-\mathbf f_I`$ at its attachment point $`C_o`$. The axes along which the force components act turn with the reference-end frame. The element can be pictured as a deformable part that is fixed to the reference body at one end and meets the opposite body at $`C_o`$ at the other, where it transmits a force but no moment. The inertia of the element itself is neglected, so the load on the reference body is equivalent to the force $`\mathbf f_I`$ acting at the same spatial point $`C_o`$. The wrench at each end is applied at the attachment point of that end, so the latter force has to be moved from $`C_o`$ to $`A_o`$. Moving a force parallel to itself in this way requires the additional moment $`\mathbf d_I\times\mathbf f_I`$, and the wrenches at the two ends are

```math
\mathcal W_{A_o}^{I}[\mathcal A]
=(\mathbf d_I\times\mathbf f_I,\ \mathbf f_I),\qquad
\mathcal W_{C_o}^{I}[\mathcal C]
=(\mathbf 0,\ -\mathbf f_I).
```

The term $`\mathbf d_I\times\mathbf f_I`$ in the reference-end wrench is called the additional moment. The resultant force of the two ends is zero, and their resultant moment about any point O is

```math
(\mathbf p_A-\mathbf x_O)\times\mathbf f_I
+\mathbf d_I\times\mathbf f_I
-(\mathbf p_C-\mathbf x_O)\times\mathbf f_I=\mathbf 0.
```

The zero resultant moment determines only the sum of the moments at the two ends, not how they are shared. If a moment $`\boldsymbol\tau`$ were moved from the reference end to the opposite end, the total power of the two wrenches would increase by $`\boldsymbol\tau\cdot(\boldsymbol\omega_C-\boldsymbol\omega_A)`$. For the relation of Section 4.2 to hold for a given load and for arbitrarily chosen velocities of the two ends, $`\boldsymbol\tau=\mathbf 0`$ is necessary, so the whole additional moment acts at the reference end.

### 3.3 Couple

The reference end receives the couple $`\mathbf m_A`$, and the opposite end receives a couple of equal magnitude and opposite direction:

```math
\mathcal W_{A_o}^{I}[\mathcal A]=(\mathbf m_I,\ \mathbf 0),\qquad
\mathcal W_{C_o}^{I}[\mathcal C]=(-\mathbf m_I,\ \mathbf 0),\qquad
\mathbf m_I=R_{IA}\mathbf m_A.
```

A couple does not depend on the moment reference point, and the resultant force and moment of the two ends are zero. It may act together with the force of Section 3.2.

### 3.4 Force along the line joining the attachment points

A tensile force $`F>0`$ pulls the two ends towards each other:

```math
\mathbf f_I=F\mathbf e_I,\qquad
\mathcal W_{A_o}^{I}[\mathcal A]=(\mathbf 0,\ F\mathbf e_I),\qquad
\mathcal W_{C_o}^{I}[\mathcal C]=(\mathbf 0,\ -F\mathbf e_I).
```

Since $`\mathbf d_I\times\mathbf e_I=\mathbf 0`$, the additional moment is zero, and so is the resultant moment of the two forces about any point.

### 3.5 Transfer to the body origin

The moment about point Q is transferred to the origin of the loaded body, the origin $`B_o`$ of the body frame B, by

```math
\boldsymbol\tau_{B_o}
=\boldsymbol\tau_Q+(R_{IB}\mathbf r_Q^{B})\times\mathbf f.
```

The force is unchanged. The moment that arises because the point of application is offset from the body origin enters the multibody equations together with the moment already present in the wrench; a couple is unchanged by the transfer.

## 4. Power relations

### 4.1 Power of a wrench on one body

The power that a wrench delivers to body $`\mathcal A`$ is the inner product of the force and the velocity of its point of application plus the inner product of the moment and the angular velocity:

```math
\mathcal P_{\mathcal A}
=\mathbf f\cdot\mathbf v^{(\mathcal A)}(\mathbf x_Q)
+\boldsymbol\tau_Q\cdot\boldsymbol\omega_A.
```

The velocity relation of Section 2.2, the moment transfer of Section 3.5 and the identity

```math
\boldsymbol\omega\cdot(\mathbf d\times\mathbf f)
=\mathbf f\cdot(\boldsymbol\omega\times\mathbf d)
```

show that the power does not depend on the choice of the moment reference point. Rotations preserve dot products, so the power does not depend on the frame of expression either.

### 4.2 Force along the axes of the reference-end frame

The wrenches of Section 3.2 give

```math
\mathcal P
=\mathbf f_I\cdot\mathbf v_{Ao}
+\boldsymbol\omega_A\cdot(\mathbf d_I\times\mathbf f_I)
-\mathbf f_I\cdot\mathbf v_{Co}
=-\mathbf f_A\cdot\mathbf u_A.
```

Thus the force on the reference end is power-conjugate to the velocity of the opposite attachment point relative to the reference-end frame. If the elastic force is the gradient of a stored energy, $`\mathbf f_{\mathrm{el}}=\partial\mathcal V/\partial\mathbf d_A`$, the power it delivers to the two bodies is $`-\dot{\mathcal V}`$; a smooth elastic law has a stored-energy function only if $`\partial f_{\mathrm{el},i}/\partial d_{A,j}=\partial f_{\mathrm{el},j}/\partial d_{A,i}`$.

### 4.3 Couple

The wrenches of Section 3.3 give

```math
\mathcal P
=\mathbf m_I\cdot(\boldsymbol\omega_A-\boldsymbol\omega_C)
=-\mathbf m_A\cdot\boldsymbol\omega_{rel,A}.
```

Thus the couple is power-conjugate to the relative angular velocity. If the power is expressed with attitude angles, the transformation follows the rate map and the conjugate-moment relation in Section 3.2 of [Multibody equations of motion](../multibody_dynamics/MULTIBODY_EQUATIONS_OF_MOTION.en.md).

### 4.4 Force along the line joining the attachment points

By Sections 3.4 and 2.5,

```math
\mathcal P
=F\mathbf e_I\cdot(\mathbf v_{Ao}-\mathbf v_{Co})
=-F\dot l.
```

Thus the axial tensile force is power-conjugate to the rate of the distance between the attachment points.

### 4.5 Power-consistency condition

The inner product of the force or moment given by the constitutive law with the corresponding velocity quantity is the power absorbed by the element. The total power that the wrenches at the two ends deliver to the two bodies must be its negative; only then do the stored energy and the dissipation of the element agree with the change of energy of the bodies. This requirement is called the power-consistency condition. It prescribes the velocity input that belongs to each form of load:

| Form of load | Velocity input | Total power delivered to the two bodies |
|---|---|---|
| Force along the axes of the reference-end frame, with the additional moment at the reference end | $`\mathbf u_A=\dot{\mathbf d}_A`$ | $`-\mathbf f_A\cdot\mathbf u_A`$ |
| Couple | $`\boldsymbol\omega_{rel,A}`$ | $`-\mathbf m_A\cdot\boldsymbol\omega_{rel,A}`$ |
| Force along the line joining the attachment points | $`\dot l`$ | $`-F\dot l`$ |

Several loads can be superposed, and their powers add. An element with stored energy $`\mathcal V`$ and dissipation rate $`\mathcal D\ge0`$ satisfies $`\mathcal P+\dot{\mathcal V}+\mathcal D=0`$; for an element with an internal variable, $`\mathcal V`$ includes the energy stored internally.

If the stored energy is also bounded below, then for any given initial state the net energy that the element has delivered to the two bodies up to any later time does not exceed a bound that depends only on the initial state. Such an element is called passive ([Willems, 1972](https://doi.org/10.1007/BF00276493)).

## 5. Computation

### 5.1 Relative motion

The poses of the two ends give $`\mathbf d_I,\mathbf d_A,R_{AC}`$. Their velocities and angular velocities then give $`\mathbf u_A,\boldsymbol\omega_{rel,A}`$, where $`\mathbf u_A`$ already has the transport velocity of Section 2.3 subtracted. These quantities are determined by the current configuration and velocity. An attachment point fixed to a body also gives the body on which the wrench acts and the body coordinates of its point of application.

### 5.2 Wrenches at the two ends

- **Force along the axes of the reference-end frame**: the three-axis translational spring-damper, the series spring-viscous-damper element and the odd-symmetric saturated piecewise-linear damper use the form of Section 3.2.
- **Couple**: the roll spring-damper couple uses the form of Section 3.3.
- **Force along the line joining the attachment points**: the point-to-point elements use the form of Section 3.4.

The reference-frame linear bushing superposes the first two forms. Each element supplies one wrench for each end that lies on a body, and this wrench contains the whole force and moment on that end.

### 5.3 Derivatives of the internal variables

The internal forces of the two series elements are internal variables, and the constitutive law gives the load and the derivative of the internal force together. The internal forces are in N and are components of $`z`$ in the system state $`[q;v;z]`$; the complete state derivative is $`[N(q)v;\dot v;\dot z]`$.

## 6. Mathematical properties and conditions of applicability

- **Zero of deformation.** The relative position and attitude follow from the poses of the two frames, without a separate allowance for a natural length or an installation offset. The spring law and the nominal force determine where the elastic force vanishes. Whether the total load vanishes also depends on the relative velocity and the internal variable. The nominal force is the force of the spring at zero deformation: for the three-axis translational spring-damper, the force when the attachment points coincide; for the point-to-point hysteretic spring, the force when the distance between the attachment points equals the nominal length. It is specified for each element separately and stays constant during the motion.
- **Ends.** The two ends are two distinct frames. The direction along the line joining the attachment points requires $`l>0`$; a force along the axes of the reference-end frame remains defined when the attachment points coincide.
- **Choice of the reference end.** The directions of anisotropic coefficients move with the reference-end frame. Exchanging the ends changes the frame of expression, the transport term and the body that receives the additional moment, so the choice of the reference end is part of the constitutive law.
- **Motion along the connecting line.** The projection of the transport term on the connecting line is zero. Exchanging the ends of a point-to-point element leaves $`l,\dot l`$ unchanged and reverses the direction vector, and the forces on the bodies remain the same.
- **Rotation.** The relative angular velocity is determined by the motion of the two bodies and introduces no singularity of attitude angles when it is used directly as the input; if attitude angles are used instead, their rate map has its own domain of validity.

## 7. Source mapping

| Theoretical object | Principal implementation |
|---|---|
| The two ends, an element and the collection of all force elements | `ForceElementEnd`, `BoundForceElement`, `VehicleForceElementCollection`, in [vehicle_force_elements.h](../../../libs/forces/include/orvd/forces/vehicle_force_elements.h) |
| Relative motion of the two ends | `CalcRelativeMotion`, in [vehicle_force_plan.cc](../../../libs/forces/src/vehicle_force_plan.cc) |
| Constitutive laws of the elements and derivatives of the internal forces of series elements | `CalcForce`, in [vehicle_force_plan.cc](../../../libs/forces/src/vehicle_force_plan.cc) |
| Force in the inertial frame, additional moment at the reference end and wrenches at the two ends | `VehicleForcePlan::CalcAppliedForces`, in [vehicle_force_plan.cc](../../../libs/forces/src/vehicle_force_plan.cc) |
| Poses, relative velocity and relative angular velocity of the two ends, and body coordinates of the attachment points | Corresponding queries of `MultibodyModel`, in [multibody_model.h](../../../libs/multibody_model/include/orvd/multibody_model/multibody_model.h) |
| Matrix of elastic deformation rates $`E(q)`$ and steady internal forces of series elements | `VehicleForcePlan::CalcElasticDeformationJacobian`, `VehicleForcePlan::CalcSteadySeriesForces`, in [vehicle_force_plan.cc](../../../libs/forces/src/vehicle_force_plan.cc) |
| Representation of a wrench | `AppliedBodyWrench`, in [multibody_applied_forces.h](../../../libs/multibody_model/include/orvd/multibody_model/multibody_applied_forces.h) |
| Complete state derivative | `CompiledSystemPlan::CalcStateTimeDerivatives`, in [compiled_system_plan.cc](../../../libs/system_assembly/src/compiled_system_plan.cc) |
