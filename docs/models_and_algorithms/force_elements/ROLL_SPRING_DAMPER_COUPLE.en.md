[中文](ROLL_SPRING_DAMPER_COUPLE.md)

# Roll spring-damper couple

A roll spring-damper couple represents a device such as an anti-roll bar. A linear combination of a roll measure derived from the relative attitude and a component of the relative angular velocity gives the moment about the first axis of the reference-end frame. The two bodies experience equal and opposite couples.

This chapter defines the roll measure, derives the small-angle limit and interprets both inputs for finite rotations. Power and stored energy help establish the conditions of applicability. See [Force-element kinematics and spatial wrenches](FORCE_ELEMENT_KINEMATICS_AND_WRENCHES.en.md) for the two frames, relative motion, wrenches and power relations.

## 1. Element and notation

### 1.1 Attachment frames and axis of action

The reference-end frame A and the opposite-end frame C are fixed to bodies $`\mathcal A`$ and $`\mathcal C`$, respectively. The first axis of A is the roll axis. Since the element exerts only couples, moving either attachment point on its body without reorienting the frame leaves the loads unchanged.

### 1.2 Notation

The notation for the two frames, relative motion, wrenches and power follows the chapter on force-element kinematics. Matrix entries and standard basis vectors follow [Conventions and notation](../CONVENTIONS_AND_NOTATION.en.md).

| Symbol | Meaning |
|---|---|
| $`k`$, $`c`$ | Roll stiffness and damping coefficient |
| $`\sigma`$ | Dimensionless roll measure |
| $`\omega_{rel,A,1}`$ | Component of the angular velocity of C relative to A along the first axis of A |
| $`m`$ | Moment on the reference end about the roll axis |
| $`\phi`$ | Relative angle in pure roll, or roll angle in a Z-Y-X decomposition |

### 1.3 Roll measure and angle

In pure roll, $`\sigma`$ equals $`\sin\phi`$ and approximates $`\phi`$ in radians only for small angles. The stiffness $`k`$ is the tangent stiffness at zero roll, expressed in N·m/rad. The unit of $`c`$ is N·m·s/rad.

## 2. Model and derivation

### 2.1 Roll measure and angular velocity component

Let $`\mathbf a_i=R_{IA}\mathbf e_i`$ be the unit vector along axis $`i`$ of A in the inertial frame I. The roll measure is the entry in row three, column two of the relative attitude matrix $`R_{AC}=R_{IA}^{\mathsf T}R_{IC}`$,

```math
\sigma=(R_{AC})_{32}=\mathbf e_3^{\mathsf T}R_{AC}\,\mathbf e_2=\mathbf a_3\cdot R_{IC}\mathbf e_2 .
```

This is the projection of the second axis of C onto the third axis of A, so $`|\sigma|\le1`$. For damping, the difference between the angular velocities of the bodies is projected onto the roll axis,

```math
\omega_{rel,A,1}=\mathbf e_1\cdot\boldsymbol\omega_{rel,A}=\mathbf a_1\cdot\left(\boldsymbol\omega_C-\boldsymbol\omega_A\right).
```

### 2.2 Restoring and damping moments

Taking the right-hand sense about the first axis of A as positive, the moment on the reference end is

```math
m=k\,\sigma+c\,\omega_{rel,A,1},
\qquad
\mathbf m_A=m\,\mathbf e_1 .
```

The moment on the opposite end is $`-\mathbf m_A`$ in A. For a small positive roll displacement the elastic term tends to realign the frames. As they return towards equilibrium, $`\omega_{rel,A,1}<0`$ and the damping term opposes the restoring moment.

### 2.3 Pure roll and the small-angle limit

Suppose C rotates relative to A through an angle $`\phi`$ about the roll axis alone,

```math
R_{AC}=R_x(\phi)=
\begin{bmatrix}
1&0&0
\\ 0&\cos\phi&-\sin\phi
\\ 0&\sin\phi&\cos\phi
\end{bmatrix},
\qquad
\sigma=(R_{AC})_{32}=\sin\phi .
```

Comparing $`\dot R_x=\dot\phi\,\mathop{\mathrm{skew}}(\mathbf e_1)R_x`$ with $`\dot R_{AC}=\mathop{\mathrm{skew}}(\boldsymbol\omega_{rel,A})R_{AC}`$ gives

```math
\boldsymbol\omega_{rel,A}=\dot\phi\,\mathbf e_1,
\qquad
\omega_{rel,A,1}=\dot\phi .
```

The moment therefore reduces to

```math
m=k\sin\phi+c\,\dot\phi .
```

With $`\sin\phi=\phi-\phi^3/6+O(\phi^5)`$ the moment becomes

```math
m=k\,\phi+c\,\dot\phi+O(\phi^3),
```

that is, to first order, a linear torsional spring in parallel with a viscous torsional damper. At finite angles the tangent stiffness is $`k\cos\phi`$.

### 2.4 Geometry of the two inputs at finite rotations

In pure roll the two inputs are the sine and the time derivative of the same angle. This relation is lost under coupled rotations. For example, rotating C about its own second axis at the rate $`\dot\beta`$ leaves $`\sigma`$ unchanged, yet produces the relative angular velocity $`\dot\beta\,(R_{AC})_{12}`$ along the roll axis. Differentiating the roll measure gives

```math
\dot\sigma=\mathbf e_3^{\mathsf T}\mathop{\mathrm{skew}}(\boldsymbol\omega_{rel,A})\,R_{AC}\,\mathbf e_2
=\boldsymbol\omega_{rel,A}\cdot\left(R_{AC}\mathbf e_2\times\mathbf e_3\right)
=(R_{AC})_{22}\,\omega_{rel,A,1}-(R_{AC})_{12}\,\omega_{rel,A,2}.
```

Even in pure roll, $`\dot\sigma`$ contains a factor of $`\cos\phi`$. In general it also involves the second component of relative angular velocity. Expressing $`R_{AC}=R_z(\psi)R_y(\theta)R_x(\phi)`$ in terms of yaw $`\psi`$, pitch $`\theta`$ and roll $`\phi`$ gives

```math
\sigma=\sin\phi\cos\theta,
\qquad
\omega_{rel,A,1}=\dot\phi\cos\theta\cos\psi-\dot\theta\sin\psi .
```

Thus $`\omega_{rel,A,1}`$ generally differs from the time derivative of the roll angle. Nor is it the time derivative of any function of the attitude angles. Suppose it were the time derivative of a function $`\chi(\phi,\theta,\psi)`$. Since the expression above has no $`\dot\psi`$ term, $`\chi`$ would not depend on $`\psi`$. Yet the coefficients of $`\dot\phi`$ and $`\dot\theta`$, which are $`\partial\chi/\partial\phi`$ and $`\partial\chi/\partial\theta`$, vary with $`\psi`$, a contradiction. The element therefore takes the relative angular velocity itself as its input and requires no choice of attitude angles. In the power balance $`\omega_{rel,A,1}`$ pairs with the moment $`m`$ about the roll axis, see Section 2.6. If the motion is expressed in attitude angles, the moment transforms as described in Section 3.2 of [Multibody equations of motion](../multibody_dynamics/MULTIBODY_EQUATIONS_OF_MOTION.en.md).

### 2.5 Couples at the two ends

Transforming the couple on the reference end to the inertial frame gives

```math
\mathbf m_I=R_{IA}\,\mathbf m_A=m\,\mathbf a_1 .
```

The wrenches at the two ends are

```math
\mathcal W_{A_o}^{I}[\mathcal A]=\left(\mathbf m_I,\ \mathbf 0\right),
\qquad
\mathcal W_{C_o}^{I}[\mathcal C]=\left(-\mathbf m_I,\ \mathbf 0\right).
```

The resultant force and moment both vanish. The axis of the couple rotates with A. In C the opposite end experiences $`-mR_{AC}^{\mathsf T}\mathbf e_1`$, generally with components along all three axes.

### 2.6 Power-consistency condition

The total power delivered by the couples to the two bodies is

```math
\mathcal P=\mathbf m_I\cdot\boldsymbol\omega_A-\mathbf m_I\cdot\boldsymbol\omega_C
=-m\,\mathbf a_1\cdot\boldsymbol\omega_{rel,I}
=-m\,\mathbf e_1\cdot\boldsymbol\omega_{rel,A}
=-m\,\omega_{rel,A,1}.
```

This is the negative of the power $`m\,\omega_{rel,A,1}`$ absorbed by the element, which satisfies the power-consistency condition in Section 4.5 of the chapter on force-element kinematics. Separating the elastic and damping terms gives

```math
\mathcal P=-k\,\sigma\,\omega_{rel,A,1}-c\,\omega_{rel,A,1}^{2}.
```

For $`c\ge0`$ the damper never supplies positive power. A damping moment of $`c\,\dot\sigma`$ would deliver $`-c\,\dot\sigma\,\omega_{rel,A,1}`$, which can have either sign by Section 2.4.

In pure roll the elastic power can be expressed in terms of the stored energy $`\mathcal V`$. With $`\mathcal D`$ denoting the dissipation rate,

```math
-k\sin\phi\,\dot\phi=-\frac{d}{dt}\mathcal V,
\qquad
\mathcal V=k\left(1-\cos\phi\right),
\qquad
\mathcal D=c\,\dot\phi^{2},
```

so $`\mathcal P=-\dot{\mathcal V}-\mathcal D`$. This energy balance holds in pure roll but need not hold under coupled rotations, see Section 4.

## 3. Computation

### 3.1 Relative attitude and angular velocity

Compute $`R_{AC}`$ from the attitudes of the two ends and take its entry in row three, column two as $`\sigma`$. Express the relative angular velocity in A and take its first component as $`\omega_{rel,A,1}`$. Both inputs follow from the current motion, with no internal variable.

### 3.2 Magnitude and direction of the moment

Compute the signed moment $`m=k\sigma+c\,\omega_{rel,A,1}`$ and multiply by $`\mathbf a_1`$ to obtain $`\mathbf m_I`$. Both inputs come directly from the attitude matrix and the angular velocity, without passing through an angle, so the expression is unchanged at $`\sigma=\pm1`$.

### 3.3 Wrenches at the two ends

The wrenches at the two ends are those of Section 2.5, each applied at its own attachment point. Since they contain no force, their moments are unchanged when they are transferred to the origins of the bodies. If one end is fixed to the world, the world carries its couple.

## 4. Mathematical properties and conditions of applicability

Stiffness and damping must both be finite and nonnegative. If the relative rotation is pure roll, the stored energy and dissipation rate are nonnegative and the element is passive. For general coupled rotations see “Stored energy under coupled rotations” below. Setting $`k=0`$ gives a pure damper and setting $`c=0`$ gives a pure spring. With both zero the element exerts no load.

**Range of angles.** The magnitude of the elastic moment cannot exceed $`k`$. For $`k>0`$ and $`|\phi|\le\pi`$, the tangent stiffness decreases from $`k`$ to $`-k`$ as $`|\phi|`$ increases, passing through zero at $`\pi/2`$. A half turn gives zero elastic moment and maximum potential energy, an unstable equilibrium. Angles $`\phi`$ and $`\pi-\phi`$ produce the same elastic moment because their sines coincide.

Consequently a spring with positive tangent stiffness can be represented only for $`|\phi|<\pi/2`$. A nearly linear response further requires $`|\phi|\ll1`$, where the relative deviation from the linear restoring law is $`1-\sin\phi/\phi=\phi^2/6+O(\phi^4)`$. The bound on the roll measure does not limit the damping moment.

**Stored energy under coupled rotations.** For $`k>0`$ the potential for pure roll cannot be extended to all relative attitudes. Suppose there were a potential $`\mathcal V`$ that depends only on the relative attitude, so that $`\dot{\mathcal V}=k\,\sigma\,\omega_{rel,A,1}`$. By Section 2.4 the right-hand side has no $`\dot\psi`$ term, so $`\mathcal V`$ would not depend on $`\psi`$. Yet the coefficient $`k\sin\phi\cos^{2}\theta\cos\psi`$ of $`\dot\phi`$ varies with $`\psi`$, a contradiction. The elastic moment can therefore do nonzero net work when the relative attitude returns to its starting point through coupled rotations. Traversing the same attitudes in the opposite direction reverses the sign of this work, so in one of the two directions the elastic moment delivers energy to the bodies on every circuit, and for sufficiently slow motion this exceeds the dissipation of the damping. If the relative attitude can vary arbitrarily, the element with $`k>0`$ is not passive.

Retaining the stored energy $`\mathcal V=k(1-\cos\phi)`$ of pure roll and using the attitude angles of Section 2.4, the difference between the actual elastic power and $`-\dot{\mathcal V}`$ is

```math
-k\,\sigma\,\omega_{rel,A,1}+\frac{d}{dt}\mathcal V
=-k\sin\phi\left[\dot\phi\left(\cos^{2}\theta\cos\psi-1\right)-\dot\theta\cos\theta\sin\psi\right],
```

For small $`\theta`$ and $`\psi`$ the terms in brackets are of orders $`O((\theta^2+\psi^2)\dot\phi)`$ and $`O(\psi\dot\theta)`$, respectively. With bounded time derivatives of the attitude angles both vanish as pitch and yaw tend to zero, and the energy balance of pure roll holds approximately.

**Choice of reference end.** Both inputs are smooth at every relative attitude and have no singularity of attitude angles, but their definitions depend on the reference end. Interchanging the ends changes the roll measure to $`(R_{AC})_{23}`$ and the axis to $`R_{IC}\mathbf e_1`$. In pure roll the axis is unchanged and both inputs reverse sign, leaving the couple on each body unchanged. In general, interchanging the ends changes the model under coupled rotations.

## 5. Source mapping

| Theoretical object | Principal implementation |
|---|---|
| Element type, attachment frames and constants $`k`$, $`c`$ | `RollSpringDamperCouple`, `RollSpringDamperCoupleParameters`, in [`vehicle_force_elements.h`](../../../libs/forces/include/orvd/forces/vehicle_force_elements.h) |
| Relative attitude $`R_{AC}`$, relative angular velocity $`\boldsymbol\omega_{rel,A}`$ and reference-end attitude $`R_{IA}`$ | `CalcRelativeMotion`, in [`vehicle_force_plan.cc`](../../../libs/forces/src/vehicle_force_plan.cc) |
| Roll measure $`\sigma`$, angular velocity component $`\omega_{rel,A,1}`$, moment $`m`$ and couple $`\mathbf m_I`$ in the inertial frame | `CalcForce`, in [`vehicle_force_plan.cc`](../../../libs/forces/src/vehicle_force_plan.cc) |
| Wrenches at the two ends | `VehicleForcePlan::CalcAppliedForces`, in [`vehicle_force_plan.cc`](../../../libs/forces/src/vehicle_force_plan.cc) |
| Representation of the wrench and the body coordinates of its point of application | `AppliedBodyWrench`, `BodyFixedPoint`, in [`multibody_applied_forces.h`](../../../libs/multibody_model/include/orvd/multibody_model/multibody_applied_forces.h) |
| Moments about the body origins and contributions of the wrenches to forward dynamics | `MultibodyModel::CalcStateTimeDerivatives`, in [`multibody_model.cc`](../../../libs/multibody_model/src/multibody_model.cc) |
