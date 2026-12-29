[中文](REFERENCE_FRAME_LINEAR_BUSHING.md)

# Reference-frame linear bushing

A reference-frame linear bushing represents a compliant connection that resists translation and damps relative rotation. The reference frame of its name is the reference-end frame, and each axis of that frame has its own translational stiffness, translational damping and rotational damping. Relative angular velocity produces a damping couple, whereas the relative angle itself produces no elastic couple.

This chapter derives the wrenches at the attachment points, distinguishes the additional moment at the reference end from the rotational damping couple and relates stored energy to dissipation. See [Force-element kinematics and spatial wrenches](FORCE_ELEMENT_KINEMATICS_AND_WRENCHES.en.md) for the kinematics and power relations.

## 1. Definition

Notation for frames, relative motion, wrenches and power follows the chapter on force-element kinematics. For matrix entries see [Conventions and notation](../CONVENTIONS_AND_NOTATION.en.md).

The reference-end frame A and the opposite-end frame C are fixed to bodies $`\mathcal A`$ and $`\mathcal C`$, respectively. The attachment points $`A_o`$ and $`C_o`$ have positions $`\mathbf p_A`$ and $`\mathbf p_C`$ in the inertial frame I. Their velocities $`\mathbf v_{Ao}`$ and $`\mathbf v_{Co}`$ and the angular velocities $`\boldsymbol\omega_A`$ and $`\boldsymbol\omega_C`$ of the bodies are also expressed in I. With $`\mathbf d_I=\mathbf p_C-\mathbf p_A`$, the relative position, velocity and angular velocity expressed in A are

```math
\mathbf d_A=R_{IA}^{\mathsf T}(\mathbf p_C-\mathbf p_A),\qquad
\mathbf u_A=\dot{\mathbf d}_A
=R_{IA}^{\mathsf T}
(\mathbf v_{Co}-\mathbf v_{Ao}-\boldsymbol\omega_A\times\mathbf d_I),
```

```math
\boldsymbol\omega_{rel,A}
=R_{IA}^{\mathsf T}(\boldsymbol\omega_C-\boldsymbol\omega_A).
```

The coefficients along the axes are constant in A. The subscripts $`t`$ and $`r`$ denote translation and rotation. The three diagonal matrices are

```math
K_t=\mathop{\mathrm{diag}}(k_1,k_2,k_3),\qquad
C_t=\mathop{\mathrm{diag}}(c_1,c_2,c_3),\qquad
C_r=\mathop{\mathrm{diag}}(c_{r,1},c_{r,2},c_{r,3}).
```

| Symbol | Meaning |
|---|---|
| $`k_i`$ | Translational stiffness along axis $`i`$, in N/m |
| $`c_i`$ | Translational damping coefficient along axis $`i`$, in N·s/m |
| $`c_{r,i}`$ | Rotational damping coefficient about axis $`i`$, in N·m·s/rad |

All coefficients must be finite and nonnegative. The force and rotational damping couple on the reference end are

```math
\mathbf f_A=K_t\mathbf d_A+C_t\mathbf u_A,\qquad
\mathbf m_A=C_r\boldsymbol\omega_{rel,A}.
```

Translational deformation vanishes when the attachment points coincide. Rotational damping depends directly on relative angular velocity.

## 2. Derivation of loads and power

### 2.1 Relative velocity in the reference-end frame

Translational damping acts on the rate of deformation. Since A rotates with its body, differentiation must account for changes in both the separation vector and the directions of the axes,

```math
\frac{\mathrm d}{\mathrm dt}
\left(R_{IA}^{\mathsf T}\mathbf d_I\right)
=R_{IA}^{\mathsf T}
\left(\dot{\mathbf d}_I-\boldsymbol\omega_A\times\mathbf d_I\right)
=\mathbf u_A.
```

Thus the transport term $`\boldsymbol\omega_A\times\mathbf d_I`$ must be subtracted from the velocity difference of the attachment points before the result is expressed in A.

### 2.2 Wrenches at the attachment points

Transform the force and damping couple to the inertial frame, with $`\mathbf f_I=R_{IA}\mathbf f_A`$ and $`\mathbf m_I=R_{IA}\mathbf m_A`$. The forces at the attachment points are equal and opposite but generally act along different lines. To balance their moment, the reference end also carries an additional moment, giving

```math
\mathcal W_{A_o}^{I}[\mathcal A]
=(\mathbf d_I\times\mathbf f_I+\mathbf m_I,\ \mathbf f_I),
\qquad
\mathcal W_{C_o}^{I}[\mathcal C]
=(-\mathbf m_I,\ -\mathbf f_I).
```

The damping couples cancel in the resultant moment. About any point O at position $`\mathbf x_O`$, the resultant moment is

```math
(\mathbf p_A-\mathbf x_O)\times\mathbf f_I
+\mathbf d_I\times\mathbf f_I+\mathbf m_I
-(\mathbf p_C-\mathbf x_O)\times\mathbf f_I-\mathbf m_I=\mathbf 0.
```

### 2.3 Stored energy and dissipation

Take the dot product of each force with the velocity of its attachment point and of each moment with the angular velocity of its body. Their sum is the total power delivered by the bushing,

```math
\begin{aligned}
\mathcal P
&=\mathbf f_I\cdot(\mathbf v_{Ao}-\mathbf v_{Co})
+\boldsymbol\omega_A\cdot(\mathbf d_I\times\mathbf f_I+\mathbf m_I)
-\boldsymbol\omega_C\cdot\mathbf m_I
\\ &=-\mathbf f_A\cdot\mathbf u_A
-\mathbf m_A\cdot\boldsymbol\omega_{rel,A}.
\end{aligned}
```

The second line shows that the power of the additional moment corresponds to the transport term in $`\mathbf u_A`$, while the rotational damping couple is power-conjugate to the relative angular velocity. Both agree with the power-consistency condition in Section 4.5 of the chapter on force-element kinematics. Since $`K_t`$ is constant and symmetric in A, the elastic energy and its rate of change are

```math
\mathcal V=\tfrac12\mathbf d_A^{\mathsf T}K_t\mathbf d_A,\qquad
\dot{\mathcal V}=\mathbf u_A^{\mathsf T}K_t\mathbf d_A.
```

Substitution of the two damping terms gives the dissipation rate and power balance,

```math
\mathcal D
=\mathbf u_A^{\mathsf T}C_t\mathbf u_A
+\boldsymbol\omega_{rel,A}^{\mathsf T}C_r\boldsymbol\omega_{rel,A}\ge0,
\qquad
\mathcal P+\dot{\mathcal V}+\mathcal D=0.
```

## 3. Properties and conditions of applicability

When the attachment points coincide, the elastic force and additional moment vanish. Both damping contributions still depend on the corresponding relative velocities. If translational stiffness and damping both vanish along an axis, the bushing transmits no force along that axis. Dissipation is positive whenever a nonzero velocity component has a positive damping coefficient.

The bushing stores translational elastic energy, yet its loads follow from the current relative motion without an additional internal variable. Under a common rigid transformation of both ends, the force and couple retain their components in A and rotate accordingly in the inertial frame. Interchanging the ends changes the frame defining the coefficients, the transport term and the end carrying the additional moment, generally changing the loads.

## 4. Source mapping

| Theoretical object | Implementation |
|---|---|
| Element type, attachment frames and three sets of diagonal coefficients | `ReferenceFrameLinearBushing`, `ReferenceFrameLinearBushingParameters`, in [vehicle_force_elements.h](../../../libs/forces/include/orvd/forces/vehicle_force_elements.h) |
| Relative motion of the ends | `CalcRelativeMotion`, in [vehicle_force_plan.cc](../../../libs/forces/src/vehicle_force_plan.cc) |
| Force $`\mathbf f_A`$ in the reference-end frame and damping couple $`\mathbf m_I`$ in the inertial frame | `CalcForce`, in [vehicle_force_plan.cc](../../../libs/forces/src/vehicle_force_plan.cc) |
| Force in the inertial frame, additional moment at the reference end and wrenches at the two ends | `VehicleForcePlan::CalcAppliedForces`, in [vehicle_force_plan.cc](../../../libs/forces/src/vehicle_force_plan.cc) |
