[中文](POINT_TO_POINT_SERIES_SPRING_BILINEAR_DAMPER.md)

# Point-to-point series spring–bilinear damper

A point-to-point series spring–bilinear damper represents a damper free to pivot at its ends and transmit force along the line joining its attachment points. A linear spring represents the compliance in series. The damper may have different coefficients at low and high speeds. Both components carry the same axial force.

This chapter uses the inverse damping law to derive the equation for the internal force, relates its evolution to the separation of the attachments and finds the relaxation response at fixed length. See [Force-element kinematics and spatial wrenches](FORCE_ELEMENT_KINEMATICS_AND_WRENCHES.en.md) for the kinematics and power relations.

## 1. Definition

### 1.1 Geometry and parameters

Notation for frames, relative motion, wrenches and power follows the chapter on force-element kinematics. In the inertial frame I the reference and opposite attachment points $`A_o`$ and $`C_o`$ have positions $`\mathbf p_A`$ and $`\mathbf p_C`$ and velocities $`\mathbf v_{Ao}`$ and $`\mathbf v_{Co}`$. The unit vector from $`A_o`$ to $`C_o`$ is denoted by $`\mathbf e_I`$ in I and by $`\mathbf e_A`$ in the reference-end frame A. The length $`l`$ and its rate $`\dot l`$ satisfy

```math
\mathbf d_I=\mathbf p_C-\mathbf p_A,\qquad
l=\|\mathbf d_I\|>0,\qquad
\mathbf e_I=\mathbf d_I/l,\qquad
\dot l=\mathbf e_I\cdot(\mathbf v_{Co}-\mathbf v_{Ao})
=\mathbf e_A\cdot\mathbf u_A.
```

The last equality follows because the transport term in the opposite point's velocity $`\mathbf u_A`$ relative to A is perpendicular to the line of action. Axial force $`F`$ is positive in tension. Four parameters specify the spring and damper.

| Symbol | Meaning |
|---|---|
| $`k`$ | Series spring stiffness, in N/m |
| $`c`$, $`c_2`$ | Damping coefficients at low and high speeds, in N·s/m |
| $`f_b`$ | Knee force, the magnitude of the damping force at the boundary between the low-speed and high-speed segments, in N |

All four parameters must be finite and strictly positive. The knee speed $`v_b=f_b/c`$ and the ratios $`k/c`$ and $`k/c_2`$ must also be finite.

### 1.2 Damping law and its inverse

Let $`v_d`$ be the extension rate of the damper itself. The damping force $`g(v_d)`$ varies linearly with velocity between the two knees with slope $`c`$ and continues beyond them with slope $`c_2`$,

```math
g(v_d)=
\begin{cases}
c\,v_d,& |v_d|\le v_b,
\\ \mathop{\mathrm{sgn}}(v_d)\left[f_b+c_2(|v_d|-v_b)\right],& |v_d|>v_b.
\end{cases}
```

The segments agree at each knee and both slopes are positive, making $`g`$ continuous, odd and strictly increasing. For a given force $`F`$ the inverse determines the damper extension rate uniquely,

```math
g^{-1}(F)=
\begin{cases}
F/c,& |F|\le f_b,
\\ \mathop{\mathrm{sgn}}(F)\left[f_b/c+(|F|-f_b)/c_2\right],& |F|>f_b.
\end{cases}
```

## 2. Series connection and internal force

### 2.1 Internal force equation

Let $`\delta_s`$ and $`\delta_d`$ be the spring and damper extensions. The two components carry the same force and their extension rates add to the rate of change of length, so

```math
F=k\delta_s=g(\dot\delta_d),\qquad
\dot\delta_s+\dot\delta_d=\dot l.
```

Differentiating the spring force and substituting $`\dot\delta_d=g^{-1}(F)`$ gives

```math
\dot F=k\left(\dot l-g^{-1}(F)\right).
```

Equivalently, taking the spring extension $`\delta_s=F/k`$ as the internal variable gives

```math
\dot\delta_s=\dot l-g^{-1}(k\delta_s).
```

The two representations differ only by the factor $`k`$. Here the force $`F`$ in N is one component of the internal variables $`z`$. The initial length does not determine the separate extensions, so each element requires an initial force $`F(t_0)`$.

### 2.2 Loads at the attachment points

The force on the reference end acts along the line of attachment. The opposite end carries an equal and opposite force. The wrenches on bodies $`\mathcal A`$ and $`\mathcal C`$ are

```math
\mathcal W_{A_o}^{I}[\mathcal A]=(\mathbf 0,\ F\mathbf e_I),\qquad
\mathcal W_{C_o}^{I}[\mathcal C]=(\mathbf 0,\ -F\mathbf e_I).
```

The collinear forces give zero resultant force and zero resultant moment about any point. No additional moment is needed.

### 2.3 Stored energy and dissipation

Summing the scalar products of each force with its attachment point velocity gives the power delivered to the bodies. With spring extension $`F/k`$ and damper extension rate $`g^{-1}(F)`$, the total power $`\mathcal P`$, stored energy $`\mathcal V`$ and dissipation rate $`\mathcal D`$ are

```math
\mathcal P=-F\dot l,\qquad
\mathcal V=\frac{F^2}{2k},\qquad
\mathcal D=F g^{-1}(F)\ge0.
```

The internal force equation gives

```math
\dot{\mathcal V}=\frac{F\dot F}{k}
=F\dot l-F g^{-1}(F),\qquad
\mathcal P+\dot{\mathcal V}+\mathcal D=0.
```

The total power is the negative of the power $`F\dot l`$ absorbed by the element, which satisfies the power-consistency condition in Section 4.5 of the chapter on force-element kinematics. Since $`g^{-1}(F)`$ has the sign of any nonzero $`F`$, the damper dissipates energy in both tension and compression. The stored energy is nonnegative, and the element is therefore passive.

## 3. Response characteristics

### 3.1 Relaxation at fixed length

Hold the attachment separation fixed, so $`\dot l=0`$. For $`|F(t_0)|\le f_b`$ the damper stays in the low-speed region and the force decays exponentially,

```math
F(t)=F(t_0)e^{-k(t-t_0)/c}.
```

For an initial force magnitude above the knee, let $`r=|F|`$. While $`r>f_b`$,

```math
\dot r=-k\left[\frac{f_b}{c}+\frac{r-f_b}{c_2}\right].
```

Setting $`r_*=f_b(1-c_2/c)`$ gives

```math
r(t)=r_*+[r(t_0)-r_*]e^{-k(t-t_0)/c_2}.
```

Since $`r_*<f_b`$, the magnitude reaches $`f_b`$ in finite time. From that instant the low-speed solution applies with the time origin reset to the crossing. The force tends to zero. The local relaxation times are $`c_2/k`$ at high speed and $`c/k`$ at low speed.

### 3.2 Constant rate of extension and the linear case

At constant $`\dot l=u_0`$ the steady state has $`\dot F=0`$. The damper then accounts for the entire change in length, so

```math
F_\infty=g(u_0).
```

For $`c=c_2`$, $`g(v_d)=c\,v_d`$ and $`\dot F=k\dot l-(k/c)F`$. This scalar equation has the same form as that of the [series spring-viscous-damper element](SERIES_SPRING_VISCOUS_DAMPER.en.md). The distinction lies in the direction of action. Here the force follows the line between the attachments. In the other element it follows a specified axis of the reference-end frame and generally requires an additional moment.

### 3.3 Continuity and conditions of applicability

Both $`g`$ and $`g^{-1}`$ are continuous at the knees, with unequal one-sided derivatives when $`c\ne c_2`$. The right-hand side of the force equation is Lipschitz in $`F`$. For a prescribed continuous length rate and distinct attachment points, the initial value thus determines a unique force history with continuous force and force derivative.

Interchanging the ends preserves $`l`$, $`\dot l`$ and $`F`$ while reversing $`\mathbf e_I`$, leaving the load on each body unchanged. The line of action is defined only for distinct attachment points.

## 4. Source mapping

| Theoretical object | Implementation |
|---|---|
| Element type, attachment frames and four parameters | `PointToPointSeriesSpringBilinearDamper`, `PointToPointSeriesSpringBilinearDamperParameters`, in [vehicle_force_elements.h](../../../libs/forces/include/orvd/forces/vehicle_force_elements.h) |
| Length $`l`$ and its rate $`\dot l`$ | `CalcPointToPointMotion`, in [vehicle_force_plan.cc](../../../libs/forces/src/vehicle_force_plan.cc) |
| Damping law $`g`$ and its inverse | `BilinearDamping`, `InverseBilinearDamping`, in [vehicle_force_plan.cc](../../../libs/forces/src/vehicle_force_plan.cc) |
| Force $`F\mathbf e_I`$ on the reference end in the inertial frame and internal force derivative $`\dot F`$ | `CalcForce`, in [vehicle_force_plan.cc](../../../libs/forces/src/vehicle_force_plan.cc) |
| Wrenches at the two ends | `VehicleForcePlan::CalcAppliedForces`, in [vehicle_force_plan.cc](../../../libs/forces/src/vehicle_force_plan.cc) |
| Initial internal force | `PointToPointSeriesSpringBilinearDamperForceState`, in [resolved_startup_state.h](../../../libs/configuration/include/orvd/configuration/resolved_startup_state.h) |
| Location of the internal force in the system state | `SystemInstance::series_spring_damper_force_state_range`, in [system_instance.h](../../../libs/system_assembly/include/orvd/system_assembly/system_instance.h) |
