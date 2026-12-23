[中文](CREEPAGE_AND_CONTACT_FRAME.md)

# Creepages and the contact frame

This chapter explains how ORVD expresses relative motion at a contact in the contact frame and forms longitudinal creepage, lateral creepage, spin creepage and normal approach speed. The theoretical definitions and their implementation reside in [`contact_creepage.h`](../../../libs/wheel_rail_contact/include/orvd/wheel_rail_contact/contact_creepage.h) and [`contact_creepage.cc`](../../../libs/wheel_rail_contact/src/contact_creepage.cc), respectively.

## 1. Scope and notation

Contact geometry supplies the rail material reference point, local rolling radius and rail profile slope angle, and pose reduction supplies the rail profile frame; this chapter defines the kinematic quantities built from them. See [normal contact force](NORMAL_CONTACT_FORCE.en.md) for the normal law, [Kalker linear creepage coefficients](KALKER_COEFFICIENTS.en.md) and [FASTSIM tangential contact](TANGENTIAL_CONTACT_FASTSIM.en.md) for the tangential law, and [contact-model assembly and paired wrench](CONTACT_MODEL_ASSEMBLY_AND_WRENCH.en.md) for the final assembly.

Unless stated otherwise, vectors are expressed in the track frame `T`. The notation is:

| Symbol | Meaning |
|---|---|
| $R_{TT_\ell}$ | Rotation from the rail profile frame $T_\ell$ into track frame `T`; see Section 3.3 of [wheel-rail pose reduction and irregularity inputs](WHEEL_RAIL_POSE_REDUCTION.en.md) |
| $R_{TC}$ | Rotation from contact frame `C` into track frame `T` |
| $\alpha_r$ | Rail profile slope angle at the patch centroid, measured in the rail profile frame |
| $\phi_r$ | Side-signed rail-cant roll of that side's rail |
| $\mathbf n_T$ | Contact normal expressed in `T` |
| $\mathbf v_T$, $\boldsymbol\omega_T$ | Translational and angular velocity of the wheel relative to the rail at contact |
| $\dot\ell$ | Path rate at which the contact advances along the line |
| $\Omega$ | Wheel rotation rate about the axle; negative in forward rolling under the repository convention |
| $r$ | Local rolling radius at the patch centroid |
| $v_{\mathrm{rim}}$ | Rim speed at the contact |
| $V_0$, $V$ | Creepage reference speed before and after flooring |
| $\xi_x$, $\xi_y$, $\xi_{sp}$ | Longitudinal, lateral and spin creepage |
| $v_n$ | Normal approach speed; positive in approach |

## 2. Contact frame and relative motion

### 2.1 Contact frame from the rail profile frame and the rail profile slope angle

`MakeContactFrame` starts from the rail profile frame and rotates it further about its longitudinal axis through the rail profile slope angle:

$$
R_{TC}=R_{TT_\ell}\,R_x(\alpha_r),
\qquad
R_x(\alpha_r)=
\begin{bmatrix}
1&0&0\\
0&\cos\alpha_r&-\sin\alpha_r\\
0&\sin\alpha_r&\cos\alpha_r
\end{bmatrix}.
$$

With the three columns of $R_{TT_\ell}$ denoted $\mathbf e_x^\ell,\mathbf e_y^\ell,\mathbf e_z^\ell$, the three axes of the contact frame are

$$
\mathbf e_x^C=\mathbf e_x^\ell,
\qquad
\mathbf e_y^C=\cos\alpha_r\,\mathbf e_y^\ell+\sin\alpha_r\,\mathbf e_z^\ell,
\qquad
\mathbf n_T=\cos\alpha_r\,\mathbf e_z^\ell-\sin\alpha_r\,\mathbf e_y^\ell .
$$

The longitudinal axis of the contact frame is the longitudinal direction of the rail itself, and the normal is the normal, at the patch centroid, of the rail surface as placed in space. The rail profile frame already contains the attitude of the line at the section station, the slopes of the alignment and vertical irregularities, the roll irregularity and the rail cant, so the contact frame is a three-dimensional attitude: when an alignment or vertical slope is present, its longitudinal axis does not coincide with that of the track frame, and the normal also has a longitudinal component. On a straight line without irregularities and with constant grade and superelevation $R_{TT_\ell}=R_x(\phi_r)$, and the contact frame reduces to a pure roll through $\phi_r+\alpha_r$ about the longitudinal axis of the track frame.

The implementation uses `ContactPatch::rail_profile_slope_angle_radians`. Two other angles on the same patch do not enter the contact frame: `rail_slope_angle_radians` adds to $\alpha_r$ the nominal rail cant carried by contact geometry itself and is reported only; `common_normal_angle_radians` describes the inclination of the rail-surface normal relative to the wheel-profile axes.

The contact-frame angle reported per patch is the inclination of the normal within the cross-section of the track frame:

$$
\alpha_C=\operatorname{atan2}(-n_{T,y},\,n_{T,z}).
$$

On a straight line under the same conditions it equals $\phi_r+\alpha_r$, the longitudinal axis of the contact frame coincides with that of the track frame, and the normal is $\mathbf n_T=[0,\,-\sin\alpha_C,\,\cos\alpha_C]^{\mathsf T}$.

Relative translational and angular velocities are expressed in the contact frame with the transpose of the rotation:

$$
\mathbf v_C=R_{TC}^{\mathsf T}\mathbf v_T,
\qquad
\boldsymbol\omega_C=R_{TC}^{\mathsf T}\boldsymbol\omega_T.
$$

### 2.2 Motion at the rail material reference point

The assembly layer forms the relative motion at the rail material reference point `R`. Contact geometry supplies the coordinates $(x_R,Y_R,Z_R)$ of `R` in the rail profile frame; with $\mathbf o_c$ denoting the rail profile origin, its position in the track frame is

$$
\mathbf x_R=\mathbf o_c+R_{TT_\ell}\begin{bmatrix}x_R\\Y_R\\Z_R\end{bmatrix}.
$$

Let $\mathbf o_W$ and $\mathbf v_o$ be the position and velocity of the wheel-profile datum and $\boldsymbol\omega$ the wheel-body angular velocity. Then

$$
\mathbf v_T=\mathbf v_o+\boldsymbol\omega\times(\mathbf x_R-\mathbf o_W),
\qquad
\boldsymbol\omega_T=\boldsymbol\omega.
$$

The rail is stationary geometry carried by the line rather than a state-bearing rigid body in the multibody system, so its material velocity is zero. The relative material velocity is formed at `R`, and the contact force is applied at `R` as well; the same point serves both purposes, as explained in [contact-model assembly and paired wrench](CONTACT_MODEL_ASSEMBLY_AND_WRENCH.en.md).

## 3. Creepages

### 3.1 Reference speed

The rim speed and the unfloored reference speed are

$$
v_{\mathrm{rim}}=-\Omega r,
\qquad
V_0=\frac{1}{2}\left(\dot\ell+v_{\mathrm{rim}}\right).
$$

Their mean is the reference speed this model adopts to normalize relative slip into creepage. It corresponds to the rolling velocity of rolling-contact theory, the mean of the speeds at which the material particles of the two bodies pass through the contact patch; a creepage is the rigid slip velocity of the wheel relative to the rail divided by the rolling velocity; see Kalker, [Rolling Contact Phenomena: Linear Elasticity](https://doi.org/10.1007/978-3-7091-2782-7_1).

The correspondence is exact in the ideal case: rolling on straight track without angle of attack, with the difference in radius caused by penetration neglected, rail material flows backward relative to the patch at $\dot\ell$ and wheel material at $v_{\mathrm{rim}}$, and pure rolling is $\dot\ell=v_{\mathrm{rim}}$. In general spatial motion the three quantities have different origins and no such identity holds between them: $\dot\ell$ is the path rate at the projection station of the carrier, $r$ is taken from the geometric envelope, and the material velocity is formed at the rail reference point `R`. On a planar curve, for example, the velocity scale along the line of a point at lateral offset $y$ carries the factor $1-\kappa y$; see section 4.3 of [Contact force plan kinematics](CONTACT_FORCE_PLAN_KINEMATICS.en.md). In these cases $V_0$ is still taken as defined above.

To define the division near standstill, the implementation applies a signed floor $V_{\min}>0$:

$$
V=
\begin{cases}
V_0,&|V_0|\ge V_{\min},\\
\operatorname{copysign}(V_{\min},V_0),&0<|V_0|<V_{\min},\\
+V_{\min},&V_0=0.
\end{cases}
$$

This is an explicit low-speed modelling convention, not a smooth regularization. $V$ changes sign at $V_0=0$ and is continuous but not differentiable at $|V_0|=V_{\min}$.

Any claim about a sign reversal must state its conditions. If a numerator retains the same nonzero value on both sides of $V_0=0$, its quotient reverses sign when $V$ does. If the numerator also passes through zero, changes sign, or changes magnitude, the reference speed alone does not determine the sign of the corresponding creepage. The three creepages therefore do not possess an unconditional simultaneous-sign-reversal invariant during an actual vehicle reversal.

### 3.2 Definitions of the three creepages

The implementation uses

$$
\xi_x=\frac{v_{C,x}}{V},
\qquad
\xi_y=\frac{v_{C,y}}{V},
\qquad
\xi_{sp}=\frac{\omega_{C,z}}{V}.
$$

$\xi_x$ and $\xi_y$ are dimensionless; $\xi_{sp}$ has dimension $\mathrm{m}^{-1}$. The numerator of longitudinal creepage is the component of relative velocity along the longitudinal direction of the rail and is independent of $\alpha_r$. Spin is the projection of wheel angular velocity onto the contact normal:

$$
\omega_{C,z}=\mathbf n_T\cdot\boldsymbol\omega_T.
$$

Under the straight-line conditions of Section 2.1, $v_{C,x}=v_{T,x}$ and the numerator of spin becomes

$$
\omega_{C,z}=-\sin\alpha_C\,\omega_{T,y}+\cos\alpha_C\,\omega_{T,z}.
$$

### 3.3 Normal approach speed

Normal approach speed is the normal velocity component in the contact frame:

$$
v_n=\mathbf n_T\cdot\mathbf v_T=v_{C,z}.
$$

The vertical axis of the rail profile frame points downward and $\mathbf n_T$ points into the rail, so a wheel approaching the rail along the normal has $v_n>0$. The normal contact law uses this sign convention for its damping term. Under the straight-line conditions of Section 2.1, $v_n=-\sin\alpha_C\,v_{T,y}+\cos\alpha_C\,v_{T,z}$.

### 3.4 Rolling-radius convention

The radius $r$ in the reference speed is the local rolling radius `rolling_radius_meters` supplied by contact geometry at the patch centroid: the distance to the axle of the point of the wheel envelope at the lateral coordinate of the centroid, with its circumferential angle estimated from the common-normal angle. It is the $r_c$ of Section 3.6 of [contact geometry](CONTACT_GEOMETRY.en.md). This implementation does not subtract elastic penetration from $r$.

## 4. Numerical structure and applicability

The calculation order is: construct $R_{TC}$ and $\mathbf n_T$, rotate relative motion into the contact frame, form $V$, and then calculate the three creepages. Normal approach speed is projected with the same contact frame. The normal approach speed, the creepages and the final force vector therefore use one and the same contact frame.

For bounded numerators, the reference-speed floor keeps the ratios bounded near exact standstill but retains two non-smooth features: the sign jump at $V_0=0$ and the derivative corner at $|V_0|=V_{\min}$. The model is intended for rolling regimes with a well-defined travel direction. Under sustained low-speed reversal, this floor remains part of the contact model and passes its piecewise structure into the downstream tangential force.

## 5. Source mapping

| Theoretical object | Primary implementation |
|---|---|
| Contact frame and normal | `ContactFrame` (struct defined in `contact_creepage.h`) and `MakeContactFrame`; see [`contact_creepage.cc`](../../../libs/wheel_rail_contact/src/contact_creepage.cc) |
| Relative motion and creepages | `ContactRelativeMotion`, `Creepages`, `CreepageConfiguration` (structs defined in `contact_creepage.h`) and `ComputeCreepages`; see [`contact_creepage.cc`](../../../libs/wheel_rail_contact/src/contact_creepage.cc) |
| Normal approach speed | `ComputeNormalApproachSpeed`; see [`contact_creepage.cc`](../../../libs/wheel_rail_contact/src/contact_creepage.cc) |
| Rigid-body velocity at point `R` | `WheelRailContactModel::Evaluate`; see [`wheel_rail_contact_model.cc`](../../../libs/wheel_rail_contact/src/wheel_rail_contact_model.cc) |
| Geometric origin of $\alpha_r$, `R` and local radius | `ContactPatch`; see [`contact_geometry.h`](../../../libs/wheel_rail_contact/include/orvd/wheel_rail_contact/contact_geometry.h) |
