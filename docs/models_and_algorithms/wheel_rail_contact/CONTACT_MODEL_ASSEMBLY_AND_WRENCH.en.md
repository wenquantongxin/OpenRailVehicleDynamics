[中文](CONTACT_MODEL_ASSEMBLY_AND_WRENCH.md)

# Single-wheel contact-model assembly and paired wrench

This chapter explains how `WheelRailContactModel` assembles contact geometry, normal force, creepages, Kalker coefficients and FASTSIM tangential force into the spatial wrenches of the patches in one wheel-rail pairing. This physical chain is the contact theory ORVD uses by default, called the default model below. The chapter focuses on what passes between the physical stages, the two roles of rail material reference point `R`, how forces and moments change reduction point and basis, and which physical quantities a contact theory receives and returns; the effective rolling radius of the default model is also defined here.

## 1. Five-stage physical chain

Contact between one wheel and one rail consists of five theoretical stages:

1. **Contact geometry**: wheel and rail profiles plus relative pose produce zero or more patches, together with each patch's rail material reference point, width along the rail surface, overlap area, longitudinal chord length, local radius and rail profile slope angle.
2. **Normal contact**: the patch's area, width, longitudinal chord length and normal approach speed produce normal force $`N`$, equivalent penetration $`\delta_{\mathrm{eq}}`$ and contact-ellipse semi-axes $`a`$ and $`b`$.
3. **Creepages**: relative translation and rotation in the contact frame, normalized by the magnitude of the creepage reference speed $`V`$, give $`\xi_x`$, $`\xi_y`$ and $`\xi_{sp}`$. The signed value of $`V`$ accompanies the three creepages to the tangential solver.
4. **Kalker coefficients**: semi-axis ratio $`a/b`$ and material Poisson's ratio produce $`C_{11}`$, $`C_{22}`$ and $`C_{23}`$, from which the tangential local flexibilities follow.
5. **Tangential contact**: the sign of $`V`$ gives the direction of travel. The normal load $`N`$, $`a`$, $`b`$, the friction coefficient, the creepages and the local flexibilities determine $`F_x`$ and $`F_y`$ in the contact frame.

The assembly layer then transforms $`(F_x,F_y,N)`$ into a force in the track frame, places it at rail material reference point `R`, and forms a paired wrench. The internal theory of each stage is described in [contact geometry](CONTACT_GEOMETRY.en.md), [normal contact force](NORMAL_CONTACT_FORCE.en.md), [creepages and the contact frame](CREEPAGE_AND_CONTACT_FRAME.en.md), [Kalker linear creepage coefficients](KALKER_COEFFICIENTS.en.md) and [FASTSIM tangential contact](TANGENTIAL_CONTACT_FASTSIM.en.md).

## 2. Input kinematics and the stationary-rail assumption

Contact geometry consumes only the relative-pose scalars of the wheel and rail profiles. Mechanical assembly additionally needs the rigid placement of the rail profile in track frame `T` and the position, velocity and wheel-body angular velocity of the wheel-profile datum. All patches on one wheel share the carrier station rate and the creepage reference rotation rate. Each patch uses its own local rolling radius to form the reference speed. The spin-free wheel-profile orientation is also part of the contact input (Section 7.1); the default model takes only its axle direction, for the effective rolling radius of Section 7.3.

In this model, the rail is a geometric constraint carried by the line, not a state- and inertia-bearing rigid body in the vehicle multibody tree. Rail material velocity is therefore zero. Relative velocity at contact is supplied entirely by wheel rigid-body motion evaluated at the designated rail material point. This assumption does not state that rail dynamics are absent in general; it states that they are not degrees of freedom of the current contact element.

## 3. Rail material reference point R

The geometry stage supplies the coordinates $`\mathbf r_R=(x_R,Y_R,Z_R)`$ of `R` in the rail profile frame: the lateral coordinate is that of the centroid of the overlap region, the vertical coordinate is the height of the undeformed rail surface there, and the longitudinal coordinate is composed, through the pose yaw and the pose roll, from the centroid's longitudinal coordinate on the wheel, its wheel station and its radial offset; see Section 3.7 of [contact geometry](CONTACT_GEOMETRY.en.md). The rail profile is placed in the track frame at origin $`\mathbf o_c`$ with attitude $`R_{TT_\ell}`$; in addition to the rail cant, the latter carries the two slope angles of the alignment and vertical irregularities, the roll irregularity, and the attitude difference between the track frames at the carrier station and at the section station; see Section 3.3 of [wheel-rail pose reduction and irregularity inputs](WHEEL_RAIL_POSE_REDUCTION.en.md). The position vector of `R` in the track frame is

```math
\mathbf x_R=\mathbf o_c+R_{TT_\ell}\,\mathbf r_R.
```

Let $`\mathbf o_W`$ and $`\mathbf v_o`$ be the position and velocity of the wheel-profile datum, and let $`\boldsymbol\omega`$ be the actual wheel-body angular velocity. Wheel material velocity at `R` and the relative angular velocity are

```math
\Delta\mathbf v
=\mathbf v_o+\boldsymbol\omega\times(\mathbf x_R-\mathbf o_W),
\qquad
\Delta\boldsymbol\omega=\boldsymbol\omega.
```

The wheel-profile orientation excludes wheel spin: the geometric placement of an axisymmetric profile does not change with spin, whereas spin is contained in $`\boldsymbol\omega`$ and affects material velocity.

`R` serves two purposes at once. First, wheel and rail material velocities are compared at this one spatial position, which yields the normal approach speed and the creepages. Second, the contact force is applied at this very point, and the paired wrench is reduced about it. Because the same point is used for velocity and for force, the power of the contact force is the inner product of the force and the relative velocity at this point. `R` is a point on the undeformed rail surface; it is neither a wheel-surface point nor the pressure centroid, and the model defines no separate wheel-side force application point. Taking `R` on the undeformed rail surface as the application point is a choice of the default model and does not hold for every contact theory: other contact theories may return application points of their own (Section 7.2).

## 4. Force in the contact frame

Contact frame `C` is composed from the attitude of the rail profile frame and the patch's `rail_profile_slope_angle_radians`, with rotation $`R_{TC}=R_{TT_\ell}R_x(\alpha_r)`$ into the track frame; see Section 2.1 of [creepages and the contact frame](CREEPAGE_AND_CONTACT_FRAME.en.md). The same contact frame is used for normal approach speed, creepages and final force transformation, preventing the three parts from using different surface directions.

The normal $`+z_C`$ points into the rail, so the normal component of the rail-on-wheel force is $`-N`$. The forces in the contact and track frames are

```math
\mathbf f_C=
\begin{bmatrix}F_x\\F_y\\-N\end{bmatrix},
\qquad
\mathbf f_T=R_{TC}\mathbf f_C.
```

The default model does not output a direct spin moment about the patch normal, so at application point `R`,

```math
\mathbf m_R=\mathbf 0.
```

Contact moments observed by the vehicle at other reference points arise from the lever arm of $`\mathbf f_T`$, not from adding a within-patch spin moment here. The zero direct moment within a patch is likewise a choice of the default model only: other contact theories may give a non-zero moment about their own application points (Section 7.2).

## 5. Spatial-wrench algebra

### 5.1 Changing the reduction point

Write a spatial wrench as $`\mathcal W=(\mathbf m,\mathbf f)`$. If it is initially reduced about point $`\mathbf a`$ and is moved to point $`\mathbf b`$ without changing basis, then

```math
\mathbf f_b=\mathbf f_a,
\qquad
\mathbf m_b=\mathbf m_a+(\mathbf a-\mathbf b)\times\mathbf f_a.
```

This is `TransportWrench`. The vector in the cross product runs from the new reduction point to the old one.

### 5.2 Changing the expression basis

If rotation $`R`$ rewrites components from the old basis into the new basis without changing the reduction point, then

```math
\mathbf f'=R\mathbf f,
\qquad
\mathbf m'=R\mathbf m.
```

This is `RotateWrench`. Changing point and changing basis are different operations. When rotation also changes point coordinates, their order cannot be interchanged without specifying the geometric relation explicitly.

### 5.3 Paired wrench

`MakePairedContactWrench` constructs both halves of the interaction, $`(\mathbf m,\mathbf f)`$ and $`(-\mathbf m,-\mathbf f)`$, from one wheel-side moment and force $`(\mathbf m,\mathbf f)`$; the two are expressed in the same basis and reduced about the same point. The default model takes `R` as this point, with $`\mathbf m=\mathbf m_R=\mathbf 0`$ and $`\mathbf f=\mathbf f_T`$:

```math
\mathcal W_{\mathrm{rail\ on\ wheel}}=(\mathbf 0,\mathbf f_T),
\qquad
\mathcal W_{\mathrm{wheel\ on\ rail}}=(\mathbf 0,-\mathbf f_T).
```

Storing the pair together ensures that action and reaction are formed from the same numbers. If the two halves are later transported to different reference points, their added moments must be computed from their respective lever arms; negating at one point does not imply componentwise cancellation of moments about every other point.

## 6. Assembly algorithm

For one supplied wheel-rail state, the physical calculation in `WheelRailContactModel::Evaluate` can be summarized as

```text
patches = contact_geometry(relative_pose)
for each geometric patch:
    x_R = place_rail_reference_point(patch, rail_profile_frame)
    relative_motion = wheel_rigid_motion_at(x_R) - stationary_rail_motion
    frame = contact_frame(rail_profile_frame.rotation, patch.rail_profile_slope_angle)

    v_n = dot(frame.normal, relative_motion.velocity)
    normal = normal_contact(patch.area, patch.arc_width, patch.longitudinal_length, v_n)
    if normal load is not positive: continue

    creepages = contact_creepages(relative_motion, frame, patch.rolling_radius)
    mu = friction_law(creepages)
    (F_x, F_y) = tangential_contact(normal, creepages, mu)

    f_C = (F_x, F_y, -N)
    f_T = frame.rotation * f_C
    emit paired_wrench(point = x_R, force = f_T, direct_moment = 0)
```

Tangential force is not evaluated when normal load is non-positive, because no normal constraint remains to provide Coulomb friction capacity; such a patch does not enter the result. With multiple patches, each patch independently follows the chain above.

## 7. Inputs and outputs of a contact theory

The physical chain of Sections 1 to 6 is one contact theory; the source calls a contact theory a contact solver, and the default model is the one named `EecFastsimSolver`. Vehicle force assembly depends only on the physical quantities a contact theory receives and returns, not on its internal steps; these quantities are the same for every contact theory. How they are formed from the multibody state and how the returned loads are combined into the wrench on the wheel body is described in [Contact force plan kinematics](CONTACT_FORCE_PLAN_KINEMATICS.en.md).

### 7.1 Quantities received

For one wheel and its rail, a contact theory receives the side of the wheel and the following quantities (`WheelRailContactInput`):

- The four pose scalars: pose roll $`\varphi`$, pose yaw $`\beta`$, lateral offset $`d_y`$ and vertical raise $`d_z^{\uparrow}`$, positive upward, measured between the wheel-profile datum and the rail profile frame; see Section 3.5 of [wheel-rail pose reduction and irregularity inputs](WHEEL_RAIL_POSE_REDUCTION.en.md).
- The origin $`\mathbf o_c`$ and attitude $`R_{TT_\ell}`$ of the rail profile frame in track frame `T`.
- The rigid motion of the wheel-profile datum, every quantity expressed in `T`. The datum is the centre of that side's nominal rolling circle on the axle, with position $`\mathbf o_W`$ and velocity $`\mathbf v_o`$; the wheel-profile orientation excludes spin, and its three columns point along the circumferential direction, the axle direction and radially downward; the wheel-body angular velocity $`\boldsymbol\omega`$ includes spin.
- The signed carrier station rate $`\dot s_c`$ (`station_rate_meters_per_second`) and the creepage reference rotation rate $`\Omega`$ (`creep_reference_rotation_rate_radians_per_second`). $`\dot s_c`$ is positive in the direction of increasing station. For a rigid wheelset $`\Omega`$ is the wheelset pitch rate relative to the track frame. For an independently rotating wheel it is the rotation rate of the wheel about the axle relative to the carrier. In both cases $`\Omega<0`$ in forward rolling.

`T` is taken at the carrier station. The input contains no rail velocity: rail material is stationary (Section 2), so $`\mathbf v_o`$ and $`\boldsymbol\omega`$ are the velocity and angular velocity relative to the rail.

### 7.2 Quantities returned

A contact theory returns zero or more loaded contact patches. Each patch gives the following quantities (`ContactPatchLoad`):

- The position $`\mathbf x`$ of the application point in `T`.
- The rail-on-wheel wrench $`(\mathbf m,\mathbf f)`$, expressed in `T`, with the moment taken about $`\mathbf x`$.
- The three components of the same force in the contact frame of the patch: the longitudinal force $`F_x`$ and lateral force $`F_y`$ on the wheel, and the normal force $`N`$, positive in compression. The contact normal points into the rail, the normal component of the rail-on-wheel force is $`-N`$, and the components of $`\mathbf f`$ in the contact frame are therefore $`(F_x,F_y,-N)`$.
- The longitudinal and lateral creepages $`\xi_x`$ and $`\xi_y`$.
- The contact-frame angle $`\alpha_C=\mathop{\mathrm{atan2}}(-n_{T,y},\,n_{T,z})`$, the inclination of the contact normal $`\mathbf n_T`$ within the cross-section of the track frame.

The default model supplies these quantities as described in Sections 3 to 6: the loaded patches are those with $`N>0`$, $`\mathbf x=\mathbf x_R`$, $`\mathbf m=\mathbf m_R=\mathbf 0`$ and $`\mathbf f=\mathbf f_T`$, that is, the rail-on-wheel half of the paired wrench; $`\xi_x`$ and $`\xi_y`$ have the velocity of the wheel relative to the rail as numerator and, together with $`\alpha_C`$, are formed as in Sections 3.2 and 2.1 of [creepages and the contact frame](CREEPAGE_AND_CONTACT_FRAME.en.md).

For each wheel-rail interface, the vehicle force plan transports the rail-on-wheel wrench of every patch from its own application point to the wheel-body origin, sums the wrenches in the carrier-station track frame, then rotates the total into the inertial frame and applies it to the wheel body. Because the rail is not a rigid body in the multibody tree, the wheel-on-rail half of the pair is not applied as a rigid-body external force.

### 7.3 Effective rolling radius

A contact theory also gives, for the contact input of one wheel, an effective rolling radius $`r_{\mathrm{eff}}`$. It does not enter the contact force; it only sets the rotation rate of a wheel of a starting vehicle: when the vehicle starts to run at speed $`v`$, the rotation rate it sets has magnitude $`v/r_{\mathrm{eff}}`$. The vehicle may still be at rest when this radius is evaluated.

When exactly one patch is loaded, the default model takes the distance from point `R` to the axle:

```math
r_{\mathrm{eff}}=\left\lVert(\mathbf x_R-\mathbf o_W)-\bigl[(\mathbf x_R-\mathbf o_W)\cdot\mathbf a\bigr]\mathbf a\right\rVert,
```

where $`\mathbf a`$ is the unit vector of the axle direction, the second column of the wheel-profile orientation, unrelated to the reduction point $`\mathbf a`$ of Section 5.1. With no loaded patch, or with more than one, it takes the nominal rolling radius $`r_0`$ of the profile.

## 8. Model scope and approximations

The assembly inherits the applicability limits and non-smooth features of its stages: patch appearance, disappearance and merging; unilateral normal contact; the low-speed creepage reference convention; piecewise-linear Kalker coefficients and their asymptotic junctions; and FASTSIM adhesion-slip transitions and adaptive strips. Assembly does not remove these features.

The default model also makes four explicit choices: rail material is stationary within the contact element; patches have no direct elastic coupling to one another; direct within-patch spin moment is zero; and the contact force is applied at reference point `R` on the undeformed rail surface rather than at the pressure centroid. The stationary rail follows from the contact input itself, which contains no rail velocity, and is the same for every contact theory; the other three are choices of the default model, and other contact theories may differ. Introducing any of these quantities into vehicle dynamics requires extending the corresponding physical stage; they cannot be recovered uniquely from the existing paired force wrench.

## 9. Source mapping

| Theoretical object | Primary implementation |
|---|---|
| Five-stage assembly and construction of `R` | `WheelRailContactModel::Evaluate`; see [`wheel_rail_contact_model.cc`](../../../libs/wheel_rail_contact/src/wheel_rail_contact_model.cc) |
| Per-patch result | `WheelRailContactPatchResult`; see [`wheel_rail_contact_model.h`](../../../libs/wheel_rail_contact/include/orvd/wheel_rail_contact/wheel_rail_contact_model.h) |
| Quantities a contact theory receives and returns | `WheelRailContactInput`, `WheelProfileRigidMotion`, `ContactPatchLoad`; see [`wheel_rail_contact_solver.h`](../../../libs/wheel_rail_contact/include/orvd/wheel_rail_contact/wheel_rail_contact_solver.h) |
| Quantities returned by the default model and its effective rolling radius | `EecFastsimSolver::Evaluate`, `EecFastsimSolver::CalcEffectiveRollingRadius`; see [`eec_fastsim_solver.cc`](../../../libs/wheel_rail_contact/src/eec_fastsim_solver.cc) |
| Contact frame and relative motion | `ContactFrame`, `ContactRelativeMotion`; see [`contact_creepage.h`](../../../libs/wheel_rail_contact/include/orvd/wheel_rail_contact/contact_creepage.h) |
| Wrench point transport and basis rotation | `TransportWrench`, `RotateWrench`; see [`contact_wrench.cc`](../../../libs/wheel_rail_contact/src/contact_wrench.cc) |
| Paired wrench | `PairedContactWrench`, `MakePairedContactWrench`; see [`contact_wrench.h`](../../../libs/wheel_rail_contact/include/orvd/wheel_rail_contact/contact_wrench.h) and [`contact_wrench.cc`](../../../libs/wheel_rail_contact/src/contact_wrench.cc) |
| Multi-patch transport, summation and application | `WheelRailContactForcePlan::CalcAppliedForcesImpl`; see [`wheel_rail_contact_force_plan.cc`](../../../libs/forces/src/wheel_rail_contact_force_plan.cc) |
