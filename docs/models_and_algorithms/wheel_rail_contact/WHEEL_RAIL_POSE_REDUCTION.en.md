[中文](WHEEL_RAIL_POSE_REDUCTION.md)

# Wheel-rail pose reduction and irregularity inputs

This document explains how ORVD places the rail section in space and reduces the three-dimensional pose of the non-spinning wheel profile relative to that section to the four pose scalars used by contact geometry: pose roll, pose yaw, lateral offset and vertical raise. It also explains how lateral, vertical, gauge and roll irregularities enter the placement of the rail section. The non-spinning wheel profile is carried by the profile carrier: the carrier is the wheelset on the rigid-wheelset path and the axle body on the independently rotating wheel path. The model is implemented by [wheel_rail_pose.cc](../../../libs/wheel_rail_contact/src/wheel_rail_pose.cc), [roll_yaw_pitch.cc](../../../libs/wheel_rail_contact/src/roll_yaw_pitch.cc), [track_irregularity_field.cc](../../../libs/wheel_rail_contact/src/track_irregularity_field.cc) and [rail_gauge_datum.cc](../../../libs/wheel_rail_contact/src/rail_gauge_datum.cc); the section station is determined in [wheel_rail_contact_force_plan.cc](../../../libs/forces/src/wheel_rail_contact_force_plan.cc).

## 1. Scope

The reduction has two steps. The first places the rail section at one station and yields the origin and attitude of the rail profile frame in the track frame; the irregularities enter in this step: the lateral, vertical and gauge components each enter by their value and by their first derivative with respect to station, whereas the roll component enters by its angle alone and its derivative with respect to station takes no part in the computation. The initial value of the section station additionally uses the derivatives of the lateral and gauge components at the shared carrier station (section 3.7). The second expresses the center of the nominal rolling circle and the axle direction in the rail profile frame and reads the four pose scalars from them. Both steps use only position and attitude and read no velocity.

The output describes only the pose of the wheel profile relative to that rail section. The relative velocity of wheel and rail material points, the contact frame and the transfer of forces are treated in the subsequent documents. The spectrum and stochastic realization of irregularities are covered in [Track-irregularity spectra and their spatial random realization](../track_irregularity_spectra/TRACK_IRREGULARITY_SPECTRA.en.md). Consumption of the four pose scalars is covered in [Contact geometry](CONTACT_GEOMETRY.en.md), the contact frame and creepages in [Creepages and the contact frame](CREEPAGE_AND_CONTACT_FRAME.en.md), and the kinematics of the force-assembly layer in [Contact force plan kinematics](CONTACT_FORCE_PLAN_KINEMATICS.en.md).

## 2. Notation

Coordinates and signs follow [Conventions and notation](../CONVENTIONS_AND_NOTATION.en.md). The track frame is $`T`$, with $`x`$ along increasing track station, $`y`$ to the right and $`z`$ downward; $`\mathbf e_1=\mathbf e_x`$, $`\mathbf e_2=\mathbf e_y`$ and $`\mathbf e_3=\mathbf e_z`$ are the unit basis vectors along those three axes. This document's $`T`$ is the track frame at the shared carrier station $`s_c`$; the track frame at another station is written $`T(s)`$.

The four pose scalars keep the shared symbols $`\varphi,\beta,d_y,d_z^{\uparrow}`$ of the wheel-rail pose scalars section of the conventions document; this document coins no letters of its own for them.

| Symbol | Meaning | Implementation quantity |
|---|---|---|
| $`W`$ | Non-spinning wheel-profile frame, with attitude $`R_{TW}`$ | `WheelProfileRigidMotion::rotation_track_from_profile` |
| $`\phi_w,\psi_w`$ | X-Z-Y roll and yaw of the carrier's profile attitude | the carrier's `roll_radians`, `yaw_radians` |
| $`\mathbf o_B`$, $`y_B`$ | Coordinates in $`T`$ of the profile-carrier origin and their lateral component | `body_origin_in_track_meters` |
| $`\sigma`$ | Signed wheel-profile lateral datum along the axle | `wheel_lateral_datum_meters` |
| $`\mathbf a`$ | Unit vector of the axle direction | second column of $`R_{TW}`$ |
| $`\mathbf o_W`$ | Wheel profile datum: the center of the nominal rolling circle on the axle | `WheelProfileRigidMotion::origin_track_meters` |
| $`r_0`$ | Nominal rolling radius | `nominal_rolling_radius_meters` |
| $`y_\epsilon,z_\epsilon,g_\epsilon,\phi_\epsilon`$ | Lateral, vertical, gauge and roll irregularities | the four channels of `TrackIrregularityField` |
| $`\varsigma`$ | Side sign, $`+1`$ for the right side and $`-1`$ for the left | mathematical encoding of `WheelSide` |
| $`Y_\epsilon'`$ | Alignment slope of that side's rail | `RailAlignmentSlope` |
| $`y_r,\phi_r`$ | Nominal lateral datum of the rail-profile origin and rail-cant roll | `rail_lateral_datum_meters`, `rail_roll_radians` |
| $`z_r`$ | Nominal rail vertical offset of that wheel-rail interface | `rail_vertical_datum_meters`, supplied per interface |
| $`T_\ell`$ | Rail profile frame, with origin $`\mathbf o_c`$ and attitude $`R_{TT_\ell}`$ | `RailProfileFrame` |
| $`\mathbf c,\mathbf a'`$ | Rolling-circle center coordinates and axle direction in $`T_\ell`$ | `center_in_rail_meters`, `axle_in_rail` |
| $`\varphi,\beta`$ | Pose roll and pose yaw, the latter being the angle of attack | `ContactPoseScalars::roll_radians`, `yaw_radians` |
| $`d_y,d_z^{\uparrow}`$ | Encoded lateral offset and upward-positive vertical raise | `ContactPoseScalars::lateral_offset_meters`, `vertical_raise_meters` |
| $`s_c,s_e`$ | Shared carrier station and that side's rail section station | `track_station_meters`, `effective_station_meters` |
| $`\kappa`$ | Planar track curvature at $`s_c`$, in this document | `curvature_radians_per_meter` |

Gauge irregularity $`g_\epsilon`$ is positive for narrowing; roll irregularity $`\phi_\epsilon`$ is positive about $`+x_T`$.

## 3. Model

### 3.1 The two frames

The reduction uses two frames:

1. The track frame $`T`$ carries the placement of the profile carrier and all kinematic quantities, and moves along the line with the shared carrier station $`s_c`$.
2. The rail profile frame $`T_\ell`$ is the rail cross-section's own axis system as placed in space: its $`y`$–$`z`$ plane is the cross-section in which contact geometry compares the two profile curves, and its $`x`$ axis is the longitudinal direction of the rail at that location.

The attitude of $`T_\ell`$ is composed, in order, of the attitude of the line at the section station, the alignment slope of that side's rail and the vertical slope, the roll irregularity and the rail cant; the alignment slope contains the derivatives of both the lateral and the gauge components (section 3.2). The pose scalars, the contact frame and the rail material reference point all refer to this one frame; no separate cross-sectional axis system containing rail cant alone is introduced.

### 3.2 Irregularity field and the quantities of each rail

The four components are represented by natural cubic splines $`\eta_y(s)`$, $`\eta_z(s)`$, $`\eta_g(s)`$ and $`\eta_\phi(s)`$; their knots and domains need not coincide. The gauge and roll components may be absent, and an absent component is identically zero. Let the closed domain of a channel be $`I_q=[s_0^q,s_n^q]`$ and the line's own defined interval be $`I_T`$. For each component $`q\in\{y,z,g,\phi\}`$, the field that actually enters contact assembly is

```math
q_\epsilon(s)=
\begin{cases}
\eta_q(s), & s\in I_q\cap I_T,
\\ 0, & \text{otherwise},
\end{cases}
\qquad
q_\epsilon'(s)=
\begin{cases}
\eta_q'(s), & s\in I_q\cap I_T,
\\ 0, & \text{otherwise}.
\end{cases}
```

The irregularity wrapper first supplies zero value and zero slope outside $`I_q`$, and contact assembly then treats the whole field as absent outside $`I_T`$; this differs from the endpoint-value continuation of the underlying natural spline. At a boundary belonging to both closed intervals, it still returns the knot value and the one-sided interior slope. A nonzero value at either activation boundary therefore creates a discontinuity in the assembled field. Of the four derivatives, pose reduction uses $`y_\epsilon'`$, $`z_\epsilon'`$ and $`g_\epsilon'`$ and does not use $`\phi_\epsilon'`$.

Each of the two rails takes half of the gauge irregularity. The lateral displacement and alignment slope of that side's rail are

```math
Y_\epsilon=y_\epsilon-\varsigma\frac{g_\epsilon}{2},
\qquad
Y_\epsilon'=y_\epsilon'-\varsigma\frac{g_\epsilon'}{2}.
```

### 3.3 Placement of the rail section

At station $`s`$, the irregularity gives the displacement and attitude of the section:

```math
\mathbf u(s)=\begin{bmatrix}0\\Y_\epsilon(s)\\z_\epsilon(s)\end{bmatrix},
\qquad
Q(s)=R_z(\widehat\psi_\epsilon)\,R_y(\widehat\theta_\epsilon)\,R_x(\phi_\epsilon(s)),
```

```math
\widehat\psi_\epsilon=\arctan Y_\epsilon'(s),
\qquad
\widehat\theta_\epsilon=-\arctan z_\epsilon'(s).
```

Because $`z_T`$ points downward, positive $`dz/ds`$ means that the rail descends with station and therefore gives a negative rotation about $`+y_T`$. The two slope angles are taken directly from the spatial slopes and are independent of the travel speed.

The nominal position of the rail-profile origin in the cross-section of $`T(s)`$ is $`(0,y_r,z_r)`$, and the nominal rail cant is $`\phi_r`$ about the longitudinal axis. The irregularity first places the section, and rail cant then turns the profile about its own datum:

```math
\mathbf o_c^{(s)}=\mathbf u(s)+Q(s)\begin{bmatrix}0\\y_r\\z_r\end{bmatrix},
\qquad
R_{T(s)T_\ell}=Q(s)\,R_x(\phi_r).
```

The nominal datum turns together with $`Q`$: roll irregularity raises and lowers the profile origins of the two rails about the track centerline, and the alignment and vertical slopes deflect them together with the section. Gauge irregularity both translates the section and rotates it. Its value gives that side's rail the lateral shift $`-\varsigma g_\epsilon/2`$, so that a narrowing moves each of the two rails toward the track center by $`g_\epsilon/2`$; its rate of change along the station enters the alignment angle $`\widehat\psi_\epsilon`$ through $`Y_\epsilon'`$, with opposite signs on the two sides. With zero lateral irregularity and a gauge that varies along the line, $`\widehat\psi_\epsilon=-\varsigma\arctan(g_\epsilon'/2)`$, and the alignment angles of the two rails are equal in magnitude and opposite in sign. Without an irregularity field, or when the station lies outside the line's defined interval, $`\mathbf u=\mathbf 0`$ and $`Q=I`$.

Let $`C(s)`$ and $`R_{IT(s)}`$ be the origin of the track frame at station $`s`$ and its attitude to the inertial frame. Converting the expressions above to this document's $`T=T(s_c)`$ gives

```math
\Lambda(s)=R_{IT(s_c)}^{\mathsf T}R_{IT(s)},
```

```math
\mathbf o_c=R_{IT(s_c)}^{\mathsf T}\bigl(C(s)-C(s_c)\bigr)+\Lambda(s)\,\mathbf o_c^{(s)},
\qquad
R_{TT_\ell}=\Lambda(s)\,Q(s)\,R_x(\phi_r).
```

$`\Lambda`$ converts between the track frames at the two stations and contains the change of the line's planar heading, grade and superelevation between them.

### 3.4 Wheel-profile frame and axle

The profile attitude given by the profile carrier is resolved relative to $`T`$ in the X-Z-Y sequence (section 3.8); its roll $`\phi_w`$ and yaw $`\psi_w`$ are taken and the third angle is discarded. The attitude of the wheel-profile frame is built from these two angles alone:

```math
R_{TW}=R_x(\phi_w)\,R_z(\psi_w).
```

The geometry of a profile of revolution does not change with rotation about the axle, so the attitude contains no pitch; the spin of a rigid wheelset lies entirely in this discarded angle. The axle lies along the lateral axis of $`W`$:

```math
\mathbf a=R_{TW}\mathbf e_2=
\begin{bmatrix}
-\sin\psi_w
\\ \cos\phi_w\cos\psi_w
\\ \sin\phi_w\cos\psi_w
\end{bmatrix}.
```

The wheel profile datum extends from the carrier origin by $`\sigma`$ along the axle:

```math
\mathbf o_W=\mathbf o_B+\sigma\,\mathbf a.
```

$`\mathbf o_W`$ lies on the axle and is the center of that side's nominal rolling circle. $`\sigma`$ changes sign between sides.

### 3.5 Pose scalars

Express the rolling-circle center and the axle direction in the rail profile frame:

```math
\mathbf c=R_{TT_\ell}^{\mathsf T}\,(\mathbf o_W-\mathbf o_c),
\qquad
\mathbf a'=R_{TT_\ell}^{\mathsf T}\,\mathbf a.
```

Pose roll is the inclination of the axle within the rail cross-section, and pose yaw is the angle by which the axle departs from the cross-section:

```math
\varphi=\mathop{\mathrm{atan2}}(a'_z,\,a'_y),
\qquad
\beta=\mathop{\mathrm{atan2}}\!\left(-a'_x,\ \sqrt{a_y'^2+a_z'^2}\right).
```

$`\mathbf a'`$ is the second column of the relative attitude $`R=R_{TT_\ell}^{\mathsf T}R_{TW}`$. The X-Z-Y resolution of section 3.8 gives the roll from $`R_{32}`$ and $`R_{22}`$ and the yaw from $`-R_{12}`$ and $`\sqrt{R_{11}^2+R_{13}^2}`$; the first row and the second column of $`R`$ are both unit vectors containing $`R_{12}`$, so $`R_{11}^2+R_{13}^2=R_{22}^2+R_{32}^2`$. $`\varphi`$ and $`\beta`$ are therefore the X-Z-Y roll and yaw of this relative attitude.

The two offsets are encoded from the lateral and vertical coordinates of the center by the pose roll:

```math
d_y=\cos\varphi\,c_y+\sin\varphi\,c_z,
\qquad
d_z^{\uparrow}=\sin\varphi\,c_y-\cos\varphi\,c_z-r_0 .
```

Within the cross-section, the unit direction perpendicular to the projection of the axle and pointing downward is $`(-\sin\varphi,\cos\varphi)`$. The point obtained by moving the center down by $`r_0`$ along this direction lies on the nominal rolling circle; this document and the contact-geometry document call it the lowest point of the nominal rolling circle. Its longitudinal coordinate is still $`c_x`$: it lies in the plane through the center that is parallel to the rail cross-section. Only under the profile-coordinate convention, once the station iteration has finished (section 3.7), does this plane coincide to within the tolerance with the cross-section through the origin of the rail profile; the track-station convention gives no such guarantee. When pose yaw and pose roll are both nonzero, the lowest point differs from the point of the rolling circle with the largest vertical coordinate by a second-order small quantity. Its lateral and vertical coordinates are

```math
t_y=c_y-r_0\sin\varphi,
\qquad
t_z=c_z+r_0\cos\varphi .
```

The encoding above is exactly

```math
\begin{bmatrix}d_y\\d_z^{\uparrow}\end{bmatrix}
=
\begin{bmatrix}
\cos\varphi & \sin\varphi
\\ \sin\varphi & -\cos\varphi
\end{bmatrix}
\begin{bmatrix}t_y\\t_z\end{bmatrix}.
```

The encoding matrix has determinant $`-1`$ and squares to the identity, so contact geometry decodes $`(t_y,t_z)`$ with the same expression. $`d_z^{\uparrow}`$ is positive upward: at $`\varphi=0`$ it is the amount by which the lowest point of the rolling circle lies above the rail-profile origin. The longitudinal coordinate $`c_x`$ of the center does not enter the pose scalars; the choice of section station determines its magnitude, as described in section 3.7.

### 3.6 Fixed geometry

The fixed quantities define the geometry of each wheel-rail side and are not state variables. Track gauge $`G`$ is measured between the gauge faces of the two rails, and a gauge face is taken within a specified depth $`d_g`$ below the rail crown. The profile of the right rail is first turned through $`-\phi_c`$ by the laying rail cant; on the turned profile, the part lying no more than $`d_g`$ below the rail crown is taken, and its point nearest the track center fixes the gauge face. The offset of the gauge face from the profile origin is written $`\delta`$; the construction is given in [Profiles and interpolants](PROFILES_AND_INTERPOLANTS.en.md), section 3.6. The left rail is the exact mirror image of the right rail, so that

```math
y_r^{\mathrm R}=\frac{G}{2}+\delta,
\qquad
y_r^{\mathrm L}=-\left(\frac{G}{2}+\delta\right),
\qquad
\phi_r^{\mathrm R}=-\phi_c,
\qquad
\phi_r^{\mathrm L}=+\phi_c.
```

The quantity $`z_r`$ is the nominal vertical offset of the rail-profile origin along $`+z`$: a positive value lowers the rail profile and a negative one raises it. It is not a single constant shared by the whole vehicle; each wheel-rail interface has its own value, zero by default, and it can be calibrated from a given target wheel load; the calibration is described in [Contact force plan kinematics](CONTACT_FORCE_PLAN_KINEMATICS.en.md), Section 8. Within one evaluation it is a constant, and changing it changes the relative wheel-rail pose of that interface at every instant. $`r_0`$ has the same physical meaning as the nominal radius used by contact geometry.

### 3.7 Section station

The rail section of each side is taken at its own station $`s_e`$. The initial value is determined by the shared carrier station, the carrier yaw and the planar track curvature $`\kappa`$. The yaw is first corrected with that side's alignment slope at the carrier station:

```math
\psi_e=\psi_w-\arctan Y_\epsilon'(s_c),
```

and the longitudinal extension of the wheel profile datum along the axle is then converted to a centerline station:

```math
s_e^{(0)}=s_c+
\frac{-\sigma\sin\psi_e}
     {1-\kappa\left(y_B+\sigma\cos\psi_e\right)}.
```

There are two conventions for the longitudinal origin. The track-station convention takes $`s_e=s_e^{(0)}`$ directly. The profile-coordinate convention requires the wheel profile datum and the rail-profile origin to lie in one cross-section, that is, $`c_x=0`$ in section 3.5: the attitude of the section contains the direction, grade and superelevation of the line and the irregularity slopes at that location, so at every change of station the section is placed again and $`c_x`$ recomputed, and the secant iteration

```math
s^{(k+1)}=s^{(k)}+\frac{c_x(s^{(k)})}{\lambda_k},
\qquad
\lambda_{k+1}=\frac{c_x(s^{(k)})-c_x(s^{(k+1)})}{s^{(k+1)}-s^{(k)}},
```

finds the station satisfying $`|c_x|\le10^{-10}\ \mathrm m`$, with the initial scale $`\lambda_0`$ taken as the denominator of the expression above, $`1-\kappa(y_B+\sigma\cos\psi_e)`$. The tolerance is a length, far below the effective resolution of the profile coordinates; no iteration is performed when the initial value already satisfies it. At most 8 corrections are made; if the tolerance is still not met, the trial station is not finite, or a correction leaves the station unchanged, the evaluation terminates with an error that names the interface.

The line-domain classifications of $`s_c`$ and of each trial station are independent: if any station lies outside $`I_T`$, the irregularity there is zero by section 3.2 even when an irregularity spline is itself defined there.

### 3.8 X-Z-Y attitude and rates

For $`R=R_x(\phi)R_z(\psi)R_y(\theta)`$, with matrix-entry indices below counted from one in the mathematical convention, the implementation resolves

```math
\phi=\mathop{\mathrm{atan2}}(R_{32},R_{22}),
```

```math
\psi=\mathop{\mathrm{atan2}}\!\left(-R_{12},
\sqrt{R_{11}^2+R_{13}^2}\right),
\qquad
\theta=\mathop{\mathrm{atan2}}(R_{13},R_{11}).
```

Let $`\boldsymbol\omega`$ be the angular velocity of the moving frame relative to the reference frame, expressed in the reference frame. The forward angular-velocity relation is

```math
\boldsymbol\omega
=\dot\phi\,\mathbf e_x
+\dot\psi\,R_x(\phi)\mathbf e_z
+\dot\theta\,R_x(\phi)R_z(\psi)\mathbf e_y.
```

With $`\tau=\omega_y\cos\phi+\omega_z\sin\phi`$, its inverse is

```math
\dot\psi=-\omega_y\sin\phi+\omega_z\cos\phi,
\qquad
\dot\theta=\frac{\tau}{\cos\psi},
\qquad
\dot\phi=\omega_x+\tau\tan\psi.
```

Pose reduction uses only the roll and yaw of this resolution; the rate map serves the force-assembly layer in forming the carrier's pitch rate.

## 4. Algorithm structure

The reduction of each wheel-rail interface proceeds as follows:

1. Take $`\phi_w,\psi_w`$ from the carrier's profile attitude; take that side's alignment slope at the shared station and compute the initial station $`s_e^{(0)}`$.
2. Form $`R_{TW}`$, the axle $`\mathbf a`$ and the wheel profile datum $`\mathbf o_W`$.
3. Place the rail section at that station to obtain $`\mathbf o_c`$, $`R_{TT_\ell}`$ and the center coordinates $`\mathbf c`$; under the profile-coordinate convention, iterate the station until $`c_x`$ meets the tolerance.
4. `BuildContactPoseScalars` gives the four pose scalars from $`\mathbf c`$, $`\mathbf a'`$ and $`r_0`$.

`BuildContactPoseScalars` itself contains only a constant number of trigonometric operations and one two-dimensional linear transformation. Placing one section requires one track evaluation, one spline evaluation each of the value and the slope of the lateral, vertical and gauge channels, and one spline evaluation of the value of the roll channel. X-Z-Y attitude and rate resolution are constant-time operations.

## 5. Non-smoothness and theoretical applicability

- On a straight line without irregularity and with constant grade and superelevation, $`R_{TT_\ell}=R_x(\phi_r)`$; when $`\cos\psi_w>0`$, $`\varphi=\phi_w-\phi_r`$ and $`\beta=\psi_w`$.
- The range of pose yaw is $`[-\pi/2,\pi/2]`$: an axle and its reverse give opposite $`\beta`$ and values of $`\varphi`$ differing by $`\pi`$, and the model assumes that the axle lies roughly along the lateral direction of the rail. $`\varphi`$ is undefined when the lateral and vertical components of $`\mathbf a'`$ vanish simultaneously.
- Each irregularity channel switches between the zero function and its spline at a boundary of the support intersection $`I_q\cap I_T`$; a nonzero endpoint value or slope makes the position or attitude of the section jump.
- X-Z-Y resolution is singular at $`\cos\psi=0`$, and the inverse rate map contains the same singularity.
- The initial station requires $`1-\kappa(y_B+\sigma\cos\psi_e)\ne0`$; the evaluation terminates with an error when the absolute value of this denominator is below $`10^{-12}`$. As the denominator approaches zero, the local map from transverse offset to centerline station becomes geometrically singular.
- The secant iteration under the profile-coordinate convention assumes that $`c_x`$ is monotonic in station near the initial value; when the line or the irregularity varies sharply near the section, the tolerance may not be reached and the evaluation terminates with an error.
- The rail is a geometric construction carried by the track, with no independent inertia or material-point velocity in this model. Irregularities alter the position and attitude of the rail section but generate no rail-side material velocity.
- The alignment and vertical angles of the section are formed directly from the spatial slopes; standstill, forward travel and reverse travel use the same rail attitude.

## 6. Implementation mapping

| Theoretical object | Main implementation |
|---|---|
| Placement of the rail section at a given station and that side's alignment slope | `PlaceRailSectionAtStation`, `RailAlignmentSlope`, in [wheel_rail_pose.cc](../../../libs/wheel_rail_contact/src/wheel_rail_pose.cc) |
| Four pose scalars | `BuildContactPoseScalars`, in the same file |
| X-Z-Y attitude resolution and rate map | `ResolveRollYawPitch` and `ResolveRollYawPitchRates`, in [roll_yaw_pitch.cc](../../../libs/wheel_rail_contact/src/roll_yaw_pitch.cc) |
| Four-component irregularity field | `TrackIrregularityField`, in [track_irregularity_field.cc](../../../libs/wheel_rail_contact/src/track_irregularity_field.cc); zeroing outside the line interval in [track_irregularity_on_line.h](../../../libs/forces/include/orvd/forces/track_irregularity_on_line.h) |
| Gauge face and left/right rail datums | `ComputeRailGaugeDatum`, in [rail_gauge_datum.cc](../../../libs/wheel_rail_contact/src/rail_gauge_datum.cc) |
| Fixed geometry of each side | `MakePoseConstants`, in [wheel_rail_contact_personality_assembly.cc](../../../libs/configuration/src/wheel_rail_contact_personality_assembly.cc); `WheelRailPoseConstants`, in [wheel_rail_pose.h](../../../libs/wheel_rail_contact/include/orvd/wheel_rail_contact/wheel_rail_pose.h) |
| Formation of the section station, wheel profile datum and pose inputs | `WheelRailContactForcePlan::PrepareInterface`, in [wheel_rail_contact_force_plan.cc](../../../libs/forces/src/wheel_rail_contact_force_plan.cc) |
| Downstream decoding of the four scalars | `ContactGeometrySolver::Solve`, in [contact_geometry.cc](../../../libs/wheel_rail_contact/src/contact_geometry.cc) |
