[中文](CONVENTIONS_AND_NOTATION.md)

# Conventions and notation

This document unifies the frames, signs, station variable, pose, state and wrench notation used by the ORVD theory documents. Code links identify where a theoretical quantity is realized in this library; they are not an API or configuration reference.

## 1. Purpose and scope

Other theory documents follow these conventions and declare only the notation they add. A model that uses a different sign or expressed-in frame states that choice before the corresponding equations. Section 6 collects the Chinese and English terms shared across the documents.

This document covers the theoretical quantities shared by track geometry, wheel-rail contact, multibody dynamics, force elements, system state and time integration. Software architecture, caches, workspaces, exceptions, tests and experimental terminology are outside its scope.

Letters identify frames. A rotation $`R_{AB}`$ transforms components from frame B to frame A; a vector's expressed-in frame is stated by its final subscript, a superscript or the text that first introduces it. Meters, seconds, radians, newtons and pascals follow SI.

## 2. Frames and signs

### 2.1 Track inertial frame I

The inertial frame I is fixed at the start of the line: `+x` points along increasing station there, `+y` points to the right of an observer facing increasing station, and `+z` points downward; the axes form a right-handed frame. Gravity acts along `+z`. The code definition is in [`track_inertial_frame.h`](../../libs/track_geometry/include/orvd/track_geometry/track_inertial_frame.h).

A model without a line takes the same right-handed frame as its world frame: `+z` points downward and gravity acts along `+z`. The road and the contact axes of a tyre are in Section 3 of [Tyre-road contact: the Pacejka similarity model](tyre_road_contact/TYRE_ROAD_CONTACT_PACEJKA_SIMILARITY.en.md).

Let the centerline $`\mathbf C(s)`$ be parameterized by station $`s`$, with heading $`\psi(s)`$ and upward grade $`g(s)`$:

```math
\mathbf C'(s)=
\begin{bmatrix}
\cos\psi(s)
\\ \sin\psi(s)
\\ -g(s)
\end{bmatrix},
\qquad
\lVert\mathbf C'(s)\rVert=\sqrt{1+g(s)^2}
```

The horizontal projection is therefore parameterized by unit arc length; the full three-dimensional derivative is a unit vector only when $`g=0`$.

### 2.2 Roll-free tangent frame and track frame T

The unit axes of the roll-free tangent frame are

```math
\mathbf x_0=\frac{\mathbf C'(s)}{\sqrt{1+g^2}},\qquad
\mathbf y_0=\begin{bmatrix}-\sin\psi&\cos\psi&0\end{bmatrix}^{\mathsf T},\qquad
\mathbf z_0=\mathbf x_0\times\mathbf y_0
```

The track frame T is obtained by rotating the roll-free frame through the superelevation angle $`\phi`$ about its own `+x` axis:

```math
R_{IT}=R_{I0}R_x(\phi),\qquad
\phi=\arcsin\left(\frac{u}{b}\right)
```

Here $`u`$ is signed superelevation and $`b`$ is the superelevation reference base length; the theoretical domain is $`|u|<b`$. Positive superelevation puts the right reference point lower and, because `+z` is downward, is a positive roll. The implementation is in [`track_geometry.cc`](../../libs/track_geometry/src/track_geometry.cc).

Planar curvature satisfies

```math
\frac{d\psi}{ds}=\kappa(s)
```

Positive curvature turns right. Upward grade is positive, hence $`dz/ds=-g`$.

### 2.3 Profile frames and sides

The lateral coordinate of a wheel or rail profile is positive to the right of the track and its vertical coordinate is positive downward. The side sign is $`\varsigma`$: $`+1`$ for the right side and $`-1`$ for the left (`WheelSide`). An authored point list becomes a physical-side list through `ResolveForSide`: both sides are sorted into ascending lateral order, the right side retaining the authored lateral sign and the left side being mirrored laterally first. An authored list may be written in descending order, so the ordering of the right side can change as well. The code location is [`profile_points.h`](../../libs/wheel_rail_contact/include/orvd/wheel_rail_contact/profile_points.h), in `ProfilePoints::ResolveForSide`.

The non-spinning wheel-profile frame W uses `[circumferential x, lateral y, radial-down z]`. Its origin is the profile datum on the axle, that is, the center of that side's nominal rolling circle, and its orientation excludes wheel spin because the geometry of an axisymmetric profile is unchanged by spin.

The rail-cant magnitude used by pose reduction and profile placement is $`\phi_c`$, positive when the rail leans toward the track center, and the signed cant roll of one rail of the pair is

```math
\phi_r=-\varsigma\,\phi_c
```

that is, for $`\phi_c>0`$ the right rail leans toward the track center, which with the lateral axis pointing right and the vertical axis pointing down is a negative roll about the longitudinal axis (`RailGaugeDatum::roll_radians`). The rail gauge datum is constructed once, on the right rail, and the left rail takes its exact mirror image: the gauge-face offsets of the two sides are equal, and the lateral datums and the rolls are negatives of one another. The code location is [`rail_gauge_datum.h`](../../libs/wheel_rail_contact/include/orvd/wheel_rail_contact/rail_gauge_datum.h), in `LayRailProfile` and `ComputeRailGaugeDatum`.

### 2.4 Rail profile frame and profile placement

The rail profile frame $`T_\ell`$ is the rail cross-section's own axis system as placed in space: its $`y`$–$`z`$ plane is the cross-section in which two-dimensional contact geometry compares the wheel and rail profile curves, and its $`x`$ axis is the longitudinal direction of the rail at that location. The pose scalars, the heights and penetration in contact geometry, the rail material reference point and the contact frame all refer to this one frame.

The rail section is taken at that side's own section station $`s_e`$. In the track frame at that station, the irregularity gives the displacement and attitude of the section, the nominal datum turns with it, and rail cant then turns the profile about its own datum:

```math
\mathbf o_c^{(s_e)}=\begin{bmatrix}0\\ y_\epsilon-\varsigma g_\epsilon/2\\ z_\epsilon\end{bmatrix}
+Q\begin{bmatrix}0\\y_r\\z_r\end{bmatrix},
\qquad
R_{T(s_e)T_\ell}=Q\,R_x(\phi_r),
\qquad
Q=R_z(\widehat\psi_\epsilon)\,R_y(\widehat\theta_\epsilon)\,R_x(\phi_\epsilon).
```

Here $`y_r`$ is the lateral datum of the profile origin given by the rail gauge datum, and $`z_r`$ is the nominal rail vertical offset of that wheel-rail interface, positive along $`+z`$. The alignment angle is formed from that side's lateral slope and the vertical irregularity angle from the vertical slope:

```math
\widehat\psi_\epsilon=\arctan\!\left(y_\epsilon'-\varsigma\frac{g_\epsilon'}{2}\right),
\qquad
\widehat\theta_\epsilon=-\arctan z_\epsilon'.
```

The minus sign of $`\widehat\theta_\epsilon`$ makes a rail descending along the station a negative rotation about $`+y`$. The values $`y_\epsilon`$, $`z_\epsilon`$, $`g_\epsilon`$, $`\phi_\epsilon`$ and the slopes $`y_\epsilon'`$, $`z_\epsilon'`$, $`g_\epsilon'`$ are all taken at $`s_e`$. The gauge irregularity both translates that side's section by $`g_\epsilon/2`$ toward the centerline and enters that side's alignment angle through the slope $`g_\epsilon'/2`$; the roll irregularity enters $`Q`$ through the angle $`\phi_\epsilon`$ alone, and its slope does not enter the placement.

The carrier of a wheel-rail interface is its station-reference rigid body, from which the attitude of the non-spinning wheel-profile frame W is taken: for a rigid wheelset the carrier is the wheelset, and for independently rotating wheels it is the axle body. The station at which the carrier origin projects onto the centerline is written $`s_c`$. The track frame T used by the wheel-rail quantities is taken at $`s_c`$, and the origin and attitude at $`s_e`$ are then converted to T through the track frames at the two stations; the resulting placed origin is written $`\mathbf o_c`$ and the placed attitude $`R_{TT_\ell}`$. On a straight line without irregularity and with constant grade and superelevation, $`R_{TT_\ell}=R_x(\phi_r)`$. The complete construction and the determination of the section station are given in [Wheel-rail pose reduction and irregularity inputs](wheel_rail_contact/WHEEL_RAIL_POSE_REDUCTION.en.md).

### 2.5 Planar curvature, grade and superelevation

Curvature $`\kappa`$, grade $`g`$ and superelevation $`u`$ all use planar projected station $`s`$ as their independent variable. Analytic alignment segments, seams and continuation outside the definition interval must retain this one station definition; $`s`$ must not be replaced by three-dimensional arc length $`\ell`$.

ORVD's Hermite cubic blend uses the normalized polynomial

```math
H(\xi)=3\xi^2-2\xi^3,\qquad 0\le\xi\le1
```

Applied to a curvature transition, it gives a Bloss-type curvature law; it is not a clothoid, whose curvature is linear in station.

### 2.6 Wheel-rail pose scalars

`ContactPoseScalars` describes the intrinsic pose of the wheel profile relative to the rail profile through four scalars: roll $`\varphi`$, angle of attack $`\beta`$, lateral offset $`d_y`$ and vertical raise $`d_z^{\uparrow}`$. Vertical raise is positive upward, the only displacement sign here that runs opposite to the project's downward-positive `+z` convention. The code definition is in [`wheel_rail_pose.h`](../../libs/wheel_rail_contact/include/orvd/wheel_rail_contact/wheel_rail_pose.h), in `ContactPoseScalars`.

These quantities are measured between the wheel profile datum and the rail profile frame. They are neither the translation between two rigid-body origins nor a complete relative attitude. With the axle direction and the wheel profile datum expressed in the rail profile frame $`T_\ell`$, the roll $`\varphi`$ is the inclination, relative to the lateral axis of the section, of the projection of the axle onto the rail cross-section, and the angle of attack $`\beta`$ is the angle by which the axle departs from that cross-section. The two equal the roll and yaw that the X-Z-Y resolution of Section 4.4 gives for the attitude $`R_{T_\ell W}=R_{TT_\ell}^{\mathsf T}R_{TW}`$; the pitch of that resolution is a rotation about the axle and does not enter the pose scalars. The reference is the rail profile frame and not the track frame T, so the two are in general not the roll and yaw of the wheel-profile frame relative to T.

Laying off the nominal rolling radius $`r_0`$ from the wheel profile datum, along the direction that lies in the rail cross-section, is perpendicular to the projection of the axle and points downward, gives a point on the nominal rolling circle, called the lowest point of the nominal rolling circle. Its lateral and vertical coordinates are encoded as the two offsets $`d_y`$ and $`d_z^{\uparrow}`$ through one self-inverse reflection involving the roll $`\varphi`$; only at $`\varphi=0`$ does $`d_y`$ equal the lateral coordinate of that point and $`d_z^{\uparrow}`$ its negated vertical coordinate. The encoding is given in [Wheel-rail pose reduction and irregularity inputs](wheel_rail_contact/WHEEL_RAIL_POSE_REDUCTION.en.md).

### 2.7 Heights and penetration in contact geometry

Contact geometry writes the wheel and rail heights in one cross-sectional coordinate system, that of the rail profile frame $`T_\ell`$. With $`z_r(Y)`$ the rail cross-sectional height and $`H(Y)`$ the single-valued envelope of the wheel surface projected onto that cross-section, the vertical overlap function is

```math
g(Y)=H(Y)-z_r(Y)
```

$`g>0`$ denotes geometric interpenetration of the undeformed surfaces and is also the criterion for contact: each maximal connected interval on which $`g>0`$ is one contact patch, as given in [Contact geometry](wheel_rail_contact/CONTACT_GEOMETRY.en.md). The $`H(Y)`$ here is that projected envelope and is not the same function as the Hermite blending polynomial $`H(\xi)`$ of Section 2.5; likewise $`g(Y)`$ takes the cross-sectional lateral coordinate as its argument and is not the grade $`g(s)`$ of Section 2.1, which takes station; and the $`z_r(Y)`$ here is the rail-surface height function and is not the same quantity as the nominal rail vertical offset $`z_r`$ of Section 2.4.

Vertical penetration $`\delta_v`$ (`vertical_penetration_meters`) is the deepest overlap along the vertical axis of the rail profile frame $`T_\ell`$; normal penetration $`\delta_n`$ (`normal_penetration_meters`) is the projection of the same depth onto the local rail-surface normal; equivalent penetration $`\delta_{\mathrm{eq}}`$ (`equivalent_penetration_meters`) is the penetration the normal force law actually uses.

Each patch retains three angles. The rail profile slope angle $`\alpha_r`$ at the patch centroid (`rail_profile_slope_angle_radians`) is measured in the rail profile frame, and the contact frame is constructed from it, as given in Section 2.8. The common-normal angle $`\gamma=\alpha_r-\varphi`$ (`common_normal_angle_radians`) is the inclination of the rail-surface normal relative to the wheel-profile axes and is used to convert the centroid to its position on the wheel. The nominal cross-section slope angle $`\alpha=\alpha_r-\varsigma c_r`$ (`rail_slope_angle_radians`) adds to $`\alpha_r`$ the nominal rail-cant magnitude $`c_r`$ carried by contact geometry itself (`ContactGeometryConfiguration::rail_cant_radians`) and is used for reporting only. The three are not interchangeable.

Rolling radii use a lowercase letter: the nominal rolling radius is $`r_0`$ (`nominal_rolling_radius_meters`) and the local rolling radius at the contact is $`r`$ (`rolling_radius_meters`). Rotation matrices use an uppercase $`R`$; the material reference point `R` appears only as a point label or a subscript on its position vector.

### 2.8 Contact frame C

The contact frame C is obtained from the rail profile frame by a rotation about its longitudinal axis through the rail profile slope angle:

```math
R_{TC}=R_{TT_\ell}\,R_x(\alpha_r),
\qquad
R_x(\alpha_r)=
\begin{bmatrix}
1&0&0
\\ 0&\cos\alpha_r&-\sin\alpha_r
\\ 0&\sin\alpha_r&\cos\alpha_r
\end{bmatrix}
```

Its first axis is the longitudinal direction of the rail and its third axis is the contact normal, pointing into the rail. The rail profile frame already contains the rail cant used in laying, $`\phi_r=-\varsigma\phi_c`$, the irregularity and the attitude of the line at the section station, so the contact frame is a three-dimensional attitude. On a straight line without irregularity and with constant grade and superelevation it reduces to a pure roll about the longitudinal axis of the track frame, $`R_x(\phi_r+\alpha_r)`$. The contact-frame angle $`\alpha_C`$ reported for each patch is the inclination of the contact normal $`\mathbf n_T`$ within the cross-section of the track frame:

```math
\alpha_C=\mathop{\mathrm{atan2}}(-n_{T,y},\,n_{T,z}).
```

On such a straight line $`\alpha_C=\phi_r+\alpha_r`$. The normal, the contact forces and the creepages are expressed in C. The laying rail-cant magnitude $`\phi_c`$ enters the rail profile frame and through it the contact frame; the $`c_r`$ carried by contact geometry itself enters only the reported angle $`\alpha`$ of Section 2.7. They are the same kind of geometric angle, each is specified independently, and they must not be treated as numerically identical in a derivation.

Longitudinal and lateral creepages are written $`\xi_x`$ and $`\xi_y`$ (`longitudinal`, `lateral`), and spin creepage is written $`\xi_{sp}`$ (`spin_per_meter`) with unit $`\mathrm{m}^{-1}`$; all three, and the tangential forces, are expressed in C. The code definitions of `ContactFrame` and `Creepages` are in [`contact_creepage.h`](../../libs/wheel_rail_contact/include/orvd/wheel_rail_contact/contact_creepage.h), the construction of $`R_{TC}`$ is implemented in [`contact_creepage.cc`](../../libs/wheel_rail_contact/src/contact_creepage.cc), in `MakeContactFrame`, and the formation of $`\alpha_C`$ is in [`wheel_rail_contact_model.cc`](../../libs/wheel_rail_contact/src/wheel_rail_contact_model.cc).

### 2.9 Track-irregularity frame

Track irregularity is expressed in the track frame by four components that remain functions of station $`s`$: the lateral displacement $`y_\epsilon`$ positive to the right, the vertical displacement $`z_\epsilon`$ positive downward, the gauge narrowing $`g_\epsilon`$ positive when the gauge narrows with each rail moving half of it toward the centreline, and the roll angle $`\phi_\epsilon`$ positive about $`+x`$ when the right rail drops. The subscript $`\epsilon`$ marks irregularity quantities and keeps them apart from the grade $`g`$ of Section 2.1 and the superelevation angle $`\phi`$ of Section 2.2; within its own scope the spectra chapter writes these four quantities as $`y`$, $`z`$, $`g`$ and $`\phi`$. The spectra, generation and placement on the two rails are given in [Track-irregularity spectra and their spatial random realization](track_irregularity_spectra/TRACK_IRREGULARITY_SPECTRA.en.md). The values of the four components and the slopes of the lateral, vertical and gauge components enter only the determination of the rail section station and the placement of the section, as given in Section 2.4; the rail is geometry fixed in space, and the irregularity produces no velocity of a rail material point.

## 3. Station, arc length and rates

Station $`s`$ is arc length of the horizontal projection of the centerline. Three-dimensional arc length $`\ell`$ satisfies

```math
\frac{d\ell}{ds}=\sqrt{1+g^2},\qquad
\dot\ell=\sqrt{1+g^2}\,\dot s
```

Station rate $`\dot s`$ and three-dimensional path rate $`\dot\ell`$ are distinct on a nonzero grade. Both the angular velocity of the carrier relative to the track frame and the translational term of the creepage reference speed use the carrier station rate $`\dot s_c`$. The creepage reference rotation rate $`\Omega`$ is the pitch rate relative to the track frame for a rigid wheelset and the rotation rate about the axle relative to the carrier for an independently rotating wheel. The mappings are in [`wheel_rail_contact_force_plan.cc`](../../libs/forces/src/wheel_rail_contact_force_plan.cc) and [`contact_creepage.cc`](../../libs/wheel_rail_contact/src/contact_creepage.cc).

Let $`\boldsymbol\omega_{IT}`$ be the station derivative of track-frame orientation, expressed in I. It satisfies

```math
\frac{dR_{IT}}{ds}=\mathop{\mathrm{skew}}(\boldsymbol\omega_{IT})R_{IT}
```

Projection of a spatial point onto centerline station follows a locally seeded branch rather than searching the entire line for a global closest point. Its objective and Newton update are given in [Line geometry and track frames](track_geometry/TRACK_GEOMETRY_AND_FRAMES.en.md).

## 4. Pose and kinematic notation

### 4.1 Single-letter frame notation

$`R_{AB}`$ is the rotation of B in A and satisfies

```math
\mathbf v_A=R_{AB}\mathbf v_B,\qquad R_{AC}=R_{AB}R_{BC}
```

$`\mathbf p_{AoBo\_A}`$ is the position from the origin of A to the origin of B, expressed in A. $`\boldsymbol\omega_{AB\_E}`$ is the angular velocity of B relative to A, expressed in E; $`\mathbf v_{ABo\_E}`$ is the velocity of the origin of B relative to A, expressed in E. The wrench notation of Section 5.2 uses an explicit superscript for the expressed-in frame. An established abbreviation such as $`\boldsymbol\omega_{IT}`$ in Section 3 instead states its expressed-in frame when first introduced.

Letter subscripts on a rotation matrix name frames, whereas two numeric subscripts name an entry: $`R_{ij}`$ is the entry in row $`i`$ and column $`j`$, with $`i,j\in\{1,2,3\}`$, so rows and columns are numbered from 1. A column is referred to as $`R\mathbf e_j`$, where $`\mathbf e_j`$ is the $`j`$-th standard basis vector.

### 4.2 Quaternions and free bodies

A free body uses seven generalized positions and six generalized velocities: position is `[quaternion w,x,y,z; origin position]`, and velocity is `[angular velocity; origin translational velocity]`, both expressed in the world frame. Four quaternion components carry three rotational degrees of freedom, so in general $`n_q\ne n_v`$. The range types are in [`multibody_coordinate_ranges.h`](../../libs/multibody_model/include/orvd/multibody_model/multibody_coordinate_ranges.h). The two component orderings above are stated in [`multibody_model.h`](../../libs/multibody_model/include/orvd/multibody_model/multibody_model.h), at `MultibodyModel::GetFreeBodyPositionRange` and `MultibodyModel::GetFreeBodyVelocityRange`.

### 4.3 Ball-RPY joint

Ball-RPY position uses a Z-Y-X composition:

```math
R_{FM}=R_z(\mathrm{yaw})R_y(\mathrm{pitch})R_x(\mathrm{roll})
```

Its three generalized velocities are the physical angular velocity $`\boldsymbol\omega_{FM\_F}`$, not the derivatives of the three Euler angles; a configuration-dependent map relates the two.

### 4.4 X-Z-Y resolution of wheelset attitude

`ResolveRollYawPitch` uses an X-Z-Y sequence. For a rotation matrix $`R`$,

```math
\begin{aligned}
\mathrm{roll}&=\mathop{\mathrm{atan2}}(R_{32},R_{22}),
\\ \mathrm{yaw}&=\mathop{\mathrm{atan2}}\left(-R_{12},\sqrt{R_{11}^2+R_{13}^2}\right),
\\ \mathrm{pitch}&=\mathop{\mathrm{atan2}}(R_{13},R_{11})
\end{aligned}
```

This corresponds to $`R=R_x(\mathrm{roll})R_z(\mathrm{yaw})R_y(\mathrm{pitch})`$ and differs from the Z-Y-X composition of Ball-RPY.

### 4.5 Position-derivative map

Generalized velocities and position derivatives are related by

```math
\dot q=N(q)v
```

For a quaternion free body, the reverse map is a left pseudoinverse onto the quaternion tangent space; a component of $`\dot q`$ parallel to the quaternion does not represent a physical angular velocity.

## 5. State, forces and units

### 5.1 Continuous state `[q; v; z]`

The ORVD continuous state is

```math
x=\begin{bmatrix}q\\v\\z\end{bmatrix},\qquad
\dot x=\begin{bmatrix}N(q)v\\\dot v\\\dot z\end{bmatrix}
```

$`q`$ and $`v`$ are the generalized positions and velocities. The remaining continuous states integrated with the mechanical system are the internal variables, denoted collectively by $`z`$. The corresponding model defines the physical meaning, unit, sign convention and evolution equation of each component.

Time, projection seeds, nominal forces, nominal rail offsets and held inputs are stored separately, and none of them is integrated with the continuous state. A held input is constant between consecutive input events. Nominal forces and nominal rail offsets are defined in section 5 of [Startup state assembly](multibody_dynamics/STARTUP_STATE_ASSEMBLY.en.md). The multipliers of closed-chain constraints follow from the current state and loads and are not state components either, see section 3.1 of [Closed-chain constraints](multibody_dynamics/CLOSED_CHAIN_CONSTRAINTS.en.md).

### 5.2 Wrench reduction point and expressed-in frame

Write a spatial wrench as $`\mathcal W_Q^E=(\boldsymbol\tau_Q^E,\mathbf f^E)`$: force and moment are expressed in E and the moment is taken about Q. Moving the reduction point from Q to O gives

```math
\boldsymbol\tau_O^E=\boldsymbol\tau_Q^E+\mathbf p_{OQ}^E\times\mathbf f^E
```

Changing the expressed-in frame and moving the reduction point are distinct operations.

Wheel-rail interaction is represented by a paired wrench. At a common reduction point and in a common expressed-in frame, the forces and moments of its two halves are exact opposites. In the default contact model, the application point of the contact force and the point used to evaluate relative velocity are one and the same point, the material reference point `R` on the undeformed rail surface; its position vector is written $`\mathbf x_R`$ so that it is not confused with a rotation matrix $`R`$. Other contact theories may return application points of their own; see section 7.2 of [Single-wheel contact-model assembly and paired wrench](wheel_rail_contact/CONTACT_MODEL_ASSEMBLY_AND_WRENCH.en.md).

### 5.3 Inverse-dynamics sign

The required generalized force in this library follows

```math
\tau_{\mathrm{required}}
=M(q)\dot v+C(q,v)v-\tau_{\mathrm{gravity}}-\tau_{\mathrm{damping}}
```

$`\tau_{\mathrm{gravity}}`$ and $`\tau_{\mathrm{damping}}`$ denote applied generalized forces and therefore enter with a minus sign in the force required to realize a prescribed acceleration. The $`\tau`$ of this section is a generalized force and is not the same quantity as the spatial moment $`\boldsymbol\tau`$ of Section 5.2. $`M(q)`$ is the system mass matrix and $`C(q,v)`$ the system-level Coriolis and centrifugal matrix; a force element's scalar stiffness and damping always take the lowercase $`k`$ and $`c`$.

### 5.4 Units

| Quantity | Unit |
|---|---|
| length, station, semi-axis, penetration | m |
| time | s |
| velocity | m/s |
| angle | rad |
| angular velocity | rad/s |
| curvature, spin creepage | 1/m |
| force, moment | N, N·m |
| stress, elastic modulus | Pa |
| mass, rotational inertia | kg, kg·m² |

Grade, superelevation ratio, longitudinal creepage, lateral creepage and Poisson ratio are dimensionless.

The letter $`N`$ has two established uses: in the multibody and numerical chain it is the position-derivative map $`N(q)`$ of Section 4.5, while in the wheel-rail contact chain it is the total normal force $`N`$, whose elastic and damping parts are $`F_e`$ and $`F_d`$ (`NormalContactResult`). State dimension is written $`n_x`$.

## 6. Core Chinese-English terminology

| 中文 | English | Principal code name |
|---|---|---|
| 站位 | track station | `track_station_meters` |
| 站位速率 | station rate | `station_rate_meters_per_second` |
| 三维弧长 | three-dimensional arc length | — |
| 三维路径速率 | three-dimensional path rate | — |
| 航向 | heading | `heading_radians` |
| 平面曲率 | planar curvature | `curvature_radians_per_meter` |
| 纵坡 | grade | `centerline_upward_grade` |
| 超高 | superelevation | `superelevation_meters` |
| 无侧滚切向系 | roll-free tangent frame | — |
| 轨型系 | track frame | `TrackFramePose` |
| 型面 | profile | `ProfilePoints` |
| 轨距基准 | rail gauge datum | `RailGaugeDatum` |
| 轨底坡 | rail cant | `rail_cant_radians` |
| 钢轨型面系 | rail profile frame | `RailProfileFrame` |
| 名义钢轨偏移 | nominal rail offset | `nominal_rail_offsets_meters` |
| 方向不平顺角 | alignment angle | — |
| 高低不平顺角 | vertical irregularity angle | — |
| 冲角 | angle of attack | `ContactPoseScalars::yaw_radians` |
| 接触斑 | contact patch | `ContactPatch` |
| 竖向穿透 | vertical penetration | `vertical_penetration_meters` |
| 法向穿透 | normal penetration | `normal_penetration_meters` |
| 等效穿透 | equivalent penetration | `equivalent_penetration_meters` |
| 公法线角 | common-normal angle | `common_normal_angle_radians` |
| 轨面自身坡角 | rail profile slope angle | `rail_profile_slope_angle_radians` |
| 接触坐标系角 | contact-frame angle | `contact_frame_angle_radians` |
| 接触坐标系 | contact frame | `ContactFrame` |
| 蠕滑参考转速 | creepage reference rotation rate | `creep_reference_rotation_rate_radians_per_second` |
| 纵向蠕滑率 | longitudinal creepage | `longitudinal` |
| 横向蠕滑率 | lateral creepage | `lateral` |
| 自旋蠕滑率 | spin creepage | `spin_per_meter` |
| 蠕滑系数 | creepage coefficients | `KalkerCoefficients` |
| 法向力 | normal force | `NormalContactResult` |
| 切向力 | tangential force | `TangentialContactResult` |
| 扳手 | wrench | `SpatialWrench` |
| 广义位置 | generalized position | `q` |
| 广义速度 | generalized velocity | `v` |
| 内变量 | internal variable | `z` |
| 轮胎—路面接触 | tyre-road contact | `TyreRoadContactForcePlan` |
| 松弛长度 | relaxation length | `relaxation_length_meters` |
| 质量矩阵 | mass matrix | `CalcGeneralizedMassMatrix` |
| 逆动力学 | inverse dynamics | `CalcRequiredGeneralizedForces` |
| 前向动力学 | forward dynamics | `CalcGeneralizedVelocityDerivatives` |
| 铰反力 | joint reaction | `JointReaction` |
| 闭链约束 | closed-chain constraint | `MultibodyConstraints` |
| 约束 Jacobian | constraint Jacobian | `ConstraintWorkspace::velocity_jacobian` |
| 乘子 | multiplier | `ConstraintWorkspace::multipliers` |
| 闭合位置 | closed position | `ClosePositions` |
| 相容速度 | compatible velocity | `CloseVelocities` |
| 冗余 | redundancy | `ExamineIndependence` |
| 奇异位置 | singular position | `DescribeSingularPosition` |
| 名义力 | nominal force | `SystemInstance::SetNominalForce` |
| 预载 | preload | `SolvePreload` |
| 数值 Jacobian | numerical Jacobian | `DenseFiniteDifferenceJacobianProvider` |
| 时间积分器 | time integrator | `ContinuousStateAdvancer` |
