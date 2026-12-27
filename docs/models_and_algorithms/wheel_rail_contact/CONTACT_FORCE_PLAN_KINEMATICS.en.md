[中文](CONTACT_FORCE_PLAN_KINEMATICS.md)

# Contact force plan kinematics

This chapter closes the wheel-rail contact chain and sits between the components and the complete right-hand side. The published chapters on line geometry, irregularity spectra, wheel-rail contact and force elements are the components; [Multibody equations of motion](../multibody_dynamics/MULTIBODY_EQUATIONS_OF_MOTION.en.md) combines the body wrenches those components produce with the multibody layer's own gravity and joint damping into the complete right-hand side $`[N(q)v;\dot v;\dot z]`$, [Startup state assembly](../multibody_dynamics/STARTUP_STATE_ASSEMBLY.en.md) constructs the initial value $`y_0`$, this chapter explains how the multibody state becomes the contact input of every wheel-rail interface and how the contact result becomes one equivalent wrench acting on the wheel body, and Section 2.3 of [Time-integration methods](../numerical_methods/TIME_INTEGRATION_METHODS.en.md) explains how the time integration differences the complete right-hand side. No contact mechanics is written here: the placement of the rail section and the pose scalars, contact geometry, normal force, creepages and tangential force belong to [Wheel-rail pose reduction and irregularity inputs](WHEEL_RAIL_POSE_REDUCTION.en.md), [Single-wheel contact-model assembly and paired wrench](CONTACT_MODEL_ASSEMBLY_AND_WRENCH.en.md) and the chapters upstream of them; this chapter only forms their inputs and consumes their outputs. The projection of the carrier station, the pose and rates in the track frame, the spin-free geometric attitude, the rigid motion of the profile, the determination of the rail section station, the combination of the per-patch wrenches and the calibration of the nominal rail offset are all defined here. The implementation is `WheelRailContactForcePlan` in [`wheel_rail_contact_force_plan.h`](../../../libs/forces/include/orvd/forces/wheel_rail_contact_force_plan.h) and [`wheel_rail_contact_force_plan.cc`](../../../libs/forces/src/wheel_rail_contact_force_plan.cc).

## 1. Scope and notation

### 1.1 The object

The object of this chapter is the contact force plan: a force source bound to a finalized multibody model and immutable after construction. At every right-hand-side evaluation it turns the multibody state $`(q,v)`$ into the contact input of each wheel-rail interface and writes the contact result as one equivalent wrench acting on that interface's wheel body. It contains no contact mechanics of its own and holds no state that evolves in time; what it holds is the line geometry, an optional irregularity field, one contact solver and the fixed geometry of each side, and the definitions of the carriers and interfaces. The contact solver is what the single-wheel chapter calls a contact theory, and Section 7 of that chapter lists the quantities it receives and returns; this chapter is the same for any solver.

Carriers come in two kinds. A rigid wheelset: the wheel body is the carrier, and the spin is contained in that body's attitude and angular velocity. An axle body with independently rotating wheels: the carrier is the non-spinning axle body, and each wheel is a separate rigid body attached to it by one revolute joint; the wheel's origin velocity and absolute angular velocity are taken from the wheel body itself, while the non-spinning profile attitude and the station history are still taken from the carrier. Both kinds follow one mathematical path and part only at the interface kinematics of Section 5.

The chapter answers five questions: how the station of a carrier on the line is determined and continued in time; how the carrier's pose and velocity are taken into the track frame and freed of spin; how the profile rigid motion and the rail-section placement of each interface are formed; how the wrenches of the contact patches combine into one body wrench; and how the nominal rail offset of each interface is calibrated from the target wheel load. Sections 2 to 8 answer them in order, Section 9 gives the order of computation and Section 10 lists the conditions of applicability.

### 1.2 Notation

| Symbol | Meaning | Source |
|---|---|---|
| $`I`$, $`T`$, $`T(s)`$ | Track inertial frame; track frame at the carrier station $`s_c`$; track frame at an arbitrary station $`s`$ | Conventions §2.1–2.2 |
| $`B`$, $`W`$ | Body frame of the carrier; non-spinning wheel-profile frame | Conventions §2.3; §2.1 here |
| $`R_{BW}`$ | Fixed attitude of the wheel-profile axes in the body frame; converts $`W`$-frame components to $`B`$-frame components | New here |
| $`\mathbf p_{Bo}`$, $`R_{IB}`$, $`\mathbf v_{IBo\_I}`$, $`\boldsymbol\omega_{IB\_I}`$ | Position of the carrier's body origin in $`I`$, carrier attitude, body-origin velocity and angular velocity | Conventions §4.1 |
| $`s_c`$, $`s_e`$ | Shared station of the carrier; rail section station of one side | Pose-reduction chapter §2 |
| $`\mathbf C(s)`$, $`\mathbf C'(s)`$, $`R_{IT}(s)`$, $`\boldsymbol\omega_{IT}(s)`$ | Centerline position, its station derivative, track-frame attitude, track-frame rotation rate per metre, the last two expressed in $`I`$ | Conventions §2.1, §3 |
| $`\mathbf c'`$, $`\boldsymbol\omega_T`$ | $`\mathbf C'(s_c)`$ and $`\boldsymbol\omega_{IT}(s_c)`$ expressed in $`T`$ | New here |
| $`\mathbf r_B`$, $`\mathbf v_B`$, $`\boldsymbol\omega_B`$ | Position, inertial velocity and inertial angular velocity of the carrier's body origin, all expressed in $`T`$ | New here |
| $`y_B`$ | Lateral component of $`\mathbf r_B`$; the pose-reduction chapter writes $`\mathbf r_B`$ as $`\mathbf o_B`$ | Pose-reduction chapter §2 |
| $`\phi_w`$, $`\psi_w`$, $`\chi`$ | X-Z-Y roll, yaw and pitch of $`R_{TW}`$ | Pose-reduction chapter §2, §3.8 |
| $`\bar R_{TW}`$ | Spin-free geometric attitude $`R_x(\phi_w)R_z(\psi_w)`$ | New here |
| $`\mathbf a`$ | Axle direction $`\bar R_{TW}\mathbf e_2`$, expressed in $`T`$ | Pose-reduction chapter §3.4 |
| $`\dot s_c`$ | Signed station rate of the carrier | Conventions §3 |
| $`\boldsymbol\omega_{TB\_T}`$ | Angular velocity of the carrier relative to the track frame, expressed in $`T`$ | Conventions §4.1 |
| $`\dot\chi`$ | X-Z-Y pitch rate of the carrier | New here |
| $`\kappa`$ | Planar curvature at station $`s_c`$ | Conventions §2.2 |
| $`\mathbf o_{\mathrm{wheel}}`$, $`\mathbf v_{\mathrm{wheel}}`$, $`\boldsymbol\omega_{\mathrm{wheel}}`$ | Position, inertial velocity and inertial angular velocity of the wheel-body origin in $`T`$ | New here |
| $`\dot q_j`$, $`\mathbf u`$ | Generalized velocity of the independent-wheel revolute joint and its positive unit axis | New here |
| $`\Omega`$ | Creepage reference rotation rate supplied to the contact model | Creepage chapter §1 |
| $`\sigma`$ | Signed wheel-profile lateral datum along the axle | Pose-reduction chapter §2 |
| $`\mathbf o_W`$, $`\mathbf v_o`$ | Position and velocity of the wheel-profile datum | Pose-reduction chapter §3.4; single-wheel chapter §3 |
| $`Y_\epsilon'`$ | Alignment slope of the rail of this side | Pose-reduction chapter §3.2 |
| $`I_T`$ | Defined interval of the line | Pose-reduction chapter §3.2 |
| $`\psi_e`$ | Yaw corrected by the alignment slope at $`s_c`$ | Pose-reduction chapter §3.7 |
| $`y_r`$, $`\phi_r`$ | Nominal lateral datum and rail-cant roll of the rail-profile origin | Pose-reduction chapter §3.6 |
| $`z_{r,i}`$ | Nominal rail vertical offset of interface $`i`$ | Pose-reduction chapter §3.6; §8 here |
| $`\mathbf o_c`$, $`R_{TT_\ell}`$ | Origin and attitude of the rail profile frame | Pose-reduction chapter §3.3 |
| $`\mathbf c`$ | Coordinates of the wheel profile datum in the rail profile frame | Pose-reduction chapter §3.5 |
| $`\varphi`$, $`\beta`$, $`d_y`$, $`d_z^{\uparrow}`$ | The four pose scalars | Conventions §2.6 |
| $`\mathbf x_k`$, $`\mathbf f_{T,k}`$, $`\mathbf m_k`$ | Application point of patch $`k`$, and the rail-on-wheel force and the moment about that point, expressed in $`T`$ | Single-wheel chapter §3, §4, §7.2 |
| $`F_i^{\uparrow}`$, $`F_i^\ast`$ | Vertical support force and target wheel load of interface $`i`$ | §8 here |
| $`\mathcal W_Q^E=(\boldsymbol\tau_Q^E,\mathbf f^E)`$ | Wrench reduced about $`Q`$ and expressed in $`E`$ | Conventions §5.2 |

### 1.3 Relation to the notation of the other chapters

Frames, signs and rotation notation follow [Conventions and notation](../CONVENTIONS_AND_NOTATION.en.md). $`T`$ is the track frame at $`s_c`$, as in the pose-reduction chapter; the two interfaces of one carrier share this one $`T`$. The subscript $`w`$ of $`\phi_w`$ and $`\psi_w`$ is inherited from the pose-reduction chapter, where it denotes the carrier of the non-spinning wheel profile, that is, the carrier of this chapter; quantities of the wheel body always carry the subscript $`\mathrm{wheel}`$. The pitch angle is written $`\chi`$; it is the third X-Z-Y angle, written generically as $`\theta`$ in Section 3.8 of the pose-reduction chapter, renamed so that it cannot be confused with the slope angle $`\widehat\theta_\epsilon`$ of the vertical irregularity. $`R_{TW}`$ and $`\bar R_{TW}`$ are deliberately distinguished: the former is computed directly from the multibody state and contains the spin for a rigid wheelset; the latter keeps only roll and yaw and is the wheel-profile attitude without wheel spin used in Section 3.4 of the pose-reduction chapter and Section 3 of the single-wheel chapter. The source calls the non-spinning wheel-profile frame the profile frame; this chapter writes it as $`W`$. $`\Omega`$ denotes the reference rotation rate defined in the creepage chapter, negative in forward rolling. The $`\boldsymbol\omega_T`$ of this chapter is the track frame's rotation rate per metre expressed in $`T`$, in radians per metre; the creepage chapter uses the same letter for the relative angular velocity at the contact, and the two never appear in one chapter. $`\dot q_j`$ is the generalized velocity of one revolute joint and belongs to the $`v`$ block of the continuous state of Section 5.1 of the conventions. Section 2.1 of [Multibody equations of motion](../multibody_dynamics/MULTIBODY_EQUATIONS_OF_MOTION.en.md) writes the axis of a revolute joint as $`\mathbf a`$; this chapter keeps $`\mathbf a`$ for the axle direction of Section 3.4 of the pose-reduction chapter and writes the positive axis of the revolute joint as $`\mathbf u`$.

## 2. Carriers and wheels

### 2.1 The carrier

A carrier is a station-reference rigid body. A carrier definition consists of three things: a rigid body, whose body frame is $`B`$; an initial projection station; and a constant rotation $`R_{BW}`$. $`R_{BW}`$ is the fixed attitude of the axes of the non-spinning wheel-profile frame $`W`$ in the body frame $`B`$; by the convention of Section 4.1 of the conventions it converts $`W`$-frame components to $`B`$-frame components. The axes of $`W`$ follow Section 2.3 of the conventions, $`y`$ along the axle and $`z`$ radially downward. It is a constant orthogonal matrix that only realigns coordinate axes; when the body frame already follows the axis convention of $`W`$ it is the identity. It does not contain, and cannot contain, the spin phase of the wheel: the spin is carried in time by the multibody state, a constant matrix cannot remove it, and the removal of spin happens in Section 4.2.

The attitude of the wheel-profile frame in the track frame is composed from the carrier attitude and the constant rotation:

```math
R_{TW}=R_{TB}R_{BW},\qquad R_{TB}=R_{IT}^{\mathsf T}R_{IB}.
```

For a rigid wheelset $`R_{TB}`$ turns with the wheel, so $`R_{TW}`$ contains the spin; for an axle body $`R_{TB}`$ is the attitude of a non-spinning body and $`R_{TW}`$ contains only its roll, yaw and small pitch.

### 2.2 The interface

An interface consists of four items: a carrier, a wheel body, one of the two sides, and an optional revolute joint. The interface of a rigid wheelset carries no revolute joint and its wheel body is the carrier body; an interface with an independently rotating wheel must name the revolute joint that connects the carrier body frame directly to the wheel body frame, and that joint owns exactly one generalized position and one generalized velocity, see Section 2.1 of [Multibody equations of motion](../multibody_dynamics/MULTIBODY_EQUATIONS_OF_MOTION.en.md). A carrier may carry one interface on each of its two sides, and the two sides share all the carrier quantities of Sections 3 and 4.

Each side has one set of nominal geometry: the lateral datum $`y_r`$ of the rail-profile origin, the signed rail cant $`\phi_r`$, the wheel-profile lateral datum $`\sigma`$ and the nominal rolling radius $`r_0`$; the contact solver and the longitudinal-origin convention of the rail profile are shared by both sides. These quantities are fixed once at construction of the plan. Each interface has in addition a nominal rail vertical offset $`z_{r,i}`$: it does not belong to the plan and is supplied at every evaluation together with the projection seeds, see Section 8. These geometric quantities are not integration states. Every interface writes exactly one body wrench per evaluation, so the number of body wrenches the plan writes equals the number of interfaces.

## 3. Projection of the carrier station

### 3.1 The projection problem

Every evaluation first projects the body origin of each carrier onto the line. The spatial point is the body-origin position $`\mathbf p_{Bo}`$ obtained from the multibody layer's world-frame query; this chapter identifies the multibody layer's world frame with the track inertial frame $`I`$. The projection is the local-branch problem of Section 3.6 of [Line geometry and track frames](../track_geometry/TRACK_GEOMETRY_AND_FRAMES.en.md): with the objective

```math
f(s)=\tfrac12\left\lVert\mathbf p_{Bo}-\mathbf C(s)\right\rVert^2
```

it starts from a seed that identifies the current branch, makes at most two Newton corrections as in Section 4.4 of that chapter, and accepts a station that satisfies the scaled stationary-point condition with $`f''(s)>0`$. The resulting station is written $`s_c`$ and called the shared station of the carrier: both interfaces of the carrier take it as the station of $`T`$. What is projected is the body origin, not the wheel-profile datum of either side; the rail section station $`s_e`$ of each side is determined starting from $`s_c`$ in Section 6.2.

The stationary-point condition $`f'(s_c)=-(\mathbf p_{Bo}-\mathbf C(s_c))\cdot\mathbf C'(s_c)=0`$ together with $`\mathbf C'=\sqrt{1+g^2}\,\mathbf x_0`$ of Section 2.2 of the conventions ($`g`$ is the upward grade there; the superelevation roll is about $`\mathbf x_0`$, so the $`x`$ axis $`\mathbf x_T`$ of $`T`$ is $`\mathbf x_0`$) shows that, at an exact projection, the longitudinal coordinate of the body origin in $`T`$ is zero, $`\mathbf e_1^{\mathsf T}\mathbf r_B=0`$. The station rate of Section 4.3 uses this.

### 3.2 The projection seed and its advance

The seed is taken from the accepted-step history and is not part of the continuous state. The initial seed of each carrier is the initial projection station of its definition; the system's runtime context holds one seed per carrier. A right-hand-side evaluation only reads the seed array: it projects from the seed, obtains $`s_c`$ and passes it downstream, but does not write $`s_c`$ back into the seed. After every accepted internal step has installed its endpoint state, a projection-only evaluation reprojects all carriers starting from the current seeds and replaces the seeds as a whole by the resulting stations; every trial context copies this accepted set of seeds. When Section 5.1 of the conventions excludes numerical projection seeds from $`[q;v;z]`$, it means exactly these quantities.

The initial projection station is the station $`s_B`$ of the carrier's station-reference body. That body states its initial state in track coordinates, and by Section 3.8 of the line-geometry chapter $`s_B`$ is a stationary point of the projection objective of its origin and, when $`f''(s_B)>0`$, the projected station at the instant of startup, so that seed and projection agree there. In a system with closed-chain constraints the assembly may move this body (see Section 4.5 of [Startup state assembly](../multibody_dynamics/STARTUP_STATE_ASSEMBLY.en.md)); the seed still takes the given $`s_B`$, and the projected station at startup is found anew from it for the body origin after closure; the difference between the two depends mainly on the component of the closing displacement along the track. The given initial velocity must move the body toward increasing station, $`\mathbf e_1^{\mathsf T}\mathbf v_B>0`$.

The mathematical consequence of this arrangement is that within one internal step the seeds are fixed, so the right-hand side is a function of $`(t,y)`$ independent of the order of the trials within the step; across steps the seeds move forward with the accepted endpoints, which continues the local branch while the line-geometry layer itself keeps no time history.

## 4. Carrier attitude and rates

### 4.1 Into the track frame

At $`s_c`$ the pose of the track frame and its station derivative are evaluated at once: the centerline position $`\mathbf C(s_c)`$, the attitude $`R_{IT}`$, the centerline derivative $`\mathbf C'(s_c)`$ and the rotation rate per metre $`\boldsymbol\omega_{IT}(s_c)`$, see Sections 3.4 and 4.3 of the line-geometry chapter. Below, $`R_{IT}`$ without an argument always means $`R_{IT}(s_c)`$. The carrier's position, velocity and angular velocity are taken into $`T`$:

```math
\mathbf r_B=R_{IT}^{\mathsf T}\left(\mathbf p_{Bo}-\mathbf C(s_c)\right),\qquad
\mathbf v_B=R_{IT}^{\mathsf T}\mathbf v_{IBo\_I},\qquad
\boldsymbol\omega_B=R_{IT}^{\mathsf T}\boldsymbol\omega_{IB\_I}.
```

$`\mathbf v_{IBo\_I}`$ and $`\boldsymbol\omega_{IB\_I}`$ form the spatial velocity of the body frame relative to the world frame as the multibody layer returns it, with the translational part taken at the body origin, see Section 4.2 of [Multibody equations of motion](../multibody_dynamics/MULTIBODY_EQUATIONS_OF_MOTION.en.md). The three formulas only change basis: $`\mathbf v_B`$ and $`\boldsymbol\omega_B`$ remain an inertial velocity and an inertial angular velocity, not velocities relative to the track frame, and no transport term for the track frame's own motion is subtracted. This agrees with the stationary-rail assumption of Section 2 of the single-wheel chapter: the rail is fixed in $`I`$, the relative velocity at the contact is the inertial velocity of the wheel material, and what is fed to the contact model must therefore be an inertial velocity. The line quantities are taken into $`T`$ in the same way:

```math
\mathbf c'=R_{IT}^{\mathsf T}\mathbf C'(s_c),\qquad
\boldsymbol\omega_T=R_{IT}^{\mathsf T}\boldsymbol\omega_{IT}(s_c).
```

Because $`\mathbf C'`$ lies along the $`x`$ axis of $`T`$, in exact arithmetic $`\mathbf c'=(\sqrt{1+g^2},0,0)^{\mathsf T}`$; the implementation forms it by the rotation above and does not substitute this closed form.

### 4.2 The spin-free geometric attitude

The X-Z-Y resolution of Section 4.4 of the conventions is applied to $`R_{TW}=R_{IT}^{\mathsf T}R_{IB}R_{BW}`$, giving

```math
R_{TW}=R_x(\phi_w)\,R_z(\psi_w)\,R_y(\chi),\qquad \psi_w\in\left[-\tfrac{\pi}{2},\tfrac{\pi}{2}\right],
```

with the explicit expressions of the three angles in Section 3.8 of the pose-reduction chapter. Roll and yaw are kept, the pitch $`\chi`$ is discarded, and the geometric attitude is rebuilt from the first two angles:

```math
\bar R_{TW}=R_x(\phi_w)\,R_z(\psi_w),\qquad R_{TW}=\bar R_{TW}\,R_y(\chi).
```

It is this step, and not the constant rotation $`R_{BW}`$, that removes the spin. For a rigid wheelset $`R_{BW}`$ is constant while the wheel turns, so the whole spin of $`R_{TW}`$ lands in $`\chi`$ and only discarding $`\chi`$ removes it; for an axle body $`\chi`$ is the small pitch of a non-spinning body and is discarded as well. The profile attitude handed to contact geometry therefore contains no rotation about the axle for either kind of carrier, which the axisymmetry of the profile permits: turning an axisymmetric profile about its axle does not change its geometric placement, see Section 3 of the single-wheel chapter.

$`\bar R_{TW}`$ has a characterization that does not depend on the resolution steps. Since $`R_y(\chi)\mathbf e_2=\mathbf e_2`$, the axle direction

```math
\mathbf a=R_{TW}\mathbf e_2=\bar R_{TW}\mathbf e_2=
\begin{bmatrix}-\sin\psi_w\\ \cos\phi_w\cos\psi_w\\ \sin\phi_w\cos\psi_w\end{bmatrix}
```

is independent of $`\chi`$ and is exactly the $`\mathbf a`$ of Section 3.4 of the pose-reduction chapter. For $`\cos\psi_w>0`$, $`\bar R_{TW}`$ is the unique rotation of the form $`R_x(\cdot)R_z(\cdot)`$, with yaw confined to the closed quarter turn, that takes $`\mathbf e_2`$ to $`\mathbf a`$: the spin-free geometric attitude is determined by the axle direction alone, whatever phase the body frame has turned to about the axle.

### 4.3 Carrier station rate

The body-origin position decomposes as $`\mathbf p_{Bo}=\mathbf C(s_c)+R_{IT}(s_c)\,\mathbf r_B`$, and the projection keeps $`\mathbf e_1^{\mathsf T}\mathbf r_B`$ at zero. By Section 3.7 of the line-geometry chapter the longitudinal component of the body origin's inertial velocity equals the $`D`$ of that section times the station rate, hence

```math
\dot s_c=\frac{\mathbf e_1^{\mathsf T}\mathbf v_B}{\mathbf e_1^{\mathsf T}\left(\mathbf c'+\boldsymbol\omega_T\times\mathbf r_B\right)}.
```

The numerator is the component of the body origin's inertial velocity along the longitudinal axis of the track frame; the denominator is $`D`$ at $`\boldsymbol\rho=\mathbf r_B`$, which reduces to the familiar $`1-\kappa y_B`$ on a planar curve with zero superelevation, equals $`f''(s_c)/\lVert\mathbf C'(s_c)\rVert`$ and, at an exact projection, has the sign of the regularity condition $`f''>0`$ of the projection. $`\dot s_c`$ is signed, and its sign is the direction of travel.

Grade affects the station rate through $`\mathbf c'`$ in the denominator. The station rate $`\dot s_c`$ enters the angular velocity of the track frame and directly supplies the translational term of the reference speed in Section 3.1 of the creepage chapter.

### 4.4 Relative angular velocity and pitch rate

The track frame $`T`$ moves with $`s_c(t)`$; its angular velocity in $`I`$ is $`\boldsymbol\omega_{IT}\dot s_c`$. The angular velocity of the carrier relative to the track frame, in $`T`$, is

```math
\boldsymbol\omega_{TB\_T}=\boldsymbol\omega_B-\boldsymbol\omega_T\,\dot s_c.
```

Since $`R_{BW}`$ is constant, this is also the angular velocity of $`W`$ relative to $`T`$. It is fed, together with the resolved $`(\phi_w,\psi_w)`$, into the inverse X-Z-Y rate map of Section 3.8 of the pose-reduction chapter, and of the three angle rates only the pitch rate is kept:

```math
\dot\chi=\frac{\omega_y\cos\phi_w+\omega_z\sin\phi_w}{\cos\psi_w},
```

where $`\omega_y`$ and $`\omega_z`$ are components of $`\boldsymbol\omega_{TB\_T}`$. The roll rate and the yaw rate do not enter anything downstream. $`\chi`$ is discarded geometrically but its rate is kept: for a rigid wheelset $`\dot\chi`$ is the rate of the wheel's spin angle, the third X-Z-Y angle, relative to the track frame, and for an axle body it is that body's pitch rate relative to the track frame. Only a rigid wheelset uses this rate directly as the creepage reference rotation rate. Finally the planar curvature at that station, $`\kappa=\kappa(s_c)`$, is taken for Section 6.2.

## 5. Interface kinematics

### 5.1 Rigid wheelset

The wheel body is the carrier, and the wheel quantities are the carrier quantities:

```math
\mathbf o_{\mathrm{wheel}}=\mathbf r_B,\qquad
\mathbf v_{\mathrm{wheel}}=\mathbf v_B,\qquad
\boldsymbol\omega_{\mathrm{wheel}}=\boldsymbol\omega_B,\qquad
\Omega=\dot\chi.
```

The two interfaces of one wheelset share these four quantities and share the profile attitude $`\bar R_{TW}`$ as well.

### 5.2 Axle body with independently rotating wheels

The wheel body is not the carrier. The three basis changes of Section 4.1 are repeated for the wheel body, with the carrier's own $`R_{IT}`$ and $`\mathbf C(s_c)`$, giving the position $`\mathbf o_{\mathrm{wheel}}`$, the inertial velocity $`\mathbf v_{\mathrm{wheel}}`$ and the inertial angular velocity $`\boldsymbol\omega_{\mathrm{wheel}}`$ of the wheel origin in $`T`$. The wheel body's own attitude is not read: its profile attitude is the carrier's $`\bar R_{TW}`$, its station is the carrier's $`s_c`$, and it is not projected separately. The creepage reference rotation rate is

```math
\Omega=-\dot q_j,
```

where $`\dot q_j`$ is the generalized velocity of the revolute joint named by the interface, that is, the one component of $`v`$ that belongs to that joint.

### 5.3 Sign of the reference rotation rate for an independent wheel

The carrier is the parent and the wheel the child of the revolute joint in Section 2.2. Let $`\mathbf u_B`$ denote its positive unit axis expressed in the carrier frame. The connection convention places this axis along negative $`y`$ in the wheel-profile frame, so $`\mathbf u_W=R_{BW}^{\mathsf T}\mathbf u_B=-\mathbf e_2`$. With the axle direction $`\mathbf a=R_{TW}\mathbf e_2`$ from Section 4.2, this gives

```math
\boldsymbol\omega_{\mathrm{wheel}}-\boldsymbol\omega_B
=\dot q_j\,R_{TW}\mathbf u_W=-\dot q_j\,\mathbf a.
```

Joint rotation leaves the axle direction unchanged, so the wheel and carrier share $`\bar R_{TW}`$. The axle direction $`\mathbf a`$ is the third axis of the X-Z-Y resolution. For $`\cos\psi_w\ne0`$ the angular velocity difference above resolves uniquely into zero differences in roll and yaw rates and a pitch-rate difference of $`-\dot q_j`$.

The creepage reference uses the rotation rate of the wheel relative to the carrier about the axle, hence

```math
\Omega=\mathbf a^{\mathsf T}
\left(\boldsymbol\omega_{\mathrm{wheel}}-\boldsymbol\omega_B\right)=-\dot q_j.
```

This relative rate excludes carrier pitch. The material velocity and spin at contact use the full $`\boldsymbol\omega_{\mathrm{wheel}}`$, which retains the angular motion of the carrier.

## 6. Contact input

The quantities below are formed interface by interface, with the fixed geometry of the side the interface belongs to. The contact input consists of three parts: the rigid motion of the wheel profile datum, the placement of the rail profile frame, and the four pose scalars.

### 6.1 Rigid motion of the wheel profile

The wheel profile datum reaches out by $`\sigma`$ from the carrier origin along the spin-free axle direction, and its velocity is obtained by transport from the quantities of the wheel body:

```math
\mathbf o_W=\mathbf r_B+\sigma\,\bar R_{TW}\mathbf e_2=\mathbf r_B+\sigma\,\mathbf a,\qquad
\mathbf v_o=\mathbf v_{\mathrm{wheel}}+\boldsymbol\omega_{\mathrm{wheel}}\times\left(\mathbf o_W-\mathbf o_{\mathrm{wheel}}\right).
```

The position of the datum starts from the carrier origin: the axle and the profile attitude both belong to the carrier, so the datum lies on the carrier's axle; for a rigid wheelset $`\mathbf r_B=\mathbf o_{\mathrm{wheel}}`$. The attitude is $`\bar R_{TW}`$, the angular velocity is $`\boldsymbol\omega_{\mathrm{wheel}}`$. The two scalars supplied with the rigid motion are the station rate $`\dot s_c`$ of Section 4.3 and the creepage reference rotation rate $`\Omega`$ of Section 5. The second formula is the transport of velocity between two points of a rigid body, the same formula as Section 2.2 of [Force-element kinematics and spatial wrenches](../force_elements/FORCE_ELEMENT_KINEMATICS_AND_WRENCHES.en.md), taken at the material point of the wheel body that coincides with the datum.

Geometric de-spinning and material de-spinning must be kept apart here. The attitude $`\bar R_{TW}`$ contains no spin, because placing an axisymmetric profile does not need it; the angular velocity $`\boldsymbol\omega_{\mathrm{wheel}}`$ contains the spin, because the material velocity $`\mathbf v_o+\boldsymbol\omega_{\mathrm{wheel}}\times(\mathbf x_R-\mathbf o_W)`$ at the rail material reference point of Section 3 of the single-wheel chapter needs it: the lever arm $`\mathbf x_R-\mathbf o_W`$ has a radial component, and this is how the spin enters the creepages. The transport term $`\boldsymbol\omega_{\mathrm{wheel}}\times\sigma\mathbf a`$ in the datum velocity of a rigid wheelset, however, contains no spin rate: decomposing $`\boldsymbol\omega_{\mathrm{wheel}}`$ into a component along the axle and a component perpendicular to it, $`\sigma\mathbf a`$ is parallel to the former and only the latter survives the cross product; the spin is along $`\mathbf a`$, so the transport term is fixed by the yaw, roll and track-following components of the angular velocity alone. Under the axial condition of Section 5.3 the joint rotation of an independent wheel is along $`\mathbf a`$ as well; when the wheel origin lies on the carrier's axle the conclusion is the same. Section 3.1 of the creepage chapter uses $`\Omega`$ and the local rolling radius of each patch to form its rim speed.

### 6.2 Rail section station and placement

The station of the rail section is selected as in Section 3.7 of the pose-reduction chapter. First the alignment slope of the side, $`Y_\epsilon'=y_\epsilon'-\varsigma g_\epsilon'/2`$ ($`\varsigma=+1`$ on the right, $`-1`$ on the left), is taken at the shared station $`s_c`$ and corrects the carrier yaw; the corrected direction then gives the initial value of the station:

```math
\psi_e=\psi_w-\arctan Y_\epsilon'(s_c),\qquad
s_e^{(0)}=s_c+\frac{-\sigma\sin\psi_e}{1-\kappa\left(y_B+\sigma\cos\psi_e\right)}.
```

The numerator is the longitudinal reach of the datum computed with $`\psi_e`$; the denominator is the planar curvature correction factor and has the same form as the station-rate denominator of Section 4.3 only under planar conditions. When $`s_c`$ lies outside $`I_T`$, or when there is no irregularity field, the slope at $`s_c`$ is zero and $`\psi_e=\psi_w`$.

At any station $`s`$ the rail section is placed as in Section 3.3 of the pose-reduction chapter: with the nominal rail offset $`z_{r,i}`$ of the interface as the nominal vertical coordinate of the profile origin, the four irregularity components and the alignment and vertical slopes at that station give the origin and the attitude in $`T(s)`$, which are then taken into $`T`$ through $`\mathbf C(s)`$ and $`R_{IT}(s)`$, giving $`\mathbf o_c`$ and $`R_{TT_\ell}`$. Whether $`s`$ lies in $`I_T`$ is decided independently of $`s_c`$. The coordinates of the wheel profile datum in the rail profile frame are then formed:

```math
\mathbf c=R_{TT_\ell}^{\mathsf T}\left(\mathbf o_W-\mathbf o_c\right).
```

Under the track-station convention the section is taken at $`s_e=s_e^{(0)}`$. Under the profile-coordinate convention the station is moved by the secant iteration of Section 3.7 of the pose-reduction chapter, the section being placed anew each time, until $`|c_x|\le10^{-10}\ \mathrm m`$: the wheel profile datum and the rail-profile origin then lie in one cross-section perpendicular to the longitudinal direction of the rail there. What the iteration tests is the longitudinal coordinate of the datum $`\mathbf o_W`$, which already contains $`\sigma`$, and the attitude of the section is re-evaluated at every trial station, including the changes of line heading, grade, superelevation and irregularity slopes.

The placement of the rail section reads no velocity; the rail has no material velocity, and the contact model takes the rail material velocity as zero as in Section 2 of the single-wheel chapter.

### 6.3 Pose scalars

The four pose scalars are read from $`\mathbf c`$, $`\mathbf a'=R_{TT_\ell}^{\mathsf T}\mathbf a`$ and $`r_0`$ as in Section 3.5 of the pose-reduction chapter. With independently rotating wheels the axle direction and the datum position are still the carrier's, not the wheel body's.

The rigid motion of the wheel profile, the placement of the rail profile frame and the four pose scalars together form the contact input of Section 7.1 of the single-wheel chapter. The solver returns the loads of zero, one or several loaded contact patches.

## 7. The equivalent body wrench

### 7.1 Per-patch transport and summation

Let an interface obtain $`K`$ loaded contact patches, $`K=0`$ included. The rail-on-wheel wrench $`(\mathbf m_k,\mathbf f_{T,k})`$ of patch $`k`$ is reduced about the application point $`\mathbf x_k`$ returned by the solver and expressed in $`T`$. The model of the single-wheel chapter takes the rail material reference point `R` as the application point and emits no direct within-patch spin moment, $`\mathbf m_k=\mathbf 0`$, see Sections 3 and 4 of that chapter; other solvers may return another application point and a nonzero $`\mathbf m_k`$, and the formula below is written in the general form. Each patch wrench is first transported to the wheel-body origin as in Section 5.2 of the conventions:

```math
\boldsymbol\tau_k=\mathbf m_k+\left(\mathbf x_k-\mathbf o_{\mathrm{wheel}}\right)\times\mathbf f_{T,k},
```

with the lever arm running from the new reduction point to the old one, as in Section 5.1 of the single-wheel chapter. Then the wrenches are summed:

```math
\mathbf f_T=\sum_{k=1}^{K}\mathbf f_{T,k},\qquad
\boldsymbol\tau_T=\sum_{k=1}^{K}\boldsymbol\tau_k.
```

The order, transport first and sum second, cannot be reversed: wrenches reduced about different points cannot be added. The reduction point is the origin of the wheel body, not the profile datum $`\mathbf o_W`$; with independently rotating wheels it is taken on the wheel body rather than on the carrier, and whether the two origins coincide in space is decided by the connection and does not change the definition of the reduction point. For $`K=0`$ both sums are zero vectors.

### 7.2 Change of basis and output

The summed wrench is still in $`T`$; following Section 5.2 of the conventions it is rotated into the inertial frame, changing basis without changing point:

```math
\mathbf f^I=R_{IT}\,\mathbf f_T,\qquad
\boldsymbol\tau^I=R_{IT}\,\boldsymbol\tau_T.
```

The matrix is the $`R_{IT}`$ at the carrier station $`s_c`$, the same one that took the quantities into $`T`$ in Section 4.1. The result is written as one body-wrench entry acting on the wheel body: the application point is the origin $`\mathbf 0`$ in the body frame, the expressed-in frame is the world frame, and the moment is taken about that point, that is,

```math
\mathcal W^{I}_{\mathrm{wheel}\,o}=\left(\boldsymbol\tau^I,\ \mathbf f^I\right).
```

How the multibody layer accepts this entry is described in Section 4.3 of [Multibody equations of motion](../multibody_dynamics/MULTIBODY_EQUATIONS_OF_MOTION.en.md): the entry is already at the body origin, the multibody layer only accumulates it into that body's spatial force, and the projection to generalized forces happens in the forward-dynamics recursion, not in this chapter. Each interface writes exactly one entry; an interface without contact writes a zero wrench rather than nothing, so the length and order of the entry list are fixed at construction and do not change with the contact state.

### 7.3 The rail side

The paired wrench of Section 5.3 of the single-wheel chapter contains the rail-on-wheel and the wheel-on-rail halves; the solver interface hands back only the rail-on-wheel half, and this chapter consumes only that half: the rail is geometry carried by the line and belongs to the fixed world, it has no state and no inertia, and there is no rigid body in the multibody tree that could receive the wheel-on-rail load, in agreement with the stationary-rail assumption of Section 2 of the single-wheel chapter. The entire output of the contact force plan is therefore one wheel-body wrench per interface, and no rail-side load enters the multibody system.

## 8. Nominal rail offset and effective rolling radius

### 8.1 Vertical support force

The vertical support force of interface $`i`$ is defined as the component, along the $`-z`$ direction of $`T`$, of the resultant force that the rail exerts on the wheel:

```math
F_i^{\uparrow}=-\,\mathbf e_3^{\mathsf T}\sum_{k=1}^{K}\mathbf f_{T,k}.
```

It is measured in the track frame at the carrier station; the vertical support force reported for each interface in the results is this quantity.

### 8.2 Calibration of the offset from the target wheel load

The nominal rail offset $`z_{r,i}`$ moves the rail profile of interface $`i`$ as a whole along the nominal vertical of the profile origin, see Section 3.6 of the pose-reduction chapter. In a given multibody state, with the other inputs unchanged, $`F_i^{\uparrow}`$ is a function of $`z_{r,i}`$ alone: the higher the rail (the more negative the offset), the deeper the interpenetration and the larger the support force. The calibration solves one scalar equation for each interface,

```math
F_i^{\uparrow}(z_{r,i})=F_i^\ast,
```

where $`F_i^\ast`$ is the target wheel load of that wheel. The equations of the interfaces are not coupled: with the state fixed, the contact of one interface depends only on its own offset. The offset is confined to the closed interval $`[-2\ \mathrm{mm},\,2\ \mathrm{mm}]`$, and the equation is solved on this interval only.

Let the residual be $`r_i(z)=F_i^{\uparrow}(z)-F_i^\ast`$. The solve starts from the two ends of the interval, $`z_a=-2\ \mathrm{mm}`$ with the rail higher and $`z_b=+2\ \mathrm{mm}`$ with the rail lower. The target must be bracketed by the support forces at the two ends, $`r_i(z_a)\ge0\ge r_i(z_b)`$, that is, $`F_i^{\uparrow}(-2\ \mathrm{mm})\ge F_i^\ast\ge F_i^{\uparrow}(+2\ \mathrm{mm})`$. When this condition fails, the calibration terminates with an error that names the interface, the support forces at the two ends and the target.

The interval is then contracted by regula falsi with the [Illinois modification](https://doi.org/10.1007/BF01934364), and the residuals at its two ends keep opposite signs. Each end carries a weight, $`w_a`$ and $`w_b`$, initially the residual at that end. The next trial point is the zero of the line through the two ends with their weights,

```math
z^{+}=\frac{z_a\,w_b-z_b\,w_a}{w_b-w_a},
```

and the midpoint of the interval is taken when the trial point does not lie strictly inside $`(z_a,z_b)`$. The trial point replaces $`z_a`$ when $`r_i(z^{+})>0`$ and $`z_b`$ otherwise, and the weight of the replaced end becomes the new residual. When the previous step replaced the same end, the other end has been retained twice in succession and its weight is halved; the trial point then moves toward the retained end, which therefore does not stagnate. The weights serve only to choose the trial point. The iteration stops when a residual is exactly zero, or when the interval has shrunk to adjacent floating-point numbers and cannot be divided further. Every trial point lies strictly inside the interval and replaces one end, so the interval shrinks strictly at every step and the iteration stops after finitely many steps; no separate iteration limit is set.

The support force has jumps as a function of the offset: the number of contact patches jumps as the pose varies, and a change of bin winner makes the contact geometry piecewise as well, see Section 5 of [Contact geometry](CONTACT_GEOMETRY.en.md). The interval contracts to the position where the residual changes sign; when the support force jumps at that position, the residuals on both sides can be nonzero. The result of the calibration is the point with the smallest absolute residual among the two ends and all trial points; when an end has the smallest residual, the result lies on the boundary of the interval. When the smallest residual exceeds $`10^{-5}F_i^\ast`$, the calibration terminates with an error that names the interface, the target and the residual. The tolerance $`10^{-5}`$ is relative to the target wheel load and admits the difference that numerical jumps of the support force leave at the trial point closest to the target.

The calibration reads only the multibody state and the projection seeds. Like the projection seeds, the offsets are not part of the continuous state: the runtime context holds one offset per interface, zero until calibrated; a right-hand-side evaluation only reads it, and the integration does not change it.

The calibration is used in two places, each on its own state and independently of the other:

- When the initial system is assembled, the calibration is performed once after the initial state $`y_0`$ has been written, with the target wheel loads taken from the left and right target values given for each wheelset. The right-hand side uses this set of offsets from then on, see Section 5.4 of [Startup state assembly](../multibody_dynamics/STARTUP_STATE_ASSEMBLY.en.md).
- The solve of the start-up state of a rail vehicle first calibrates once at the positions and velocities stated in its input, and then obtains the effective rolling radii of the interfaces (Section 8.3) with these offsets; the appropriate interfaces among them determine the independent rotation speeds, see Section 5 of [Solving for the preload and the start-up state](../multibody_dynamics/PRELOAD_AND_RUNNING_START.en.md).

The second set of offsets is used only within that solve and is not among the initial quantities it returns; when a system is assembled from those quantities, the offsets are calibrated anew on the new initial state, as in the first of the two uses. The solve of the start-up state calibrates before it assigns the running speeds, and the assembly calibrates on the initial state that contains them; the support force depends on velocity through the normal approach speed and the creepages, so the two sets of offsets need not coincide.

### 8.3 Effective rolling radius

Given the state and the offsets, the effective rolling radius of each interface is returned by the contact solver on the contact input of that interface (Section 6), see Section 7.3 of the single-wheel chapter. It does not enter the right-hand side; the solve of the start-up state uses it to set the independent rotation speeds when the vehicle starts at a given speed, see Section 5 of [Solving for the preload and the start-up state](../multibody_dynamics/PRELOAD_AND_RUNNING_START.en.md).

## 9. Computational implementation

One evaluation has two parts. The first forms the kinematic quantities of every carrier and every interface from the multibody state and contains every multibody query:

1. For each carrier: read the body-origin pose and obtain $`s_c`$ by the local-branch projection from the seed (Section 3).
2. For each carrier: read the body-frame spatial velocity, evaluate the track-frame pose and its station derivative at $`s_c`$, and form $`\mathbf r_B`$, $`\mathbf v_B`$, $`\boldsymbol\omega_B`$, $`(\phi_w,\psi_w)`$, $`\dot s_c`$, $`\dot\chi`$ and $`\kappa`$ (Section 4).
3. For each interface: a rigid wheelset reuses the carrier quantities directly; an independent wheel reads the wheel body's pose and spatial velocity, takes them into the carrier's $`T`$, reads the revolute-joint velocity and forms $`\Omega`$ (Section 5).

The second part reads only the quantities prepared in the first and does three things for every interface, in order:

1. Form the contact input: obtain the initial value of the section station, rebuild $`\bar R_{TW}`$ and form the rigid motion of the wheel profile, place the rail section, iterate the section station under the profile-coordinate convention, and obtain the four pose scalars (Section 6).
2. Obtain the loads of the loaded contact patches from the contact solver.
3. Transport the patch wrenches to the wheel origin, sum them, rotate the sum into the inertial frame and write it out (Section 7).

The second parts of the interfaces exchange no data: the result of one interface depends only on the output of the first part, on the line and the irregularity field, on the fixed geometry of its side and on its nominal rail offset.

At the endpoint of an accepted internal step there is a further evaluation that performs only step 1 of the first part: it reprojects all carriers from the current seeds and replaces the seeds as a whole (Section 3.2), evaluating no velocities, no track-frame attitude and no contact.

The calibration of the nominal rail offsets (Section 8.2) and the evaluation of the effective rolling radii (Section 8.3) both perform the first part once. The calibration then repeats steps 1 and 2 of the second part for every interface at every trial offset and obtains the vertical support force from the resulting loads; the state is fixed, and the offset enters the second part only through the placement of the rail section. The evaluation of the effective rolling radius performs step 1 of the second part for every interface and hands the contact input to the solver.

## 10. Mathematical properties and conditions of applicability

- **Validity of the local branch.** The station comes from the local branch identified by the seed, not from a whole-line closest point. The premise is that the current body origin lies near a regular root with $`f''>0`$ and that the seed lies in the attraction domain reachable within two Newton corrections; the size of that domain depends on curvature, grade and the distance of the body origin from the centerline, and Section 4.4 of the line-geometry chapter gives no uniform radius. The seeds move forward with the accepted steps, which keeps the branch continuous; the line-geometry layer stores no history.
- **Functional character of the right-hand side.** With the seeds and the nominal rail offsets fixed, the map from $`(q,v)`$ to the body wrenches is a well-defined function, and the projection result changes no integrated quantity; the seeds are updated only at accepted endpoints, so within one internal step the right-hand side is a single-valued function of $`(t,y)`$.
- **The two denominators.** The station-rate denominator $`\mathbf e_1^{\mathsf T}(\mathbf c'+\boldsymbol\omega_T\times\mathbf r_B)`$ equals $`f''(s_c)/\lVert\mathbf C'(s_c)\rVert`$ at an exact projection and is positive when the projection is regular; the denominator of the initial value of the section station, $`1-\kappa(y_B+\sigma\cos\psi_e)`$, must be nonzero, and as it approaches zero the local map from lateral offset to centerline station becomes geometrically singular, as Section 5 of the pose-reduction chapter already lists. On a planar curve without grade and without superelevation both have the form $`1-\kappa y`$, using the body-origin lateral coordinate $`y_B`$ and the lateral coordinate $`y_B+\sigma\cos\psi_e`$ of the station map respectively; the latter is formed with $`\psi_e`$ rather than $`\psi_w`$ and is not the lateral coordinate of the actual profile datum of Section 6.1.
- **Singularity of the X-Z-Y resolution.** The attitude resolution is singular at $`\cos\psi_w=0`$, and the pitch rate has the same $`\cos\psi_w`$ in its denominator; the resolution confines $`\psi_w`$ to the closed quarter turn. $`\lvert\psi_w\rvert=\pi/2`$ means an axle along the line, a boundary of the formulas rather than an operating attitude of a rail vehicle. The uniqueness argument of Section 5.3 also requires $`\cos\psi_w\ne0`$.
- **Domain of the fields.** The irregularity is zero outside the channel domains and outside the line's defined interval, and the interval classifications of $`s_c`$ and of the individual section stations are independent of each other; where a boundary value is nonzero the field is discontinuous there, see Section 5 of the pose-reduction chapter. The line itself continues as a tangent outside its defined interval, so the projection and the track frame remain defined there; only the irregularity is zero.
- **Geometric versus material de-spinning.** The profile attitude $`\bar R_{TW}`$ contains no spin, justified by the axisymmetry of the profile; the angular velocity $`\boldsymbol\omega_{\mathrm{wheel}}`$ contains the spin, justified by the material velocity needing it. For a rigid wheelset, and for an independent wheel whose origin lies on the carrier's axle, the transport term in the datum velocity $`\mathbf v_o`$ contains no spin rate. Section 5 specifies the rotation rate $`\Omega`$ used for the creepage reference speed in each case. For a profile that is not axisymmetric, discarding $`\chi`$ would no longer be valid; this model does not cover that case.
- **Nature of the velocities.** The $`\mathbf v_o`$ and $`\boldsymbol\omega_{\mathrm{wheel}}`$ handed to the contact model are inertial quantities expressed in $`T`$, with no transport term subtracted; the only quantity relative to the track frame is the $`\boldsymbol\omega_{TB\_T}`$ used to form the pitch rate. This matches a rail fixed in $`I`$: the inertial velocity of the rail material is zero, so the inertial velocity of the wheel material is the relative velocity.
- **One track frame.** All quantities of a carrier and of its two interfaces are expressed in $`T(s_c)`$; the track frame at the section station $`s_e`$ enters only the placement of the rail section, which is taken into $`T`$ through $`\mathbf C(s_e)`$ and $`R_{IT}(s_e)`$; the equivalent wrench is likewise rotated back to the inertial frame with $`R_{IT}(s_c)`$. The track frame at $`s_e`$ is used to express no velocity.
- **Iteration for the section station.** The secant iteration under the profile-coordinate convention makes at most 8 corrections; when the tolerance of $`10^{-10}\ \mathrm m`$ is not reached, the evaluation terminates with an error that names the interface, see Section 3.7 of the pose-reduction chapter.
- **Premise of the calibration.** The calibration of the nominal rail offset requires the target wheel load to lie between the support forces at the two ends $`\pm2\ \mathrm{mm}`$ of the offset. The support force may jump as a function of the offset, so the calibration returns the trial point with the smallest residual and checks its residual; when the pose of the given state and the target wheel load are too far apart, the calibration fails, and the offset never leaves this interval.
- **Axial condition.** The relation $`\Omega=-\dot q_j`$ for an independent wheel requires a revolute joint from the carrier body frame directly to the wheel body frame, with its positive axis along $`-\mathbf e_2`$ in the wheel-profile frame. Reversing the axis reverses the sign of the joint rate. If the axis is not parallel to the axle, joint rotation generally changes the axle direction and invalidates the shared profile attitude of Section 5.3.
- **Scope of the constant rotation.** $`R_{BW}`$ only realigns coordinate axes; it removes no spin, contains no time and does not move the body origin. The datum offset $`\sigma`$ is not part of $`R_{BW}`$; it is applied in Section 6.1 along the spin-free axle direction $`\mathbf a`$.

## 11. Source mapping

| Theoretical object | Principal implementation |
|---|---|
| Carrier definition, revolute-joint definition and interface definition | `WheelRailContactCarrierDefinition`, `IndependentWheelRevoluteJointDefinition`, `WheelRailContactInterfaceDefinition`, in [`wheel_rail_contact_force_plan.h`](../../../libs/forces/include/orvd/forces/wheel_rail_contact_force_plan.h) |
| Parent, child and axis of the independent-wheel joint | `RequireIndependentWheelJoint` in [`vehicle_contact_topology.cc`](../../../libs/configuration/src/vehicle_contact_topology.cc) |
| Initial projection station taken as $`s_B`$ and forward start | assigned in [`assembled_vehicle_system.cc`](../../../libs/configuration/src/assembled_vehicle_system.cc); `RequireForwardContactCarrier`, in [`assemble_resolved_initial_context.cc`](../../../libs/configuration/src/assemble_resolved_initial_context.cc) |
| Contact solver, fixed geometry of each side and rail longitudinal-origin convention | `WheelRailContactRuntimePersonality`, in [`wheel_rail_contact_runtime_personality.h`](../../../libs/wheel_rail_contact/include/orvd/wheel_rail_contact/wheel_rail_contact_runtime_personality.h); `WheelRailPoseConstants`, `RailProfileOriginMode`, in [`wheel_rail_pose.h`](../../../libs/wheel_rail_contact/include/orvd/wheel_rail_contact/wheel_rail_pose.h) |
| Pose and spatial velocity of the carrier and wheel bodies in the world frame | `MultibodyModel::CalcPoseInWorld`, `MultibodyModel::CalcBodyFrameSpatialVelocityRelativeToWorldExpressedInWorld`, in [`multibody_model.h`](../../../libs/multibody_model/include/orvd/multibody_model/multibody_model.h) |
| Local-branch projection of the carrier station $`s_c`$ | `WheelRailContactForcePlan::EvaluateCarrierProjections`, in [`wheel_rail_contact_force_plan.cc`](../../../libs/forces/src/wheel_rail_contact_force_plan.cc); `TrackGeometry::ProjectPointOntoSeededBranch`, in [`track_geometry.cc`](../../../libs/track_geometry/src/track_geometry.cc) |
| Initial seeds, read-only use by the right-hand side and update at accepted endpoints | Constructor of `SystemRuntimeContext`, `SystemInstance::UpdateWheelRailProjectionStationHints`, in [`system_instance.cc`](../../../libs/system_assembly/src/system_instance.cc); `CompiledSystemPlan::CalcStateTimeDerivatives`, in [`compiled_system_plan.cc`](../../../libs/system_assembly/src/compiled_system_plan.cc); `WheelRailContactForcePlan::CalcProjectionStationHints`, in [`wheel_rail_contact_force_plan.cc`](../../../libs/forces/src/wheel_rail_contact_force_plan.cc); `AdvanceToImpl`, in [`system_continuous_state_advancer.cc`](../../../libs/integrators/src/system_continuous_state_advancer.cc) |
| Track-frame pose and its station derivative | `TrackGeometry::EvaluateTrackFrame`, `TrackFrameKinematics`, in [`track_geometry.cc`](../../../libs/track_geometry/src/track_geometry.cc) and [`track_frame_pose.h`](../../../libs/track_geometry/include/orvd/track_geometry/track_frame_pose.h) |
| Change into the track frame, X-Z-Y resolution, station rate and carrier pitch rate | `WheelRailContactForcePlan::CompleteCarrierKinematics`, in [`wheel_rail_contact_force_plan.cc`](../../../libs/forces/src/wheel_rail_contact_force_plan.cc); `ResolveRollYawPitch`, `ResolveRollYawPitchRates`, in [`roll_yaw_pitch.cc`](../../../libs/wheel_rail_contact/src/roll_yaw_pitch.cc) |
| Interface kinematics and the creepage reference rotation rate $`\Omega`$ | `WheelRailContactForcePlan::CompleteInterfaceKinematics`, in [`wheel_rail_contact_force_plan.cc`](../../../libs/forces/src/wheel_rail_contact_force_plan.cc) |
| Reconstruction of $`\bar R_{TW}`$, wheel-profile rigid motion, determination of the section station, rail-section placement and pose scalars | `WheelRailContactForcePlan::PrepareInterface`, in [`wheel_rail_contact_force_plan.cc`](../../../libs/forces/src/wheel_rail_contact_force_plan.cc); `PlaceRailSectionAtStation`, `RailAlignmentSlope`, `BuildContactPoseScalars`, in [`wheel_rail_pose.cc`](../../../libs/wheel_rail_contact/src/wheel_rail_pose.cc); `TrackIrregularityField`, in [`track_irregularity_field.h`](../../../libs/wheel_rail_contact/include/orvd/wheel_rail_contact/track_irregularity_field.h); `IrregularityOnLineAt`, in [`track_irregularity_on_line.h`](../../../libs/forces/include/orvd/forces/track_irregularity_on_line.h) |
| The three parts of the contact input and the per-patch loads | `WheelRailContactInput`, `RailProfileFrame`, `WheelProfileRigidMotion`, `ContactPatchLoad`, in [`wheel_rail_contact_solver.h`](../../../libs/wheel_rail_contact/include/orvd/wheel_rail_contact/wheel_rail_contact_solver.h) |
| Evaluation by the contact solver | `WheelRailContactSolver::Evaluate`, in [`wheel_rail_contact_solver.h`](../../../libs/wheel_rail_contact/include/orvd/wheel_rail_contact/wheel_rail_contact_solver.h); called by `WheelRailContactForcePlan::SolvePrepared`, in [`wheel_rail_contact_force_plan.cc`](../../../libs/forces/src/wheel_rail_contact_force_plan.cc) |
| Calibration of the nominal rail offset and effective rolling radius | `WheelRailContactForcePlan::CalcNominalRailOffsets`, `CalcEffectiveRollingRadii`, in [`wheel_rail_contact_force_plan.cc`](../../../libs/forces/src/wheel_rail_contact_force_plan.cc); `WheelRailContactSolver::CalcEffectiveRollingRadius`, in [`wheel_rail_contact_solver.h`](../../../libs/wheel_rail_contact/include/orvd/wheel_rail_contact/wheel_rail_contact_solver.h); `SystemInstance::CalibrateNominalRailOffsets`, `SetNominalRailOffsets`, in [`system_instance.cc`](../../../libs/system_assembly/src/system_instance.cc) |
| The two uses of the calibration | Assembly: `CalibrateNominalRailOffsets`, `AssembleMechanicalSystem`, in [`assemble_mechanical_system.cc`](../../../libs/configuration/src/assemble_mechanical_system.cc), and `AssembleResolvedInitialContext`, in [`assemble_resolved_initial_context.cc`](../../../libs/configuration/src/assemble_resolved_initial_context.cc); solve of the start-up state: `StartOnRails`, in [`solve_running_start.cc`](../../../libs/equilibrium/src/solve_running_start.cc) |
| Output of the vertical support force $`F_i^{\uparrow}`$ | `WheelRailContactInterfaceObservation::vertical_support_force_on_wheel_newtons`, in [`wheel_rail_contact_force_plan.h`](../../../libs/forces/include/orvd/forces/wheel_rail_contact_force_plan.h) |
| Per-patch transport, summation and change of basis | `TransportWrench`, `RotateWrench`, in [`contact_wrench.h`](../../../libs/wheel_rail_contact/include/orvd/wheel_rail_contact/contact_wrench.h) and [`contact_wrench.cc`](../../../libs/wheel_rail_contact/src/contact_wrench.cc) |
| Body-wrench entry acting on the wheel body | `AppliedBodyWrench`, in [`multibody_applied_forces.h`](../../../libs/multibody_model/include/orvd/multibody_model/multibody_applied_forces.h) |
