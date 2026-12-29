[中文](STARTUP_STATE_ASSEMBLY.md)

# Startup state assembly

This chapter constructs the initial continuous state $`y_0=[q_0;v_0;z_0]`$ from prescribed physical quantities and describes the accompanying non-state quantities. [Multibody equations of motion](MULTIBODY_EQUATIONS_OF_MOTION.en.md), called the multibody chapter below, defines the complete right-hand side; [Time-integration methods](../numerical_methods/TIME_INTEGRATION_METHODS.en.md), the time-integration chapter, advances this initial value. Without [closed-chain constraints](CLOSED_CHAIN_CONSTRAINTS.en.md), the constraint chapter below, assembly consists only of assignment of the supplied initial quantities and changes of basis; with constraints, the positions must also be closed and the velocities made compatible.

## 1. Scope and notation

### 1.1 Objects

Inputs are the assembled multibody system with its load sources and the given initial quantities. The output is $`y_0=[q_0;v_0;z_0]`$ at $`t_0=0`$ with its accompanying non-state quantities. Following Section 5.1 of [Conventions and notation](../CONVENTIONS_AND_NOTATION.en.md), each free body contributes seven positions and six velocities and each joint contributes its own coordinates and rates; $`z_0`$ consists of the initial values of the internal variables.

The initial quantities may be given in groups, each covering one part of the model; taken together, they cover every state component exactly once.

This chapter states the initial state of a free body in world quantities. A model with a line may state a free body in track coordinates instead, which Section 3.8 of [Line geometry and track frames](../track_geometry/TRACK_GEOMETRY_AND_FRAMES.en.md) converts to the same set of world quantities.

The initial quantities are given; this chapter describes how they enter the state and the parameters. Among them, the nominal forces and the target wheel loads, and the rates of a vehicle running at a given speed, can be found as described in [Solving for the preload and the start-up state](PRELOAD_AND_RUNNING_START.en.md), the preload chapter below; the results still take the form of the initial quantities of this chapter.

### 1.2 Notation

| Symbol | Meaning | Source |
|---|---|---|
| I, B, F, M | Inertial frame, the world frame W of the multibody chapter; body frame of a free body; parent and child frames of a joint | Conventions §2.1, §4.3 |
| $`\mathsf q_{IB}`$ | Unit quaternion corresponding to $`R_{IB}`$, component order $`(w,x,y,z)`$ | Conventions §4.2 |
| $`\mathbf p_{IoBo\_I}`$ | Position of the body origin in I | Conventions §4.1 |
| $`\boldsymbol\omega_{IB\_B}`$, $`\boldsymbol\omega_{IB\_I}`$ | Angular velocity of B relative to I, expressed in B or in I | Conventions §4.1 |
| $`\mathbf v_{IBo\_I}`$ | Velocity of the body origin relative to I, expressed in I | Conventions §4.1 |
| $`\theta_j`$, $`\dot\theta_j`$ | Angle and rate of revolute joint $`j`$ | Multibody chapter §2.1 |
| $`d_j`$, $`\dot d_j`$ | Displacement and rate of prismatic joint $`j`$ | Multibody chapter §2.1 |
| $`(\mathrm{roll},\mathrm{pitch},\mathrm{yaw})`$, $`\boldsymbol\omega_{FM\_F}`$ | The three angles of a Ball-RPY joint and the angular velocity of the child frame relative to the parent frame, expressed in the parent frame | Conventions §4.3 |
| $`F_i`$ | Internal force of series element $`i`$, the axial force on its reference end | Section 2 |
| $`\mathbf f_0`$ | Nominal force of a translational element, expressed in its reference-end frame | Translational chapter §2.3 |
| $`F_0`$ | Nominal force of a point-to-point hysteretic spring, positive in tension | Hysteretic chapter §1 |
| $`F_i^\ast`$, $`z_{r,i}`$ | Target wheel load and nominal rail offset of wheel-rail interface $`i`$ | Force-plan chapter §8 |
| $`g`$, $`\mathbf g_I`$ | Magnitude of gravitational acceleration and the gravity vector $`g\,\mathbf e_z^I`$ | Conventions §2.1; multibody chapter §2.4 |
| $`[q;v;z]`$, $`y_0`$, $`N(q)`$ | Continuous state, its initial value and the position-derivative map | Conventions §5.1; time-integration chapter §1.1 |

### 1.3 Relation to the conventions and to the other chapters

Frame, rotation-matrix and angular-velocity subscripts follow Section 4.1 of the conventions: $`R_{IB}`$ takes body-frame components to components in I, $`\boldsymbol\omega_{IB\_B}`$ is the angular velocity of B relative to I expressed in B, and $`\mathbf v_{IBo\_I}`$ is the velocity of the origin of B relative to I expressed in I. The series, translational, hysteretic and force-plan chapters are [Series spring–viscous damper](../force_elements/SERIES_SPRING_VISCOUS_DAMPER.en.md), [Translational spring–damper](../force_elements/TRANSLATIONAL_SPRING_DAMPER.en.md), [Point-to-point hysteretic spring](../force_elements/POINT_TO_POINT_HYSTERETIC_SPRING.en.md) and [Contact force plan kinematics](../wheel_rail_contact/CONTACT_FORCE_PLAN_KINEMATICS.en.md). $`\mathsf q_{IB}`$, with its frame subscripts, is a unit quaternion, not the generalized position $`q`$. $`g`$ denotes only the magnitude of gravitational acceleration, as in Section 2.4 of the multibody chapter. $`F_i`$ follows the force state $`F`$ of the series chapter.

## 2. The given initial quantities

This section states the given initial quantities in terms of physical quantities.

**Every free body $`B`$.** The attitude $`R_{IB}`$, given as the unit quaternion $`\mathsf q_{IB}`$; the position $`\mathbf p_{IoBo\_I}`$ of the body origin; the inertial velocity $`\mathbf v_{IBo\_I}`$ of the body origin, expressed in I; the inertial angular velocity $`\boldsymbol\omega_{IB\_B}`$, expressed in B.

**Every revolute joint $`j`$.** The angle $`\theta_j`$ and the rate $`\dot\theta_j`$.

**Every prismatic joint $`j`$.** The displacement $`d_j`$ and the rate $`\dot d_j`$, positive along the joint axis.

**Every Ball-RPY joint.** The three angles $`(\mathrm{roll},\mathrm{pitch},\mathrm{yaw})`$, composed as $`R_{FM}=R_z(\mathrm{yaw})R_y(\mathrm{pitch})R_x(\mathrm{roll})`$ by Section 4.3 of the conventions; and the angular velocity $`\boldsymbol\omega_{FM\_F}`$ of the child frame M relative to the parent frame F, expressed in F. A weld joint has no coordinates and no initial quantities.

**Every internal variable.** Its initial value, with the unit and sign given by the force law that defines it. The internal force $`F_i`$ of series element $`i`$ is in N: that of a [series spring-viscous-damper element](../force_elements/SERIES_SPRING_VISCOUS_DAMPER.en.md) is positive when the force on the reference end points along the positive direction of the stated axis of the reference-end frame; that of a [point-to-point series spring–bilinear damper](../force_elements/POINT_TO_POINT_SERIES_SPRING_BILINEAR_DAMPER.en.md) is positive in tension. The relaxed lateral force of a tyre is in N and positive along the lateral axis $`\mathbf e_y`$ of its contact axes, see Section 7 of [Tyre-road contact: the Pacejka similarity model](../tyre_road_contact/TYRE_ROAD_CONTACT_PACEJKA_SIMILARITY.en.md).

**Every three-axis translational spring–damper.** The nominal force $`\mathbf f_0`$: a constant vector acting on the reference end and expressed in the reference-end frame, whose meaning is given in Section 2.3 of [Translational spring–damper](../force_elements/TRANSLATIONAL_SPRING_DAMPER.en.md).

**Every point-to-point hysteretic spring.** The nominal force $`F_0`$: the spring force at the nominal length, positive in tension, whose meaning is given in Section 1 of [Point-to-point hysteretic spring](../force_elements/POINT_TO_POINT_HYSTERETIC_SPRING.en.md).

**Every wheelset.** The left and right target wheel loads: the magnitudes of the support force that the rail exerts on the wheel of that side along the $`-z`$ direction of the track frame, both positive. A model with wheel-rail contact is given one pair for every contact carrier.

**Quantities common to the whole model.** The magnitude $`g`$ of gravitational acceleration.

The table below collects the frames in which the initial quantities are stated and where the assembly puts them.

| Initial quantity | Stated in | Destination |
|---|---|---|
| $`\mathsf q_{IB}`$, $`\mathbf p_{IoBo\_I}`$ | I | Free-body segment of $`q_0`$ (Section 3.1) |
| $`\boldsymbol\omega_{IB\_B}`$ | B | Free-body segment of $`v_0`$ (Section 3.2) |
| $`\mathbf v_{IBo\_I}`$ | I | Free-body segment of $`v_0`$ (Section 3.2) |
| $`\theta_j`$, $`\dot\theta_j`$; $`d_j`$, $`\dot d_j`$ | Joint axis | Single-axis joint segments of $`q_0`$ and $`v_0`$ (Section 4.1) |
| $`(\mathrm{roll},\mathrm{pitch},\mathrm{yaw})`$, $`\boldsymbol\omega_{FM\_F}`$ | F | Ball-RPY segments of $`q_0`$ and $`v_0`$ (Section 4.2) |
| Initial values of the internal variables | Defined by the owning force law | $`z_0`$ (Section 4.3) |
| $`\mathbf f_0`$, $`F_0`$ | Reference-end frame; along the line joining the two attachment points | Context parameter (Section 5.1) |
| Target wheel loads | Track frame at the carrier station | Calibration of the nominal rail offset (Section 5.4) |
| $`g`$ | I | Model constant (Section 5.2) |

## 3. Free bodies

### 3.1 Pose

$`\mathsf q_{IB}`$ and $`\mathbf p_{IoBo\_I}`$ enter the body's segment of $`q_0`$ directly. The four quaternion components are written in the order $`(w,x,y,z)`$, and the position-derivative map of Section 3.1 of the multibody chapter uses the quaternion as stored.

### 3.2 Velocities

The inertial angular velocity is given in body-frame components, and the assembly takes it to I:

```math
\boldsymbol\omega_{IB\_I}=R_{IB}\,\boldsymbol\omega_{IB\_B}.
```

The three components of $`\boldsymbol\omega_{IB\_I}`$ enter the first three places of the body's segment of $`v_0`$ and are the angular-velocity part of the free-body generalized velocity of Section 2.1 of the multibody chapter; $`\mathbf v_{IBo\_I}`$ takes the given value and enters the last three places. Both are velocities relative to I, and the formula above is only a change of basis.

## 4. Joint coordinates and internal variables

### 4.1 Single-axis joints

The generalized position of revolute joint $`j`$ is the angle $`\theta_j`$ about the joint axis and its generalized velocity is the rate $`\dot\theta_j`$; the generalized position of a prismatic joint is the displacement $`d_j`$ along the joint axis and its generalized velocity is the rate $`\dot d_j`$ (Section 2.1 of the multibody chapter). All four take the given values directly. A rate is the relative rate of the child frame with respect to the parent frame along the joint axis: when a part hangs by a revolute joint about the spin axis on a spinning body and is to be non-spinning in I, its relative rate cancels that body's axial rotation rate, a relation the given values themselves satisfy.

### 4.2 Ball-RPY joints and weld joints

The three generalized positions of a Ball-RPY joint are the three given angles $`(\mathrm{roll},\mathrm{pitch},\mathrm{yaw})`$, composed as $`R_{FM}=R_z(\mathrm{yaw})R_y(\mathrm{pitch})R_x(\mathrm{roll})`$ by Section 4.3 of the conventions; its three generalized velocities are the given $`\boldsymbol\omega_{FM\_F}`$, the physical angular velocity of the child frame relative to the parent frame, expressed in the parent frame. It is not the time derivative of the three angles: the two are related by the configuration-dependent map of Section 3.2 of the multibody chapter, which is singular at $`\cos(\mathrm{pitch})=0`$; the assembly does not evaluate that map and writes both groups exactly as given. A weld joint has no generalized coordinates; the pose of its child frame relative to its parent frame is a constant of the model.

### 4.3 Internal variables and $`z_0`$

Each component of the $`z`$ block is one internal variable whose initial value is the given one; every initial value is an independent initial quantity and evolves from then on by the state equation of its force law, given in the chapter that defines the internal variable.

### 4.4 Composition of the initial value

Collecting Sections 3 and 4,

```math
q_0=\Big[\ \{\mathsf q_{IB};\ \mathbf p_{IoBo\_I}\}_{B}\ ;\ \{\theta_j\}\ ;\ \{d_j\}\ ;\ \{(\mathrm{roll},\mathrm{pitch},\mathrm{yaw})\}\ \Big],
\qquad
v_0=\Big[\ \{\boldsymbol\omega_{IB\_I};\ \mathbf v_{IBo\_I}\}_{B}\ ;\ \{\dot\theta_j\}\ ;\ \{\dot d_j\}\ ;\ \{\boldsymbol\omega_{FM\_F}\}\ \Big],
```

where the braces denote filling each segment by name; the position of a segment within the vector belongs to the model and is not prescribed by this chapter. $`y_0=[q_0;v_0;z_0]`$ is written together with the time $`t_0=0`$ into a fresh runtime context and becomes the initial condition $`y(t_0)=y_0`$ of the initial-value problem of Section 1.1 of the time-integration chapter. Without constraints this composition is $`y_0`$ itself; with constraints it is followed by the corrections of Section 4.5.

### 4.5 Systems with constraints

When the system has closed-chain constraints, the components of $`q_0`$ and $`v_0`$ are no longer independent of one another: the positions must satisfy the constraint equations and the velocities must satisfy $`J(q_0)\,v_0=0`$, where $`J`$ is the constraint Jacobian. The given initial quantities usually miss these conditions by a little, so two corrections are made after the assignment:

1. the positions are moved until the constraint equations hold, which gives $`q_0`$;
2. the given velocity components are kept, in the frames in which they were stated, and converted anew to generalized velocities at the closed attitudes and stations (Section 3.2); they are then changed so as to be compatible with the constraints, which gives $`v_0`$.

How the two corrections are made, and within which limits, is stated in Section 7 of the constraint chapter. The assembly admits only changes of the size of rounding. When the initial quantities are further from the constraints, the free bodies and joints that may change by rounding only are named first, the remaining parts follow them until the constraints are closed, and the positions and velocities so obtained are used as new initial quantities for the assembly. $`z_0`$ and the nominal forces are not changed by the corrections.

## 5. Accompanying non-state quantities

### 5.1 Nominal forces

The nominal force $`\mathbf f_0`$ of each three-axis translational element is written into the parameters of the runtime context, not into the state: it is read at every right-hand-side evaluation, never integrated, and the integrator's trial context copies the same set of values. Its mathematical role is given in Section 2.3 of the translational chapter: it is the value of the elastic part at coincident origins and the only term of the law that can move the force-free configuration away from coincident origins. The given $`\mathbf f_0`$ therefore changes the force-displacement relation of each translational element without changing $`y_0`$.

The nominal force $`F_0`$ of a point-to-point hysteretic spring is stored and read in the same way: it is the spring force at the nominal length, and it enters the spring force and, through the magnitude of the spring force, the hysteresis amplitude, see Section 1 of the hysteretic chapter. Every translational element and every hysteretic spring must have exactly one given nominal force, even if it is zero; other elements cannot carry a nominal force.

### 5.2 Gravity

Assembly is given only the magnitude of gravity: $`\mathbf g_I=g\,\mathbf e_z^I`$ with $`g>0`$, directed along $`+z`$ of I (Section 2.1 of the conventions); the multibody layer itself accepts any constant vector (Section 2.4 of the multibody chapter). The initial values of the internal variables and the nominal forces are one set of quantities obtained under one value of $`g`$, and the equilibrium they describe presupposes that the model takes this $`g`$. $`g`$ is a model constant and does not belong to $`y_0`$.

### 5.3 Held inputs

By Section 5.1 of the conventions a held input is constant between consecutive input events and is not integrated. Held inputs live in the runtime context and have no given initial quantities: they are all zero in a fresh context and are written by input events from then on.

### 5.4 Nominal rail offsets

A model with wheel-rail contact stores in addition one nominal rail offset $`z_{r,i}`$ for every wheel-rail interface: it moves the rail profile of that interface as a whole along the vertical, see Section 3.6 of [Wheel-rail pose reduction and irregularity inputs](../wheel_rail_contact/WHEEL_RAIL_POSE_REDUCTION.en.md). The offset is not among the given initial quantities. After $`y_0`$ has been written into the context, the assembly calibrates it from the target wheel loads on the initial state, with constraints on the state after the corrections of Section 4.5: for every interface an offset within $`\pm2\ \mathrm{mm}`$ is sought that brings the vertical support force to the target wheel load $`F_i^\ast`$ within the prescribed tolerance; the conditions, the algorithm and the tolerance are given in Section 8 of the force-plan chapter. The calibration uses the initial state with all velocities of $`y_0`$, which with constraints have already been converted and corrected as in Section 4.5; the target of an interface is the target wheel load, on that side, of the wheelset to which its carrier belongs.

Like the nominal forces, the offsets are stored in the runtime context: they are only read at every right-hand-side evaluation, never integrated, and the trial contexts copy the same set of values; in a fresh context that has not been calibrated they are all zero. The target wheel loads themselves do not enter the right-hand side; they only determine the offsets. When the initial pose and the target wheel loads are incompatible, so that the required offset exceeds the limit, the assembly terminates with an error.

Every assembly calibrates on its own $`y_0`$. When the start-up state on rails is being found, the same calibration is also performed once on the input state, in order to set the rotation speeds of the wheels (Section 5 of the preload chapter); that set of offsets is used only within that solve and does not enter the assembly with the velocities it returns, see Section 8.2 of the force-plan chapter.

## 6. Mathematical properties and conditions of applicability

- **Kinematic consistency.** $`\mathsf q_{IB}`$ is a unit quaternion and $`R_{IB}`$ a proper rotation; the overall sign of the quaternion carries no physics, $`\pm\mathsf q_{IB}`$ giving the same $`R_{IB}`$. Each free-body segment of $`v_0`$ is an angular velocity and an origin velocity expressed in I, the same definition as the free-body generalized velocity of Section 2.1 of the multibody chapter, so $`\dot q_0=N(q_0)v_0`$ is defined directly and no normalization is needed. Without constraints no projection is needed either; with constraints, the corrections of Section 4.5 make $`q_0`$ satisfy the constraint equations and $`v_0`$ compatible with them.
- **Relations among the velocities.** Joint rates and free-body velocities are given separately, and the only relations that the assembly imposes among them are those of the closed-chain constraints; without constraints they are entirely independent. Rolling is not a constraint: the assembly does not make spin and translation satisfy a rolling relation, and the equations of motion contain no rolling constraint either, so the two are coupled from $`t_0`$ on by the complete dynamics.
- **Initial loads.** Forces at $`t_0`$ follow from the force laws evaluated at $`(q_0,v_0,z_0)`$ with the nominal forces and the nominal rail offsets; the calibration makes the vertical support force of every wheel-rail interface at $`t_0`$ equal to its target wheel load, with a relative deviation of at most $`10^{-5}`$. The resulting $`\dot v(t_0)`$ determines the initial mechanical transient; the internal variables evolve by their respective state equations.
- **Domain.** $`\lVert\mathsf q_{IB}\rVert=1`$. The three angles of a Ball-RPY joint are themselves unrestricted, but $`\cos(\mathrm{pitch})=0`$ makes $`N(q)`$ singular and the integration cannot start there (Section 3.2 of the multibody chapter). With constraints, $`q_0`$ must not be a singular position of the constraints either (Section 7.2 of the constraint chapter).
- **Quantities outside $`y_0`$.** The time $`t_0`$, the nominal forces, the nominal rail offsets and the held inputs live in the context and not in the continuous state, consistent with Section 5.1 of the conventions.

## 7. Source mapping

| Theoretical object | Main implementation |
|---|---|
| Initial quantities given in groups | `MechanicalAssemblyBlock`, in [`mechanical_assembly_input.h`](../../../libs/configuration/include/orvd/configuration/mechanical_assembly_input.h) |
| Initial quantities of free bodies, prismatic joints, tyre lateral forces and hysteretic-spring nominal forces | `WorldBodyInitialState`, `PrismaticJointInitialState`, `TyreLateralForceInitialState`, `PointToPointHystereticSpringNominalForce`, in [`mechanical_initial_state.h`](../../../libs/configuration/include/orvd/configuration/mechanical_initial_state.h) |
| Initial quantities of revolute joints, Ball-RPY joints, series internal forces, nominal forces and target wheel loads | `RevoluteJointStartupState`, `BallRpyJointStartupState`, `SeriesSpringViscousDamperForceState`, `PointToPointSeriesSpringBilinearDamperForceState`, `TranslationalSpringDamperNominalForce`, `WheelPairTargetSupportForces`, in [`resolved_startup_state.h`](../../../libs/configuration/include/orvd/configuration/resolved_startup_state.h) |
| Formation of $`\boldsymbol\omega_{IB\_I}`$, the joint rates and $`z_0`$; exact cover of the state ranges | `MechanicalInitialState::MakeInitialRuntimeContext`, in [`assemble_resolved_initial_context.cc`](../../../libs/configuration/src/assemble_resolved_initial_context.cc) |
| Writing poses and joint coordinates by name into the segments of $`q_0`$ | `CalcInitialGeneralizedPositions`, in [`initial_positions.h`](../../../libs/configuration/include/orvd/configuration/initial_positions.h) |
| Assembly of the system together with its initial context | `AssembleMechanicalSystem`, in [`assemble_mechanical_system.h`](../../../libs/configuration/include/orvd/configuration/assemble_mechanical_system.h) |
| Closing the positions and making the velocities compatible when there are constraints; closure with the remaining parts following | `AssembleMechanicalSystem`, `CloseStartOnConstraints`, in [`assemble_mechanical_system.cc`](../../../libs/configuration/src/assemble_mechanical_system.cc) |
| Component order within a free-body segment | `MultibodyModel::GetFreeBodyPositionRange`, `MultibodyModel::GetFreeBodyVelocityRange`, in [`multibody_model.h`](../../../libs/multibody_model/include/orvd/multibody_model/multibody_model.h) |
| Position of the $`z`$ block within the state | `SystemInstance::internal_state_range`, in [`system_instance.h`](../../../libs/system_assembly/include/orvd/system_assembly/system_instance.h) |
| Writing $`y_0`$ and $`t_0`$ into the runtime context | `SystemInstance::SetTimeAndContinuousState`, in [`system_instance.h`](../../../libs/system_assembly/include/orvd/system_assembly/system_instance.h) |
| Nominal forces $`\mathbf f_0`$ and $`F_0`$ as context parameters | The two overloads of `SystemInstance::SetNominalForce`, in [`system_instance.h`](../../../libs/system_assembly/include/orvd/system_assembly/system_instance.h); `RequireNominalForces`, in [`assemble_mechanical_system.h`](../../../libs/configuration/include/orvd/configuration/assemble_mechanical_system.h) |
| Storage and calibration of the nominal rail offsets | `SystemInstance::SetNominalRailOffsets`, `CalibrateNominalRailOffsets`, in [`system_instance.h`](../../../libs/system_assembly/include/orvd/system_assembly/system_instance.h); `ResolveWheelPairPlacements`, `CalibrateNominalRailOffsets`, in [`assemble_mechanical_system.h`](../../../libs/configuration/include/orvd/configuration/assemble_mechanical_system.h) |
| Preload solve and solve of the start-up state | `SolvePreload`, `SolveRunningStart`, in [`solve_preload.h`](../../../libs/equilibrium/include/orvd/equilibrium/solve_preload.h) and [`solve_running_start.h`](../../../libs/equilibrium/include/orvd/equilibrium/solve_running_start.h) |
| Held inputs and their writing | `HeldInputs`, `SystemInstance::SetHeldInputs`, in [`system_instance.h`](../../../libs/system_assembly/include/orvd/system_assembly/system_instance.h) |
| Gravity direction and the model's gravity constant | `GravitationalAccelerationInInertial`, in [`track_inertial_frame.h`](../../../libs/track_geometry/include/orvd/track_geometry/track_inertial_frame.h); `MultibodyModel::gravity_vector`, in [`multibody_model.h`](../../../libs/multibody_model/include/orvd/multibody_model/multibody_model.h) |
