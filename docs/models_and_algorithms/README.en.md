[中文](README.md)

# Theoretical models and computational algorithms

Given the current state and inputs, force elements and contact models supply loads, the multibody equations give accelerations, and time integration advances the full state. The control chapter explains how to choose the next input from the current state and a reference.

All chapters use the same [conventions and notation](CONVENTIONS_AND_NOTATION.en.md) for axis directions, poses and states, the point about which a moment is taken, and the frame in which it is expressed.

## Published topics

| Topic | Questions covered |
|---|---|
| [Multibody dynamics](#multibody-dynamics) | Given the current state and loads, how are accelerations and joint reactions calculated? How is a mechanism with loops handled? How is the initial state of a system specified, and how can it be found? |
| [Numerical methods](#numerical-methods) | How is the solution at later times obtained from the initial state and the equations of motion? |
| [Control](#control) | How can a controller track a reference output using a model of the system when the inputs are constrained? |
| [Force elements](#force-elements) | How does relative motion between two attachment frames generate forces and moments? |
| [Tyre-road contact](#tyre-road-contact) | What loads act at the wheel centre when a tyre rolls and slips on a flat road? |
| [Line geometry](#line-geometry) | How do position and orientation vary with station along the line, and how is a point in space projected onto the line? |
| [Track irregularity](#track-irregularity) | How are deviations of the two rails from their nominal geometry described and sampled from spatial spectra? |
| [Wheel-rail contact](#wheel-rail-contact) | Where do wheel and rail touch, how large are the contact patches, and what load does each patch exert on the wheel? |

## Document index

### Multibody dynamics

- The chapter on [multibody equations of motion](multibody_dynamics/MULTIBODY_EQUATIONS_OF_MOTION.en.md) relates body forces and moments to the generalized forces of a rigid-body tree and uses the articulated-body algorithm to solve for acceleration. It also covers joint reactions and the complete state derivative.
- [Closed-chain constraints](multibody_dynamics/CLOSED_CHAIN_CONSTRAINTS.en.md) adds to the rigid-body tree the equations that close loops and the transmissions between joints. It finds the forces that uphold them and the constrained acceleration, and explains how repeated equations are told apart from singular positions and how a numerical solution is kept on the constraints.
- [Startup state assembly](multibody_dynamics/STARTUP_STATE_ASSEMBLY.en.md) builds the initial state from free-body poses and velocities, joint coordinates and rates, and the internal variables of force laws. It identifies the accompanying quantities supplied separately, including gravity, nominal forces, nominal rail offsets and held inputs.
- [Solving for the preload and the start-up state](multibody_dynamics/PRELOAD_AND_RUNNING_START.en.md) finds the nominal forces and support forces at a given pose that make the accelerations of a vehicle on release from rest as small as possible, and the velocities of its parts when it runs at a given speed. On a road, pose and velocities are found together from the balance of forces.

### Numerical methods

- The chapter on [BDF, Radau5, Newmark and Zhai time integration](numerical_methods/TIME_INTEGRATION_METHODS.en.md) gives the discretizations, accuracy, stability and within-step sampling of the four methods, and the step-end correction for systems with constraints. BDF and Radau5 advance first-order state equations. Newmark and Zhai use the second-order equations of motion in coordinates.

### Control

- [Linear model predictive control with input constraints](control/CONSTRAINED_LINEAR_MPC.en.md) predicts future outputs from the current state and solves for a sequence of inputs subject to bounds on their amplitudes and increments. The controller applies the first command and solves again at the next sample.

### Force elements

- [Force-element kinematics and spatial wrenches](force_elements/FORCE_ELEMENT_KINEMATICS_AND_WRENCHES.en.md) describes relative motion between attachment frames, the change of moment when a wrench is expressed about a different point, and the power relations for force elements.
- [Three-axis translational spring-damper element](force_elements/TRANSLATIONAL_SPRING_DAMPER.en.md) computes forces from relative displacements and rates along the three axes of the reference-end frame and explains the roles of the nominal force and the additional moment at the reference end.
- [Roll spring-damper couple](force_elements/ROLL_SPRING_DAMPER_COUPLE.en.md) derives a roll measure from the relative attitude of the ends. This measure and the relative angular velocity about the roll axis determine the equal and opposite couples on the two ends.
- [Series spring-viscous-damper element](force_elements/SERIES_SPRING_VISCOUS_DAMPER.en.md) uses the common axial force in a spring and viscous damper connected in series to derive the internal-force equation of the Maxwell element, its relaxation time and its analytical response.
- [Odd-symmetric saturated piecewise-linear damper](force_elements/SATURATED_PIECEWISE_LINEAR_DAMPER.en.md) constructs the response at negative velocities from the positive-velocity curve and explains force saturation beyond the last node and the resulting dissipation.
- [Reference-frame linear bushing](force_elements/REFERENCE_FRAME_LINEAR_BUSHING.en.md) defines translational elasticity, translational damping and rotational damping in the reference-end frame and calculates the forces and moments at both ends.
- [Point-to-point series spring–bilinear damper](force_elements/POINT_TO_POINT_SERIES_SPRING_BILINEAR_DAMPER.en.md) transmits an axial force along the line between its attachments. The extension rate and the two-slope damper law determine how fast the internal force changes.
- [Point-to-point hysteretic spring](force_elements/POINT_TO_POINT_HYSTERETIC_SPRING.en.md) relates extension and the nominal force to the upper and lower force envelopes, uses the extension rate to describe the transition between loading and unloading, and examines the energy dissipated over a cycle.

### Tyre-road contact

- [Tyre-road contact: the Pacejka similarity model](tyre_road_contact/TYRE_ROAD_CONTACT_PACEJKA_SIMILARITY.en.md) derives normal load and slip from wheel motion and scales a reference curve to obtain steady forces. Lateral-force relaxation, pneumatic trail and rolling resistance enter the resultant force and moment at the wheel centre.

### Line geometry

- [Line geometry and track frames](track_geometry/TRACK_GEOMETRY_AND_FRAMES.en.md) constructs the centreline and its moving frame from the horizontal alignment, vertical profile and superelevation. It explains how to project a point onto the line, find the rate of its projected station and express rigid-body motion in track coordinates.
- [Track vertical profile modelling and its three-dimensional coupling](track_geometry/TRACK_VERTICAL_PROFILE_MODELLING.en.md) joins constant grades with parabolic and circular vertical curves and shows how the profile, horizontal curvature and superelevation together determine the three-dimensional centreline and track frame.

### Track irregularity

- [Track-irregularity spectra and their spatial random realization](track_irregularity_spectra/TRACK_IRREGULARITY_SPECTRA.en.md) gives the AAR and ERRI spectra and their finite-band sampling methods. It then shows how lateral, vertical, gauge and roll irregularities determine the position and orientation of each rail.

### Wheel-rail contact

#### From profiles to contact patches

- [Profiles and interpolants](wheel_rail_contact/PROFILES_AND_INTERPOLANTS.en.md) covers the construction of interpolants from measured profile points, the resampling of wheel and rail profiles by cumulative chord length and the determination of the rail gauge datum.
- [Wheel-rail pose reduction and irregularity inputs](wheel_rail_contact/WHEEL_RAIL_POSE_REDUCTION.en.md) places the rail section in space and then reduces the three-dimensional pose of the wheel relative to that section to the roll, yaw, lateral offset and vertical raise needed by the contact geometry. It describes how irregularities enter the placement of the section.
- [Contact geometry](wheel_rail_contact/CONTACT_GEOMETRY.en.md) determines the intervals of wheel-rail interpenetration from the profiles and their relative pose; each interval becomes one contact patch, and the location, area, width, longitudinal chord length, penetration and local orientation of each patch are given.

#### Normal and tangential forces on a patch

- [Normal contact force](wheel_rail_contact/NORMAL_CONTACT_FORCE.en.md) converts overlap area and width into equivalent penetration, obtains the elastic force from the Hertz relation and uses the normal approach speed to account for damping.
- [Creepages and the contact frame](wheel_rail_contact/CREEPAGE_AND_CONTACT_FRAME.en.md) constructs the contact frame from the rail section placed in space and the rail profile slope angle, and expresses the relative motion at the contact in it to obtain longitudinal, lateral and spin creepage and the normal approach speed.
- The chapter on [Kalker linear creepage coefficients](wheel_rail_contact/KALKER_COEFFICIENTS.en.md) explains how to obtain the coefficients for the tangential model from Poisson's ratio and the semi-axis ratio of the contact ellipse, including the slender-ellipse limit.
- [Tangential contact force: FASTSIM strip marching](wheel_rail_contact/TANGENTIAL_CONTACT_FASTSIM.en.md) computes tangential stresses along strips in the patch, distinguishes adhesion and slip, and integrates the stresses to obtain longitudinal and lateral force.

#### Loads on the wheel and rail

- [Single-wheel contact-model assembly and paired wrench](wheel_rail_contact/CONTACT_MODEL_ASSEMBLY_AND_WRENCH.en.md) combines the normal and tangential forces on each patch, gives the forces and moments on both sides at the rail material reference point, and lists the physical quantities a contact theory receives and returns, with the effective rolling radius of the default model.
- [Contact force plan kinematics](wheel_rail_contact/CONTACT_FORCE_PLAN_KINEMATICS.en.md) obtains the motion and the rail-section placement of each wheel-rail interface from the multibody state, shifts the patch loads to the wheel-body origin and sums them, and describes how the nominal rail offset is calibrated from the target wheel load.

## Boundary with technical documentation

Theory chapters explain how the equations follow from their assumptions, where they apply and how ORVD evaluates them. Algebraic equivalence, algorithmic complexity and approximation error belong with the derivation. Use the guides below for implementation, verification and design decisions.

| What to look up | Where to find it |
|---|---|
| Module responsibilities, interfaces, configuration, state ownership and failure behaviour | [Module guide index](../README.md#模型与接口) |
| Parameters and channels for a particular task, running an application and viewing its results | [Application guides](../README.md#构建与使用) |
| Test criteria, model comparisons, experimental results and engineering rules | [Tests](../../tests/README.md), [engineering guides](../engineering/), [experiments](../../experiments/) |
| Caching, parallel scheduling, memory use and timing | [Performance documentation](../performance/README.md) |
| Architectural decisions, implementation sequence and migration records | [Architecture decisions](../adr/README.md), [planning documents](../planning/) |

## Form of a theory document

- Define the physical quantities, frames and notation before the derivation. Describe general dynamics, time integration and control over the range of systems to which each method applies. State assumptions about tyre slip or wheel and rail profiles in the corresponding contact model.
- For an implemented model, give the formulas, discretization and evaluation order actually used and identify the corresponding data structures or functions. Explain the physical or mathematical meaning of constants in the model or algorithm. Mark theory awaiting implementation as **Theory only**.
- Link the original paper, book or authoritative review alongside the derivation. Link to source code to show how ORVD implements the method.
- Keep equivalent Chinese and English versions side by side and link them on the first line. Add `.en` before the English file extension.
- Write inline mathematics as `` $`…`$ `` and display mathematics as a code block with the language tag `math`, to keep Markdown from interpreting backslashes, subscripts or punctuation in formulas as formatting. Write function names in the form `\mathop{\mathrm{sgn}}`, since GitHub does not accept `\operatorname`. In display mathematics, leave a space between `<` and a letter that follows it. In matrices and multi-line formulas, put the row break `\\` at the start of the next line, followed by the content of that row, since GitHub adds another backslash to a `\\` that is immediately followed by a newline.
- Do not rely on fonts or table rules alone to distinguish quantities in a formula. When displaying formulas on GitHub, Chrome may omit the row and column rules of a table and may render bold, calligraphic and ordinary italic letters alike. Write groups of quantities separately if only rules would tell them apart, and use subscripts or words to distinguish quantities denoted by the same letter.
