<div align="center">

# OpenRailVehicleDynamics

**English** · [简体中文](README.zh-CN.md)

**The first source-available C++ computational dynamics platform for rail vehicles**

[![License: BUSL-1.1](https://img.shields.io/badge/license-BUSL--1.1-blue)](LICENSE) ![C++23](https://img.shields.io/badge/C%2B%2B-23-00599C) ![CMake 3.24+](https://img.shields.io/badge/CMake-3.24%2B-064F8C) ![Linux | Windows | macOS](https://img.shields.io/badge/platform-Linux%20%7C%20Windows%20%7C%20macOS-lightgrey)

<img src="apps/vehicle_modeling_web/screenshots/gz18_three_car_r300_modeling.png" width="900" alt="The ORVD modeller showing a three-car GZ18 train on a 300 m radius curve, with the model tree on the left and leading carbody properties on the right">

</div>

**OpenRailVehicleDynamics** (ORVD) connects 3-D track, track irregularity, wheel–rail contact, the multibody vehicle, suspension and actuation, sampled control and time integration into one transparent computational chain. Users assemble a complete vehicle from JSON definitions and compute carbody and wheelset motion, per-wheel contact patches, three-component wheel–rail forces, creepages and control events.

ORVD also supports road train dynamics, including vehicle body motion, tyre forces and reactions at articulation joints. Users can also combine rigid bodies, joints, constraints and force elements to model general mechanical systems, including mechanisms with closed loops, and analyse their motion and loads.

## Core capabilities

| Area | Capability |
|---|---|
| Rigid bodies and force elements | Tree assembly of rigid bodies and joints, position and velocity kinematics, mass matrix, inverse and forward dynamics, external-force projection and joint reactions. Translational spring–damper, point-to-point linear spring–damper, point-to-point hysteretic spring, series spring–viscous damper, point-to-point series spring–bilinear damper, saturating piecewise damper, roll element, reference-frame linear bushing, active torque couples, gravity and contact forces and moments |
| Closed-chain constraints | Frame-pair constraints, distance constraints and linear couplings between joint coordinates, also in combination with wheel–rail or tyre contact. Constraint forces are found together with the accelerations, and positions and velocities are corrected onto the constraints at startup and at the end of each integration step. Redundant constraints can be permitted, and it is determined which reaction components are unique. Models with frames driven by input angles cannot use constraints yet |
| Preload and starting state | Spring preloads and wheel loads of systems without tyres in a given pose; the velocities and internal forces with which a vehicle starts to run at a given speed, and for road vehicles the equilibrium pose as well |
| Track and irregularity | Horizontal curvature, superelevation, constant grade, parabolic and circular vertical curves, Hermite seams (cubic for curvature, quintic for grade, septic for superelevation) and their 3-D coupling, local station projection and boundary tangent extension; frozen spatial point sequences and reproducible AAR5/AAR6 spatial spectra, AAR5/AAR6 lateral, vertical, gauge and roll irregularities, and ERRI low lateral and vertical irregularities |
| Wheel–rail contact | Profile resampling by cumulative chord length, wheel and rail profile interpolation, multi-patch contact geometry, EEC normal force, Kalker coefficients, FASTSIM tangential forces and per-patch creepages; nominal rail offsets calibrated from target wheel loads, and a contact solver that can be replaced at assembly |
| Tyre–road contact | Vertical tyre deflection and normal force, combined longitudinal and lateral slip, lateral force relaxation, self-aligning moment and rolling resistance |
| Control and actuation | Full-state wheel-speed guidance, longitudinal cruise control, torque shaping, model predictive control and allocation of steering angles and wheel torques. Periodic control events are committed atomically on the accepted state |
| Time integration | CVODE BDF2/BDF5, Radau5, Newmark with bounded step recovery, Zhai; unified strongly typed configuration, advancement to target times, within-step sampling and accepted-state transactions |
| Efficient computation | Parallel evaluation of the wheel–rail contacts with OpenMP, with results that do not depend on the number of threads as long as the solver and the numerical settings are the same; column-parallel dense finite-difference Jacobian for CVODE |
| Integration and display | Assembly from JSON definitions, relocatable CMake installation, position-independent static archives and offline dependency source bundles. Sampling with `scene_observation`, records and resources with `scene_record`, encoding with `scene_stream` and UDP transmission with `state_stream`. Browser-based modelling, project checks, time histories and 3-D replay |

ORVD evaluates loads from the current state, computes generalised accelerations by forward dynamics and integrates the equations of motion to update the configuration, velocities and internal variables. Calculations use double precision, with dense output for states at sample times. Dashed arrows show optional control loops. The controller samples the system and updates commands at control events. The commands remain constant between events.

**Rail vehicle simulation**

```mermaid
flowchart LR
  T[3-D track and irregularities] --> C[Wheel–rail contact]
  S[Current state] --> C
  C -->|Forces and moments| D[Vehicle and suspension dynamics]
  S --> D
  S -.-> U[Sampled control and actuation]
  U -.->|Wheel torques| D
  D -->|Time integration| N[Updated state]
```

Track geometry gives the track orientation at the station of each wheel. Wheel and rail profiles, track irregularities and wheel motion determine the location and forces of each contact patch. The track library covers tangent track, circular curves of several radii, and lines that combine horizontal curvature, superelevation and a vertical profile. IRW passive scenarios cover several speed levels from 60 to 200 km/h and can be combined with AAR5, AAR6 and ERRI low irregularities.

**Road vehicle simulation**

```mermaid
flowchart LR
  T[Tyre and road parameters] --> C[Tyre–road contact]
  S[Current state] --> C
  C -->|Forces and moments| D[Vehicle and suspension dynamics]
  S --> D
  S -.-> U[Sampled control and actuation]
  U -.->|Steering angles and wheel torques| D
  D -->|Time integration| N[Updated state]
```

The tyre model computes deflection and slip from the motion of each wheel relative to the road, then uses the road friction coefficients to determine tyre forces and moments. Lateral force is an internal variable integrated alongside the vehicle motion. It relaxes towards its steady-state value as the wheel rolls.

**General mechanical system simulation**

```mermaid
flowchart LR
  M[Rigid bodies, joints, constraints and force elements] --> K[Kinematics and loads]
  S[Current state] --> K
  K --> D[Forward dynamics with constraint forces]
  D -->|Time integration| N[Updated state]
  D --> C[Constraint reactions]
  D -->|Inverse dynamics| R[Joint reaction forces and moments]
```

Joints connect the rigid bodies into a tree. Force elements such as springs and dampers apply loads in response to the relative motion of their ends. For a mechanism with closed loops, selected connections are cut so that the rest is a tree, and constraints close the cuts. A constraint can restrict the relative pose of two frames, maintain the distance between two points or impose a linear relation between joint coordinates. The constraint forces are found together with the accelerations, and at the end of every integration step the positions and velocities are corrected onto the constraints. To obtain the joint reactions, ORVD uses these accelerations and the same loads, constraint forces included, in an inverse dynamics calculation.

The [mechanism projects](mechanism_library/README.md) (Chinese) are seven mechanisms that are ready to run, from a double pendulum to a pantograph. Constraints can also be used in models of rail and road vehicles.

## Vehicle-level validation

SIMPACK serves as the vehicle-level reference. Wheel–rail forces are summed per wheel over the contact patches, and RMS and maximum differences are evaluated at common time instants; the common statistics step is `0.5 ms` for GZ18 and `10 ms` for IRW. The figures retain the native sample times; solid blue is ORVD BDF, dashed orange is SIMPACK. The IRW figures also include dotted olive Radau5 curves as an internal reference.

| Vehicle | Mechanical topology | Case | Reference solver |
|---|---|---|---|
| GZ18 | 17 bodies, four rigid wheelsets | Tangent track + AAR6, 60 km/h, 20 s | SIMPACK Time Integration with Measurements, 0.125 ms maximum step |
| GZ18 | 17 bodies, four rigid wheelsets | R300 + AAR5, 60 km/h, 50 s | SIMPACK Time Integration with Measurements, 0.125 ms maximum step |
| IRW | Four axle bridges, eight independently rotating wheels | R300 + AAR5, zero-torque passive, 60 km/h, 50 s | SIMPACK Time Integration with Measurements, 0.125 ms maximum step |
| IRW | Four axle bridges, eight independently rotating wheels | R300 + AAR5, 100 Hz full-state controlled, 60 km/h, 50 s | SIMPACK Realtime FIXBDF, 62.5 µs step |

### GZ18: rigid-wheelset vehicle

The 109-dimensional continuous state of GZ18 covers the motion of the rigid bodies, including the carbody, two bogie frames and four rigid wheelsets, and the series internal forces in the suspension. The vehicle has eight wheel–rail contacts. The figure shows lateral and yaw responses of all four wheelsets through the initial tangent, entry transition, circular curve, exit transition and final tangent.

![GZ18 R300 AAR5 50 s wheelset lateral displacement and yaw comparison](docs/figures/gz18/gz18_r300_aar5_50s_wheelset_response.png)

<details>
<summary><strong>Expand: GZ18 tangent-track case, accuracy overview and all-wheel three-component wheel–rail forces</strong></summary>

**Tangent track + AAR6**: the lateral and yaw amplitudes and phases of the four wheelsets under AAR6 excitation are reproduced by both solvers; after the irregularity ends, the decay also stays synchronous.

![GZ18 tangent track AAR6 20 s wheelset lateral displacement and yaw comparison](docs/figures/gz18/gz18_aar6_20s_wheelset_response.png)

**Accuracy overview**: each cell lists RMS / maximum difference; kinematic RMS values give the range over the four wheelsets.

| Case | Lateral (µm) | Yaw (µrad) | `N` (N) | `Tx` (N) | `Ty` (N) |
|---|---:|---:|---:|---:|---:|
| Tangent track + AAR6 | `0.0757–0.0853 / 0.298` | `0.0265–0.0290 / 0.125` | `2.59 / 61.3` | `0.429 / 9.03` | `0.281 / 11.0` |
| R300 + AAR5 | `0.510–1.35 / 10.7` | `0.247–1.13 / 10.7` | `79.1 / 20325` | `13.5 / 4157` | `19.0 / 5028` |

**All-wheel three-component wheel–rail forces**

Tangent track + AAR6:

![GZ18 tangent track AAR6 20 s all-wheel three-component wheel–rail force comparison](docs/figures/gz18/gz18_aar6_20s_wheel_force_response.png)

R300 + AAR5:

![GZ18 R300 AAR5 50 s all-wheel three-component wheel–rail force comparison](docs/figures/gz18/gz18_r300_aar5_50s_wheel_force_response.png)

</details>

### IRW: independently rotating wheel vehicle

IRW has 25 rigid bodies and a 169-dimensional continuous state, including 14 series internal-force states. The zero-torque passive run covers R300 at 60 km/h with four-channel AAR5 excitation for 50 s. BDF5, Radau5 and SIMPACK closely reproduce the amplitudes and phases of the four axle bridges' lateral and yaw responses, including curve entry and the recovery after curve exit.

![IRW R300 AAR5 passive 50 s lateral displacement and yaw comparison for all four axle bridges](docs/figures/irw/irw_r300_aar5_50s_axlebridge_response.png)

<details>
<summary><strong>Expand full comparison</strong></summary>

**Zero-torque passive: wheel–rail forces**

![IRW R300 AAR5 passive 50 s all-wheel three-component wheel–rail force comparison](docs/figures/irw/irw_r300_aar5_50s_wheel_force_response.png)

**100 Hz full-state control**: the vehicle uses full-state wheel-speed guidance and torque shaping. BDF5, Radau5 and SIMPACK FIXBDF each run the closed loop; their lateral and yaw responses remain closely aligned through the curve and into the final tangent.

![IRW 100 Hz controlled 50 s lateral displacement and yaw comparison for all four axle bridges](docs/figures/irw/irw_r300_aar5_full_state_controlled_50s_axlebridge_response.png)

![IRW 100 Hz controlled 50 s all-wheel three-component wheel–rail force comparison](docs/figures/irw/irw_r300_aar5_full_state_controlled_50s_wheel_force_response.png)

**Accuracy overview**: each cell lists RMS / maximum difference between the default BDF method and SIMPACK on the common 10 ms clock. Kinematic RMS values give the range over the four axle bridges; force RMS values combine all eight wheels. Maxima cover all corresponding channels and samples.

| Case | Lateral (µm) | Yaw (µrad) | `N` (N) | `Tx` (N) | `Ty` (N) |
|---|---:|---:|---:|---:|---:|
| Zero-torque passive | `0.00893–0.0105 / 0.0556` | `0.00665–0.0376 / 0.289` | `1.11 / 128` | `0.0322 / 2.01` | `0.276 / 32.6` |
| 100 Hz full-state controlled | `6.11–8.76 / 96.5` | `1.93–4.49 / 56.7` | `239 / 25735` | `24.9 / 2397` | `52.2 / 3960` |

</details>

### Verification layers

| Layer | What is verified |
|---|---|
| Analytical and physical properties | Rigid-body transforms, kinematics, mass matrix, inverse and forward dynamics, track geometry, contact, control recursion and the CVODE analytical system |
| Multibody operator reference | Positions, velocities, differential kinematics, mass matrix, inverse and forward dynamics and external forces checked against a cross-process Drake reference program |
| Mechanism reference | Every mechanism project is run and its motion checked against an independent calculation; depending on the mechanism, loads or the uniqueness of reaction components are checked as well |
| Vehicle-level time-series reference | Rigid-wheelset, independently-rotating-wheel, passive and closed-loop vehicle responses checked against SIMPACK |

The default test suite runs on Ubuntu 24.04 x86-64 (GCC 13; Clang 20 + LLVM libomp), Windows 10/11 x86-64 (MSYS2 UCRT64 GCC; CLANG64 Clang + LLVM libomp) and macOS Apple silicon arm64 (AppleClang 21 + Homebrew libomp; Homebrew GCC 15). It also checks that OpenMP actually uses several threads, that external programs can be built and run after the installation has been moved, that all runtime dependencies are present and that no shared Drake library is pulled in unintentionally.

## Computational performance

Linux GCC Release; 60 km/h; 8 physical cores and 8 OpenMP threads; 0.5 ms output. Values are means of two full-window runs. GZ18 uses BDF2; IRW uses BDF5.

Advance/control time covers numerical advancement, plus held-input synchronization and control computation for the controlled run. Full-process time also includes model loading, observation and result writing. The real-time factor is simulated duration divided by the corresponding wall time.

| Case | Simulated | Threads | Advance/control | Advance/control real-time factor | Full process | Full-process real-time factor |
|---|---:|---:|---:|---:|---:|---:|
| GZ18 tangent track + AAR6 | `20 s` | `8` | `2.191 s` | `9.127×` | `4.808 s` | `4.160×` |
| GZ18 R300 + AAR5 | `16 s` | `8` | `1.780 s` | `8.987×` | `4.013 s` | `3.987×` |
| IRW R300 + AAR5, passive | `50 s` | `8` | `37.400 s` | `1.337×` | `47.972 s` | `1.042×` |
| IRW R300 + AAR5, 100 Hz controlled | `50 s` | `8` | `33.451 s` | `1.495×` | `43.327 s` | `1.154×` |

The [Linux evaluation](docs/performance/platform_evaluations/LINUX_X86_64.md) gives hardware details, tolerances and timing ranges. The [macOS evaluation](docs/performance/platform_evaluations/MACOS_APPLE_SILICON.md) reports timings, integration work and peak resident memory for all four cases on Apple M3 Max. See the [performance guide](docs/performance/README.md) for timing definitions. All three guides are in Chinese.

## Quick start

ORVD depends on Eigen 3.4.0, fmt 9.1.0, nlohmann/json 3.12.0, an OpenMP C++ runtime and SUNDIALS 7.7.0. With a dependency prefix in place it builds and installs directly:

```bash
cmake -S . -B build -G Ninja \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH=<dependency-prefix> \
  -DCMAKE_INSTALL_PREFIX=<orvd-prefix> \
  -DBUILD_TESTING=OFF
cmake --build build
cmake --install build
```

External projects consume it as a standard CMake package:

```cmake
find_package(OpenRailVehicleDynamics CONFIG REQUIRED)
target_link_libraries(my_vehicle_simulation PRIVATE ORVD::integrators)
```

<details>
<summary><strong>Targets exported by the installation</strong></summary>

The installation exports 20 product module targets. Use the `ORVD::` namespace when linking.

- **Control and actuation** — `control`, `actuation`
- **Track and contact** — `track_geometry`, `track_irregularity`, `wheel_rail_contact`, `tyre_road_contact`
- **Dynamics and integration** — `multibody_runtime`, `multibody_model`, `multibody_constraints`, `forces`, `system_assembly`, `integrators`
- **Projects and simulation** — `configuration`, `equilibrium`, `vehicle_project`, `vehicle_project_editing`, `vehicle_simulation`
- **3-D observation** — `scene_observation` (rigid-body world-state sampling, wheel placement and track sampling), `scene_record` (portable scene records and resource bundles) and `scene_stream` (portable OSTS encoding and decoding)

The vendored rigid multibody tree they depend on is installed alongside as a position-independent static archive.

</details>

Linux has three further optional components, none of which is built by default:

- **`ORVD::simpack_realtime`** drives a local SIMPACK Realtime model through mechanical observation and four-axle differential-torque callbacks. The default product and ordinary install consumers do not depend on SIMPACK or its proprietary ABI. The full commands are in the [Linux build guide](docs/build_and_install/LINUX.md#可选-simpack-realtime-组件) (Chinese).
- **`ORVD::state_stream`** sends the observations encoded by `scene_stream` over non-blocking UDP to an independent display. Build and install it with `-DORVD_BUILD_STATE_STREAM=ON`. The portable protocol and a Python receiver example are documented in [scene_stream](libs/scene_stream/README.md) (Chinese).
- **The CONTACT-rs wheel–rail contact solver** computes non-Hertzian contact. The [non-Hertzian contact simulation](apps/non_hertzian_contact_simulation/README.md) (Chinese) uses it both to find the starting state and to advance the vehicle. The [Linux build guide](docs/build_and_install/LINUX.md#可选-contact-rs-轮轨接触求解器) (Chinese) describes how to build it.

The first two can be installed; to use them, list `simpack_realtime` or `state_stream` under `COMPONENTS` in `find_package`. The CONTACT-rs solver and the program that uses it are run from the build directory and are not installed with the product.

Dependency installation, offline builds, tests and consumption commands for Linux, Windows and macOS are in the [build and install guide](docs/build_and_install/README.md) (Chinese); the layout of the offline source bundle is in the [dependency superbuild guide](distribution/dependencies/README.md) (Chinese).

## Repository map

| Category | Entry | Content |
|---|---|---|
| Product libraries | [`libs/`](libs/) | Installable C++ product modules and public headers |
| Assets | [`vehicle_library/`](vehicle_library/), [`mechanism_library/`](mechanism_library/), [`track_library/`](track_library/), [`controller_library/`](controller_library/) | GZ18, IRW and VTT mechanical models, initial states, wheel profiles, tyre parameters, actuation and reference models. Seven mechanism projects. Track geometry, rail profiles and track irregularities. Parameters for IRW full-state guidance, cruise control and torque shaping, and for VTT straight-line control and path tracking |
| Applications | [`apps/`](apps/) | [Web modeller](apps/vehicle_modeling_web/README.md), [scene viewer](apps/scene_viewer_web/README.md), [closed-loop control of virtual track trains](apps/vtt_control/README.md), [non-Hertzian contact simulation](apps/non_hertzian_contact_simulation/README.md) |
| Tools | [`tools/`](tools/) | Dynamics qualification, conversion of profiles and tyre parameters, scene export, CONTACT-rs contact solver, packaging, source boundary and UDP state stream |
| Experiments | [`experiments/`](experiments/) | Reusable experiment orchestration, result extraction and plotting examples |
| Tests | [`tests/`](tests/) | Analytical, property, cross-implementation, installation and platform tests |
| Third party and distribution | [`external/`](external/), [`distribution/`](distribution/) | Vendored Drake multibody tree subset and Radau5; offline dependency source bundles |
| Documentation | [`docs/`](docs/) | Build and install, models and algorithms, architecture decisions, engineering rules and performance notes |

## Documentation

- [Build and install by platform](docs/build_and_install/README.md) (Chinese)
- [Models and algorithms](docs/models_and_algorithms/README.en.md)
- [Architecture decisions](docs/adr/README.md) (Chinese)
- [Full documentation index](docs/README.md) (Chinese)

## License

First-party code is source-available under the [Business Source License 1.1](LICENSE). The standard terms permit non-production use; the Additional Use Grant further permits non-commercial production use, including academic research, teaching and personal evaluation. Commercial production use requires a separate license from the Licensor (wenquantongxin@126.com). On 2029-10-19 the Licensed Work converts to the Apache License, Version 2.0.

The vendored Drake sources remain under their BSD-3-Clause and per-file Apache-2.0 terms; third-party origins, modification statements and redistribution notes are in [`NOTICE`](NOTICE) and the [vendored source notes](external/drake_mbtree/README.md).
