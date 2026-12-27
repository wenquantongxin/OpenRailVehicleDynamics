# Dynamics qualification tools

These tools run passive and controlled rail vehicle scenarios through the
public integration API. The executables are not installed.

## Run a vehicle

```text
orvd_gz18_dynamics_qualification VEHICLE STARTUP LINE DATA_ROOT IRREGULARITY_ID OUTPUT_DIRECTORY DURATION_NS SAMPLE_PERIOD_NS [--integration-config PATH] [--scene-record | --consist PATH]
orvd_irw_passive_scenario SCENARIO VEHICLE STARTUP LINE DATA_ROOT IRREGULARITY_ID_OR_NONE OUTPUT_DIRECTORY DURATION_NS SAMPLE_PERIOD_NS [--integration-config PATH] [--scene-record]
orvd_irw_r300_aar5_v60_100hz_full_state_guidance VEHICLE STARTUP LINE DATA_ROOT CONTROLLER CONDITIONER OUTPUT_DIRECTORY DURATION_NS [--integration-config PATH]
```

Without `--integration-config`, a scenario uses these ODE defaults:

| Scenario | Method | Relative tolerance | q / v / series force absolute tolerances |
|---|---|---|---|
| GZ18 passive | CVODE BDF2 | 1e-6 | 1e-7 / 1e-6 / 0.1 N |
| IRW R300, no irregularity, 60 km/h | CVODE BDF2 | 1e-6 | 1e-6 / 1e-5 / 1e-6 N |
| IRW R300 + AAR5, passive, 60 km/h | CVODE BDF5 | 1e-8 | 1e-8 / 1e-7 / 1e-6 N |
| IRW R300 + AAR5, 100 Hz guidance | CVODE BDF5 | 1e-6 | 1e-6 / 1e-5 / 1e-6 N |
| Other registered IRW passive scenarios | CVODE BDF5 | 1e-9 | 1e-9 / 1e-8 / 1e-7 N |

IRW passive scenario names are `irw_r300_no_irregularity_v60_passive`,
`irw_r300_aar5_v60_passive`, `irw_straight_aar5_v80_passive`,
`irw_r600_aar5_v80_passive`, `irw_r800_aar5_v100_passive`,
`irw_straight_aar6_v120_passive`, `irw_r1000_aar6_v120_passive`,
`irw_straight_aar6_v160_passive`, and `irw_straight_erri_low_v200_passive`.
Their vehicle, startup, line and irregularity bindings remain scenario-specific.

From the repository root, run R300 at 60 km/h with four-channel AAR5 for
50 s using eight OpenMP threads. Each command uses its own unused output directory.

Zero-torque passive (default CVODE BDF5, 0.5 ms output):

```sh
OMP_NUM_THREADS=8 OMP_THREAD_LIMIT=8 OMP_DYNAMIC=FALSE \
  ./build/tools/dynamics_qualification/orvd_irw_passive_scenario \
  irw_r300_aar5_v60_passive vehicle_library/irw/vehicle_definition.json \
  vehicle_library/irw/startup_states/moving_startup_60kmh.json \
  track_library/geometries/r300_centerline_superelevation_1100m.json \
  . aar5_irregularity results/irw_r300_passive 50000000000 500000
```

100 Hz full-state guidance (default CVODE BDF5, 10 ms torque holds and 0.5 ms output):

```sh
OMP_NUM_THREADS=8 OMP_THREAD_LIMIT=8 OMP_DYNAMIC=FALSE \
  ./build/tools/dynamics_qualification/orvd_irw_r300_aar5_v60_100hz_full_state_guidance \
  vehicle_library/irw/vehicle_definition.json \
  vehicle_library/irw/startup_states/moving_startup_60kmh.json \
  track_library/geometries/r300_centerline_superelevation_1100m.json . \
  controller_library/irw/irw_r300_v60_full_state_wheel_speed_guidance_controller.json \
  vehicle_library/irw/drive_torque_conditioners/irw_reference_wheel_drive_torque_conditioner.json \
  results/irw_r300_controlled 50000000000
```

## Run a consist

The GZ18 runner accepts `--consist PATH` to assemble the vehicle instances and
force elements in a [consist definition](../../vehicle_library/README.md#编组).
The vehicle, startup, track and irregularity inputs retain their positional arguments.
The consist supplies the instances and the connections between them. Its first
instance is the template of every car: the vehicle definition and the startup
state in it are replaced by those named on the command line, while its
wheel–rail carriers and interfaces are kept. The `initial_values` of each
instance are then applied on top. Wheel and contact settings come from the
vehicle's contact record under the data root.
`--consist` and `--scene-record` are mutually exclusive.

Three cars on tangent track with AAR6, using default BDF2:

```sh
OMP_NUM_THREADS=8 OMP_THREAD_LIMIT=8 OMP_DYNAMIC=FALSE \
  ./build/tools/dynamics_qualification/orvd_gz18_dynamics_qualification \
  vehicle_library/gz18/vehicle_definition.json \
  vehicle_library/gz18/startup_states/moving_startup_60kmh.json \
  track_library/geometries/straight_level_2000m.json . aar6_irregularity \
  results/gz18_three_car_straight 20000000000 500000 \
  --consist vehicle_library/gz18/consists/three_car.json
```

## Explicit integration configuration

To replace the scenario defaults, append `--integration-config PATH` to any
command above and choose a new output directory. All three runners accept the
same [JSON configuration](integration_configurations/README.md). Choose
`cvode_bdf2`, `cvode_bdf5` or `radau5` with error tolerances, or choose
`newmark` or `zhai` with a step size. Newmark also needs Newton scales.

For a Radau5 reference run, save the following object as the configuration file.

```json
{
  "schema_version": 1,
  "method": "radau5",
  "relative_tolerance": 1e-12,
  "generalized_position_absolute_tolerance": 1e-12,
  "generalized_velocity_absolute_tolerance": 1e-11,
  "series_force_absolute_tolerance_newtons": 1e-10
}
```

The runner checks the file and method settings before assembly. Once the
system is assembled, the library checks the absolute tolerances or scales
for the states present and assigns them to the corresponding components.

## State and result output

Each successful run publishes `metadata.json`, `performance.json`,
`continuous_states.tsv`, `observations.tsv`, `contact_patches.tsv`, and
`COMPLETE`. Controlled runs also publish `control_events.tsv`. The GZ18 and IRW passive
`--scene-record` option publishes `scene_record/` from the same observation
samples; it does not change integration stops or the scene format.

Hysteretic point-to-point elements publish `point_to_point_hysteretic_springs.tsv`:
length, length rate, elastic force, hysteretic force and total tensile-positive
axial force, identified by element name on the common sample clock.
Linear point-to-point elements publish `point_to_point_linear_spring_dampers.tsv`
with length, length rate, elastic force, viscous force and total axial force.
Consist observation columns use instance-qualified names, such as `car_1.carbody`.

Physical state `[q;v;z]` uses 17 significant digits and an integer nanosecond
sample clock. Initial and terminal samples are included, and adjacent control
intervals share one published boundary sample. The controlled runner holds
commands for 10 ms. It constructs the integrator with the initial command and
synchronizes it at each subsequent update except the terminal one.

`metadata.json` describes the input assets, observation columns, units and
expression frames. Its `numerical_execution_contract` records the selected
method, its parameters by family, coordinate ownership and initial quaternion
norms. It reports internal state parameters only for families present
in the assembled system. `nominal_rail_offsets_meters` lists the offset of the
rail at each wheel–rail interface, calibrated during assembly from the target
wheel loads in the startup state.

`performance.json` keeps ordinary execution timings and one `integration_work`
ledger. Statistics are accumulated by increments within initialization epochs;
only successful construction or synchronization begins a new epoch. Initialization
and failed work are included when available. Construction, advance and
synchronization timings are separate from observation, control and writing.
Linear-solver setup counts retain their backend-specific meaning.

Execution metadata captures OpenMP maximum threads, dynamic-team settings,
contact worker cap and requested count once at startup. The contact cap and
request are read directly from the force plan using the same worker selection
as the contact batch. `cpu_affinity_at_start` is the startup thread's allowed
CPU set on Linux, or `null` when unavailable.
The Jacobian requested worker count remains in the integration work statistics;
zero is valid for Zhai. These describe settings, not measured CPU utilization.
The runner neither sets affinity nor rejects a serialized OpenMP team. Strict
floating-point compilation remains required.

A construction, advance or synchronization failure publishes the sibling
`OUTPUT.failure_result.json` with the stage, requested target, last public
accepted time, configuration, original exception and available work/timings.
This also applies when constraints in the vehicle or consist cause the advance to
stop near a singular position.
Unavailable statistics are not filled with zeros. Results are never overwritten;
a failed run publishes neither `COMPLETE` nor a partial successful trajectory.
Failure-reporting errors do not replace the original exception.

## Boundaries

The tools assemble existing assets and call the public
`SystemContinuousStateAdvancer`. They contain no integration formulas, reference
solution selection, trajectory ranking or experiment scheduling. Observation
replay uses its own context and leaves accepted dynamics state unchanged.
