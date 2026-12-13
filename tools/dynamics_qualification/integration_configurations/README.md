# Integration configurations

Pass a JSON file to the [qualification runners](../README.md#explicit-integration-configuration)
with `--integration-config PATH`. Each file specifies `schema_version: 1`, a
`method` and the parameters for that method. The reader rejects duplicate
keys, unknown fields and nonfinite numbers.

The optional positive integer `maximum_internal_steps_per_advance` limits the
number of successful internal steps in one advance (default 1,000,000).
The runner reports a failure if the integrator exhausts this budget before
reaching its target. Intermediate output samples do not split an advance.

## BDF and Radau5

For `cvode_bdf2`, `cvode_bdf5` and `radau5`, set a common `relative_tolerance`
and separate absolute tolerances for the physical state variables. BDF accepts
a nonnegative relative tolerance. Radau5 requires a value greater than `1e-15`.

The reader accepts omitted absolute tolerances. Each state present in the
assembled system requires a finite positive absolute tolerance.

| Absolute tolerance | Applies to |
|---|---|
| `generalized_position_absolute_tolerance` | Generalized positions |
| `generalized_velocity_absolute_tolerance` | Generalized velocities |
| `series_force_absolute_tolerance_newtons` | Series forces |
| `tyre_lateral_force_absolute_tolerance_newtons` | Tyre lateral forces |

## Newmark and Zhai

Both methods require a positive integer `step_size_nanoseconds`. The
[Newmark](newmark_explicit_trial.json) and [Zhai](zhai_explicit_trial.json)
files give trial settings for a 25 μs step. The run metadata records the
step in both nanoseconds and seconds.

For `newmark` only, add a `newton` object. Set `maximum_iterations` to a
positive integer and supply `scales` for the nonlinear solve and numerical
differentiation. Supply all four fields below as finite positive numbers
for each coordinate group present in the model. Omit unused groups.

| Field in each coordinate group | `translation` | `angle` | `quaternion` |
|---|---|---|---|
| `position_correction` | m | rad | 1 |
| `velocity_correction` | m/s | rad/s | 1/s |
| `acceleration_residual` | m/s² | rad/s² | 1/s² |
| `acceleration_reference` | m/s² | rad/s² | 1/s² |

Here velocity means the time derivative of the stored coordinate. The
integrator multiplies the quaternion scales by each free body's stored
quaternion norm at the last successful initialization or synchronization.

Use `newton.scales.series_force` for series forces and
`newton.scales.tyre_lateral_force` for tyre lateral forces. Each family
present in the system requires three finite positive values in N for a run,
`correction`, `residual` and `reference`. Omit groups for absent families.
