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

| Absolute tolerance | Required when reading the file | Must be positive to run |
|---|---|---|
| `generalized_position_absolute_tolerance` | Yes | Always |
| `generalized_velocity_absolute_tolerance` | Yes | Always |
| `series_force_absolute_tolerance_newtons` | Yes | When series force states are present |
| `tyre_lateral_force_absolute_tolerance_newtons` | No | When tyre lateral force states are present |

## Newmark and Zhai

Both methods require a positive integer `step_size_nanoseconds`. The
[Newmark](newmark_explicit_trial.json) and [Zhai](zhai_explicit_trial.json)
files give trial settings for a 25 μs step. The run metadata records the
step in both nanoseconds and seconds.

For `newmark` only, add a `newton` object. Set `maximum_iterations` to a
positive integer and supply `scales` for the nonlinear solve and numerical
differentiation. All three coordinate groups require positive values, even
if the model lacks coordinates of a given kind.

| Field in each coordinate group | `translation` | `angle` | `quaternion` |
|---|---|---|---|
| `position_correction` | m | rad | 1 |
| `velocity_correction` | m/s | rad/s | 1/s |
| `acceleration_residual` | m/s² | rad/s² | 1/s² |
| `acceleration_reference` | m/s² | rad/s² | 1/s² |

Here velocity means the time derivative of the stored coordinate. The
integrator multiplies the quaternion scales by each free body's stored
quaternion norm at the last successful initialization or synchronization.

For internal states, `newton.scales.force` covers series forces and
`newton.scales.tyre` covers tyre lateral forces. Always include `force`.
The reader accepts a missing `tyre` group. Each group supplied must
contain `correction`, `residual` and `reference`, all in N. After assembly,
each family present in the system requires all three values to be positive.
