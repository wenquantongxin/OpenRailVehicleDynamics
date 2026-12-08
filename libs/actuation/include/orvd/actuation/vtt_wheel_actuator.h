#pragma once

namespace orvd::actuation {

inline constexpr double kVttActuationPeriodSeconds = 0.005;

struct VttWheelActuatorLimits {
    double torque_capacity_per_newton;  // N·m of capacity per N of measured normal load.
    double steering_step_radians;
    double torque_step_newton_metres;
};

struct VttWheelTorque {
    double capacity_limited;  // N·m
    double applied;           // N·m
};

[[nodiscard]] double LimitVttSteering(double target_radians, double previous_radians,
                                     const VttWheelActuatorLimits& limits);
[[nodiscard]] VttWheelTorque LimitVttTorque(double target_newton_metres,
                                           double previous_newton_metres, double normal_force_newtons,
                                           const VttWheelActuatorLimits& limits);

}  // namespace orvd::actuation
