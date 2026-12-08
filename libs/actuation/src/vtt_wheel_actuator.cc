#include "orvd/actuation/vtt_wheel_actuator.h"

#include <algorithm>

namespace orvd::actuation {

double LimitVttSteering(double target_radians, double previous_radians,
                       const VttWheelActuatorLimits& limits) {
    return std::clamp(target_radians, previous_radians - limits.steering_step_radians,
                      previous_radians + limits.steering_step_radians);
}

VttWheelTorque LimitVttTorque(double target_newton_metres, double previous_newton_metres,
                             double normal_force_newtons, const VttWheelActuatorLimits& limits) {
    const double capacity = limits.torque_capacity_per_newton * std::max(0., normal_force_newtons);
    const double capped = std::clamp(target_newton_metres, -capacity, capacity);
    return {capped, std::clamp(capped, previous_newton_metres - limits.torque_step_newton_metres,
                              previous_newton_metres + limits.torque_step_newton_metres)};
}

}  // namespace orvd::actuation
