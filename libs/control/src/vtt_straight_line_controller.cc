#include "orvd/control/vtt_straight_line_controller.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace orvd::control {

VttStraightLineController::VttStraightLineController(const VttStraightLineGains& gains)
    : gains_(gains) {
    if (gains_.steering_limit_radians < 0.0 || !std::isfinite(gains_.steering_limit_radians)) {
        throw std::invalid_argument("steering_limit_radians must be finite and nonnegative");
    }
}

VttStraightLineControlResult VttStraightLineController::Step(
    double forward_speed_meters_per_second, double lateral_error_meters,
    double heading_error_radians, double target_speed_meters_per_second,
    const VttStraightLineControllerState& previous_state) const {
    VttStraightLineControlResult result;
    const double speed_error = target_speed_meters_per_second - forward_speed_meters_per_second;
    result.next_state.speed_error_integral_meters =
        previous_state.speed_error_integral_meters + speed_error * kVttControlPeriodSeconds;
    const double traction = gains_.speed_proportional_gain * speed_error
                          + gains_.speed_integral_gain * result.next_state.speed_error_integral_meters;
    // Positive traction drives the wheel in its negative rotation direction.
    result.command.torques_newton_metres.fill(-traction);

    const double steering = -gains_.lateral_gain_radians_per_meter * lateral_error_meters
                            - gains_.heading_gain * heading_error_radians;
    result.command.angles_radians.front() =
        std::clamp(steering, -gains_.steering_limit_radians, gains_.steering_limit_radians);
    return result;
}

}  // namespace orvd::control
