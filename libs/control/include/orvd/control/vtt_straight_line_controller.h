#pragma once

#include "orvd/control/vtt_control_command.h"

namespace orvd::control {

struct VttStraightLineGains {
    double speed_proportional_gain{};  // N·m per (m/s) of speed error, per wheel.
    double speed_integral_gain{};      // N·m per m of integrated speed error, per wheel.
    double lateral_gain_radians_per_meter{};
    double heading_gain{};
    double steering_limit_radians{};
};

struct VttStraightLineControllerState {
    double speed_error_integral_meters{};
};

struct VttStraightLineControlResult {
    VttControlCommand command;
    VttStraightLineControllerState next_state;
};

class VttStraightLineController {
   public:
    explicit VttStraightLineController(const VttStraightLineGains& gains);

    /// Lateral and heading errors are positive to the right of the reference line.
    /// Output angles are about ORVD +Z (down), torques about wheel +Y (right).
    [[nodiscard]] VttStraightLineControlResult Step(
        double forward_speed_meters_per_second, double lateral_error_meters,
        double heading_error_radians, double target_speed_meters_per_second,
        const VttStraightLineControllerState& previous_state) const;

   private:
    VttStraightLineGains gains_;
};

}  // namespace orvd::control
