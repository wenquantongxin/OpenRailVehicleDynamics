#pragma once

#include <array>
#include <memory>
#include <vector>

#include "orvd/control/vtt_control_command.h"

namespace orvd::control {

class VttEaReferencePath;
namespace internal {
struct EaPrediction;
}

struct VttEaMpcParameters {
    double section_mass_kg{}, yaw_inertia_kg_m2{}, hinge_distance_meters{};
    double wheelbase_meters{}, track_width_meters{}, wheel_radius_meters{};
    double cornering_stiffness_newtons_per_radian{}, friction_coefficient{}, gravity_mps2{};
    int horizon{};
    double relaxation_length_meters{}, minimum_lag_seconds{};
    std::array<double, 4> tracking_weights{};  // Lateral position followed by three headings.
    double generalized_force_weight{}, hinge_force_weight{};
    double lateral_force_limit_newtons{}, yaw_moment_limit_newton_metres{};
    double speed_proportional_gain{}, speed_integral_gain{}, longitudinal_force_limit_newtons{};
    std::array<double, 3> allocation_force_weights{};  // Fx, Fy, Mz.
    double sideslip_weight{}, torque_change_weight{};
    double steering_limit_radians{}, motor_limit_newton_metres{};
    double steering_rate_radians_per_second{}, torque_rate_newton_metres_per_second{};
    int friction_iterations{};
    double friction_tolerance_newton_metres{};
};

/// All observations and commands at this interface use forward, left, up axes.
struct VttEaObservation {
    // Three (world x [m], y [m], heading [rad]) triples, then their time derivatives.
    std::array<double, 18> planar_state{};
    VttControlCommand applied;  // Measured axle angles and last applied wheel torques.
    std::array<double, 12> lateral_forces_newtons{};  // Along each wheel's left axis.
};

struct VttEaMpcState {
    std::array<double, 3> speed_error_integrals_meters{};
    // Accepted horizon in time order, each step contains (Fy [N], Mz [N m]) per section.
    std::vector<double> accepted_force_sequence;
    std::shared_ptr<const internal::EaPrediction> prediction;
};

struct VttEaMpcResult {
    VttControlCommand command;
    VttEaMpcState next_state;
    bool qp_accepted{};
    bool cold_fallback{};
};

class VttEaMpcController {
   public:
    explicit VttEaMpcController(const VttEaMpcParameters& parameters);
    [[nodiscard]] VttEaMpcResult Step(const VttEaObservation& observation, const VttEaReferencePath& path,
                                      double target_speed_meters_per_second, const VttEaMpcState& previous) const;

   private:
    VttEaMpcParameters parameters_;
};

}  // namespace orvd::control
